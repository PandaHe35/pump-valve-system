/*************************************************************************************
 * gw_io.c —— 内部 CAN-FD 采集：4~20 mA / PT100 / DI 的读取与工程量换算
 *
 * 设备实配（2026-11 现场 blade.conf）：
 *   blade_3=do  blade_4=di  blade_5=ai  blade_6=ao  blade_7=pt100  blade_9=pi
 * 共享内存里的 AIW 序号是“全模块连续编号”，本文件通过配置项指定每个物理量
 * 落在哪个 AIW，避免把接线假设写死在代码里。
 *************************************************************************************/
#include "gw_io.h"
#include "gw_simbus.h"

#include <math.h>

#include "shared_memory.h"
#include "error_codes.h"

/* 虚拟总线模式下，AIW 连续这么久没更新就判定内部总线断流 */
#define GW_SIM_AIW_TIMEOUT_MS   3000u

/* 4~20 mA 判据（mA） */
#define GW_MA_OPEN_LO    0.0     /* 原始值 0 视为无信号 */
#define GW_MA_LOW_LIMIT  3.6     /* 低于 3.6 mA 视为断线/欠量程 */
#define GW_MA_HIGH_LIMIT 21.0    /* 高于 21 mA 视为超量程 */
#define GW_MA_SPAN_LO    4.0
#define GW_MA_SPAN_HI    20.0

static bool     s_attached = false;
static bool     s_tpdo_enabled = false;
static uint32_t s_poll_errors = 0;

typedef struct
{
    uint16_t oil;
    uint16_t inlet;
    uint16_t outlet;
    uint16_t winding;
    uint16_t tank;
    uint16_t tank_out;
    uint16_t heater_surf;
    uint8_t  bearing;
    int32_t  blade_ready;
    int32_t  canfd[2];
    int      blades_online;
} gw_io_raw_t;

/* ------------------------------------------------------------- 挂接 */

int gw_io_attach(const gw_config_t *cfg)
{
    (void)cfg;
    int ret = init_shared_memory();    if (ret != SUCCESS)
    {
        GW_LOGE("共享内存挂接失败（%d）：请确认 BladeDaemon 已启动", ret);
        s_attached = false;
        return -1;
    }
    s_attached = true;
    GW_LOGI("内部总线共享内存已挂接（shm 0x%X / sem 0x%X）", SHM_KEY, SEM_KEY);
    return 0;
}

/* 直接写共享内存，不依赖 bladeInterface 的字符串解析 */
static int set_tpdo_enable(int value)
{
    void *addr = get_shared_memory_addr();
    if (!addr || lock_shm() < 0)
    {
        return -1;
    }
    ((shared_memory_data_t *)addr)->blade_tpdo_enable = value;
    unlock_shm();
    return 0;
}

int gw_io_wait_ready(const gw_config_t *cfg, int timeout_s)
{
    if (!s_attached)
    {
        return -1;
    }

    int waited_ms = 0;
    while (waited_ms < timeout_s * 1000)
    {
        void *addr = get_shared_memory_addr();
        if (addr && lock_shm() >= 0)
        {
            shared_memory_data_t *s = (shared_memory_data_t *)addr;
            int32_t ready = s->blade_ready_flag;
            unlock_shm();
            if (ready == 1)
            {
                /* 按规范置位 TPDO 使能（本网关当前不写 DO/AO，仅保持一致） */
                if (set_tpdo_enable(1) != 0)
                {
                    GW_LOGW("cmd_tpdo_enable 写入失败，继续运行");
                }
                GW_LOGI("扩展模块就绪（等待 %d ms）", waited_ms);
                return 0;
            }
        }
        gw_sleep_ms(200);
        waited_ms += 200;
    }

    GW_LOGW("等待扩展模块就绪超时（%d s），网关继续运行并持续探测", timeout_s);
    return -1;
}

void gw_io_detach(void)
{
    if (s_attached)
    {
        close_shared_memory();
        s_attached = false;
        GW_LOGI("内部总线共享内存已释放");
    }
}

bool gw_io_attached(void)
{
    return s_attached;
}

/* ------------------------------------------------------------- 采集 */

static int read_raw(const gw_config_t *cfg, gw_io_raw_t *r)
{
    void *addr = get_shared_memory_addr();
    if (!addr)
    {
        return -1;
    }
    if (lock_shm() < 0)
    {
        return -1;
    }

    const shared_memory_data_t *s = (const shared_memory_data_t *)addr;
    int i;

    memset(r, 0, sizeof(*r));

    /* 通道号越界保护：配置错误时宁可报 0 也不能越界读共享内存 */
    if (cfg->aiw_oil_pressure >= 0 && cfg->aiw_oil_pressure < MAX_AI_DATA_SIZE)
    {
        r->oil = s->aiData[cfg->aiw_oil_pressure];
    }
    if (cfg->aiw_inlet_pressure >= 0 && cfg->aiw_inlet_pressure < MAX_AI_DATA_SIZE)
    {
        r->inlet = s->aiData[cfg->aiw_inlet_pressure];
    }
    if (cfg->aiw_outlet_pressure >= 0 && cfg->aiw_outlet_pressure < MAX_AI_DATA_SIZE)
    {
        r->outlet = s->aiData[cfg->aiw_outlet_pressure];
    }
    if (cfg->aiw_winding_temp >= 0 && cfg->aiw_winding_temp < MAX_AI_DATA_SIZE)
    {
        r->winding = s->aiData[cfg->aiw_winding_temp];
    }
    if (cfg->aiw_tank_temp >= 0 && cfg->aiw_tank_temp < MAX_AI_DATA_SIZE)
    {
        r->tank = s->aiData[cfg->aiw_tank_temp];
    }
    if (cfg->aiw_tank_outlet_temp >= 0
        && cfg->aiw_tank_outlet_temp < MAX_AI_DATA_SIZE)
    {
        r->tank_out = s->aiData[cfg->aiw_tank_outlet_temp];
    }
    if (cfg->aiw_heater_surface_temp >= 0
        && cfg->aiw_heater_surface_temp < MAX_AI_DATA_SIZE)
    {
        r->heater_surf = s->aiData[cfg->aiw_heater_surface_temp];
    }
    if (cfg->di_bearing_wear >= 0 && cfg->di_bearing_wear < MAX_DI_DATA_SIZE)
    {
        r->bearing = s->diData[cfg->di_bearing_wear];
    }

    r->blade_ready = s->blade_ready_flag;
    r->canfd[0] = s->canfd_status[0];
    r->canfd[1] = s->canfd_status[1];

    for (i = 0; i < MAX_BLADES; i++)
    {
        if (s->blade_map[i].blade_id != 0 && s->blade_map[i].is_online)
        {
            r->blades_online++;
        }
    }

    unlock_shm();
    return 0;
}

/* 4~20 mA → 工程值；返回质量码，*out 为换算值 */
static gw_quality_t ma_to_eng(uint16_t raw, int unit_ua,
                              double p_min, double p_max,
                              double *out, const char **reason)
{
    double ma = unit_ua ? (double)raw / 1000.0 : (double)raw;

    *out = p_min;
    if (raw == 0 || ma <= GW_MA_OPEN_LO)
    {
        *reason = "无信号";
        return GW_Q_INVALID;
    }
    if (ma < GW_MA_LOW_LIMIT)
    {
        *reason = "低于 3.6mA，疑似断线";
        return GW_Q_INVALID;
    }

    double p = p_min + (ma - GW_MA_SPAN_LO) * (p_max - p_min) / (GW_MA_SPAN_HI - GW_MA_SPAN_LO);
    *out = p;

    if (ma > GW_MA_HIGH_LIMIT)
    {
        *reason = "高于 21mA，超量程";
        return GW_Q_OUT_OF_RANGE;
    }
    if (p < p_min || p > p_max)
    {
        *reason = "换算值超出量程";
        return GW_Q_OUT_OF_RANGE;
    }
    *reason = "";
    return GW_Q_GOOD;
}

/* PT100：原始值 0 表示无信号；AIW 单位可为 0.1℃ 或 ℃ */
static gw_quality_t pt100_to_eng(uint16_t raw, int unit_tenth, double max,
                                 const char *high_reason,
                                 double *out, const char **reason)
{
    *out = 0.0;
    if (raw == 0)
    {
        *reason = "PT100 无信号";
        return GW_Q_INVALID;
    }

    double t = unit_tenth ? (double)raw / 10.0 : (double)raw;
    *out = t;

    if (t < -50.0 || t > 250.0)
    {
        *reason = "PT100 断线或超量程";
        return GW_Q_INVALID;
    }
    if (t > max)
    {
        *reason = high_reason;
        return GW_Q_OUT_OF_RANGE;
    }
    *reason = "";
    return GW_Q_GOOD;
}

/* 虚拟总线模式下的采集：raw 来自 simbus 镜像，换算仍走同一套函数 */
static void gw_io_sim_poll(gw_model_t *m, const gw_config_t *cfg)
{
    gw_quality_t q;
    const char *reason = "";
    double val;
    uint16_t raw;
    uint8_t  di = 0;

#define SB_AIW(idx_, out_)                                              \
    do {                                                                \
        (out_) = 0;                                                     \
        if ((idx_) >= 0) { gw_simbus_get_aiw((idx_), &(out_)); }        \
    } while (0)

    gw_model_lock(m);
    m->sys.shm_ok = true;          /* 虚拟总线：内部总线视为在线 */
    m->sys.blade_ready = true;

    /* 内部总线断流判定：桥每轮都会重发全部 AIW，超过阈值没收到就说明断了。
     * 不判的话镜像里的最后一个值会被一直当成 good，界面上是危险的假正常。 */
    if (gw_simbus_aiw_age_ms() > GW_SIM_AIW_TIMEOUT_MS)
    {
        gw_model_mark_quality(m, GW_PT_OIL_P, GW_Q_DISCONNECTED, "内部总线数据超时");
        gw_model_mark_quality(m, GW_PT_IN_P, GW_Q_DISCONNECTED, "内部总线数据超时");
        gw_model_mark_quality(m, GW_PT_OUT_P, GW_Q_DISCONNECTED, "内部总线数据超时");
        gw_model_mark_quality(m, GW_PT_WIND_T, GW_Q_DISCONNECTED, "内部总线数据超时");
        if (cfg->aiw_tank_temp >= 0)
        {
            gw_model_mark_quality(m, GW_PT_TANK_T, GW_Q_DISCONNECTED, "内部总线数据超时");
        }
        if (cfg->aiw_tank_outlet_temp >= 0)
        {
            gw_model_mark_quality(m, GW_PT_TANK_OUT_T, GW_Q_DISCONNECTED, "内部总线数据超时");
        }
        if (cfg->aiw_heater_surface_temp >= 0)
        {
            gw_model_mark_quality(m, GW_PT_HEATER_SURF_T, GW_Q_DISCONNECTED, "内部总线数据超时");
        }
        gw_model_mark_bool(m, GW_PT_BEARING, false, GW_Q_DISCONNECTED, "内部总线数据超时");
        gw_model_unlock(m);
        return;
    }

    SB_AIW(cfg->aiw_oil_pressure, raw);
    q = ma_to_eng(raw, cfg->ai_unit_ua, cfg->oil_p_min, cfg->oil_p_max, &val, &reason);
    gw_model_mark(m, GW_PT_OIL_P, val, q, reason);

    SB_AIW(cfg->aiw_inlet_pressure, raw);
    q = ma_to_eng(raw, cfg->ai_unit_ua, cfg->inlet_p_min, cfg->inlet_p_max, &val, &reason);
    gw_model_mark(m, GW_PT_IN_P, val, q, reason);

    SB_AIW(cfg->aiw_outlet_pressure, raw);
    q = ma_to_eng(raw, cfg->ai_unit_ua, cfg->outlet_p_min, cfg->outlet_p_max, &val, &reason);
    gw_model_mark(m, GW_PT_OUT_P, val, q, reason);

    SB_AIW(cfg->aiw_winding_temp, raw);
    q = pt100_to_eng(raw, cfg->pt100_unit_tenth, gw_pts[GW_PT_WIND_T].maximum,
                     "绕组温度超高限", &val, &reason);
    gw_model_mark(m, GW_PT_WIND_T, val, q, reason);

    if (cfg->aiw_tank_temp >= 0)
    {
        SB_AIW(cfg->aiw_tank_temp, raw);
        q = pt100_to_eng(raw, cfg->pt100_unit_tenth, gw_pts[GW_PT_TANK_T].maximum,
                         "水罐温度超高限", &val, &reason);
        gw_model_mark(m, GW_PT_TANK_T, val, q, reason);
    }
    if (cfg->aiw_tank_outlet_temp >= 0)
    {
        SB_AIW(cfg->aiw_tank_outlet_temp, raw);
        q = pt100_to_eng(raw, cfg->pt100_unit_tenth,
                         gw_pts[GW_PT_TANK_OUT_T].maximum,
                         "水罐出口温度超高限", &val, &reason);
        gw_model_mark(m, GW_PT_TANK_OUT_T, val, q, reason);
    }
    if (cfg->aiw_heater_surface_temp >= 0)
    {
        SB_AIW(cfg->aiw_heater_surface_temp, raw);
        q = pt100_to_eng(raw, cfg->pt100_unit_tenth,
                         gw_pts[GW_PT_HEATER_SURF_T].maximum,
                         "热源表面温度超高限", &val, &reason);
        gw_model_mark(m, GW_PT_HEATER_SURF_T, val, q, reason);
    }

    if (cfg->di_bearing_wear >= 0)
    {
        gw_simbus_get_di(cfg->di_bearing_wear, &di);
    }
    gw_model_mark_bool(m, GW_PT_BEARING, di != 0, GW_Q_GOOD, "");

    gw_model_unlock(m);
#undef SB_AIW
}

void gw_io_poll(gw_model_t *m, const gw_config_t *cfg)
{
    gw_io_raw_t raw;
    gw_quality_t q;
    const char *reason = "";
    double val;

    /* 虚拟总线模式：原始量来自 simbus 镜像，不需要 BladeDaemon 共享内存 */
    if (gw_simbus_active())
    {
        gw_io_sim_poll(m, cfg);
        return;
    }

    if (!s_attached)
    {
        /* 共享内存不可用：所有 IO 点报 disconnected */
        gw_model_lock(m);
        m->sys.shm_ok = false;
        gw_model_mark_quality(m, GW_PT_OIL_P, GW_Q_DISCONNECTED, "共享内存不可用");
        gw_model_mark_quality(m, GW_PT_IN_P, GW_Q_DISCONNECTED, "共享内存不可用");
        gw_model_mark_quality(m, GW_PT_OUT_P, GW_Q_DISCONNECTED, "共享内存不可用");
        gw_model_mark_quality(m, GW_PT_WIND_T, GW_Q_DISCONNECTED, "共享内存不可用");
        gw_model_mark_quality(m, GW_PT_BEARING, GW_Q_DISCONNECTED, "共享内存不可用");
        if (cfg->aiw_tank_temp >= 0)
        {
            gw_model_mark_quality(m, GW_PT_TANK_T, GW_Q_DISCONNECTED, "共享内存不可用");
        }
        if (cfg->aiw_tank_outlet_temp >= 0)
        {
            gw_model_mark_quality(m, GW_PT_TANK_OUT_T, GW_Q_DISCONNECTED,
                                  "共享内存不可用");
        }
        if (cfg->aiw_heater_surface_temp >= 0)
        {
            gw_model_mark_quality(m, GW_PT_HEATER_SURF_T, GW_Q_DISCONNECTED,
                                  "共享内存不可用");
        }
        gw_model_unlock(m);
        return;
    }

    if (read_raw(cfg, &raw) != 0)
    {
        if ((s_poll_errors++ % 100) == 0)
        {
            GW_LOGW("共享内存读取失败，累计 %u 次", s_poll_errors);
        }
        return;
    }

    gw_model_lock(m);

    m->sys.shm_ok = true;
    m->sys.blade_ready = (raw.blade_ready == 1);
    m->sys.blades_online = raw.blades_online;
    m->sys.canfd_online[0] = raw.canfd[0];
    m->sys.canfd_online[1] = raw.canfd[1];

    /* 模块就绪的那一刻补一次 TPDO 使能（手册要求应用侧置位） */
    if (raw.blade_ready == 1 && !s_tpdo_enabled)
    {
        if (set_tpdo_enable(1) == 0)
        {
            s_tpdo_enabled = true;
            GW_LOGI("扩展模块就绪，已置位 cmd_tpdo_enable");
        }
    }

    q = ma_to_eng(raw.oil, cfg->ai_unit_ua, cfg->oil_p_min, cfg->oil_p_max, &val, &reason);
    gw_model_mark(m, GW_PT_OIL_P, val, q, reason);

    q = ma_to_eng(raw.inlet, cfg->ai_unit_ua, cfg->inlet_p_min, cfg->inlet_p_max, &val, &reason);
    gw_model_mark(m, GW_PT_IN_P, val, q, reason);

    q = ma_to_eng(raw.outlet, cfg->ai_unit_ua, cfg->outlet_p_min, cfg->outlet_p_max, &val, &reason);
    gw_model_mark(m, GW_PT_OUT_P, val, q, reason);

    /* PT100：AIW 单位为 0.1℃ 时除以 10 */
    q = pt100_to_eng(raw.winding, cfg->pt100_unit_tenth,
                     gw_pts[GW_PT_WIND_T].maximum,
                     "绕组温度超高限", &val, &reason);
    gw_model_mark(m, GW_PT_WIND_T, val, q, reason);

    if (cfg->aiw_tank_temp >= 0)
    {
        q = pt100_to_eng(raw.tank, cfg->pt100_unit_tenth,
                         gw_pts[GW_PT_TANK_T].maximum,
                         "水罐温度超高限", &val, &reason);
        gw_model_mark(m, GW_PT_TANK_T, val, q, reason);
    }

    if (cfg->aiw_tank_outlet_temp >= 0)
    {
        q = pt100_to_eng(raw.tank_out, cfg->pt100_unit_tenth,
                         gw_pts[GW_PT_TANK_OUT_T].maximum,
                         "水罐出口温度超高限", &val, &reason);
        gw_model_mark(m, GW_PT_TANK_OUT_T, val, q, reason);
    }

    if (cfg->aiw_heater_surface_temp >= 0)
    {
        q = pt100_to_eng(raw.heater_surf, cfg->pt100_unit_tenth,
                         gw_pts[GW_PT_HEATER_SURF_T].maximum,
                         "热源表面温度超高限", &val, &reason);
        gw_model_mark(m, GW_PT_HEATER_SURF_T, val, q, reason);
    }

    gw_model_mark_bool(m, GW_PT_BEARING, raw.bearing != 0, GW_Q_GOOD, "");

    gw_model_unlock(m);
}
