/*************************************************************************************
 * gw_io.c —— 内部 CAN-FD 采集：4~20 mA / PT100 / DI 的读取与工程量换算
 *
 * 设备实配（2026-11 现场 blade.conf）：
 *   blade_3=do  blade_4=di  blade_5=ai  blade_6=ao  blade_7=pt100  blade_9=pi
 * 共享内存里的 AIW 序号是“全模块连续编号”，本文件通过配置项指定每个物理量
 * 落在哪个 AIW，避免把接线假设写死在代码里。
 *************************************************************************************/
#include "gw_io.h"
#include "gw_filter.h"
#include "gw_simbus.h"

#include <math.h>
#include <ctype.h>
#include <dirent.h>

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

/* 流量滤波（v1.3 增补）：中值 + EMA + 零死区。
 * 只在“有效样本”上推进；断线/超量程时清空状态，避免恢复后把旧值平滑进来。 */
static gw_filter_t s_flow_filter;
static bool        s_flow_filter_ready = false;
static uint64_t    s_flow_last_ms = 0;

static void flow_filter_init_once(const gw_config_t *cfg)
{
    int mode;

    if (s_flow_filter_ready)
    {
        return;
    }
    mode = gw_filter_mode_parse(cfg->flow_filter);
    if (mode < 0)
    {
        mode = GW_FILTER_NONE;      /* 配置层已校验，这里只做兜底 */
    }
    gw_filter_init(&s_flow_filter, (gw_filter_mode_t)mode,
                   cfg->flow_filter_window,
                   (double)cfg->flow_filter_tau_ms,
                   cfg->flow_zero_deadband);
    s_flow_filter_ready = true;
}

static void flow_filter_drop(void)
{
    gw_filter_reset(&s_flow_filter);
    s_flow_last_ms = 0;
}

/* ------------------------------------------------- 内部总线实时性（A1）
 *
 * BladeDaemon 只把数据写进共享内存，不提供时间戳/心跳字段；
 * 所以“总线是否还活着”用 daemon 进程是否存在来判：
 *   - 进程在（且不是僵尸）→ 刷新 last_seen；
 *   - 超过 liveness_timeout_s 没再看到 → 判失联，所有 IO 点报 disconnected，
 *     health.plc_connected 变 false，避免“冻结值继续报 good”。
 * 注意：这只覆盖 daemon 崩溃/被杀；daemon 活着但数据卡死的情况仍无法识别。 */
static bool        s_daemon_alive = false;
static bool        s_daemon_ever_seen = false;
static uint64_t    s_daemon_last_seen_ms = 0;
static uint64_t    s_daemon_last_check_ms = 0;
/* 数据新鲜度：AIW 原始值是否还在变化（进程名不匹配时的兜底判据） */
static bool        s_aiw_seen = false;
static uint64_t    s_aiw_hash = 0;
static uint64_t    s_aiw_last_change_ms = 0;

static bool proc_has_process(const char *name)
{
    DIR *d;
    struct dirent *e;
    bool found = false;

    if (!name || !name[0])
    {
        return false;
    }
    d = opendir("/proc");
    if (!d)
    {
        return false;
    }
    while ((e = readdir(d)) != NULL)
    {
        char path[64];
        char buf[256];
        FILE *f;
        char *l, *r;
        char state;

        if (!isdigit((unsigned char)e->d_name[0]))
        {
            continue;
        }
        snprintf(path, sizeof(path), "/proc/%s/stat", e->d_name);
        f = fopen(path, "r");
        if (!f)
        {
            continue;
        }
        if (fgets(buf, sizeof(buf), f))
        {
            l = strchr(buf, '(');
            r = strrchr(buf, ')');
            if (l && r && r > l)
            {
                *r = '\0';
                state = (r[1] == ' ' && r[2]) ? r[2] : '?';
                if (strcmp(l + 1, name) == 0 && state != 'Z')
                {
                    found = true;
                    fclose(f);
                    break;
                }
            }
        }
        fclose(f);
    }
    closedir(d);
    return found;
}

static void update_daemon_liveness(const gw_config_t *cfg, uint64_t now_ms)
{
    if (!cfg->internal_liveness_enable || !cfg->internal_daemon_name[0])
    {
        s_daemon_alive = true;      /* 未启用进程检查：按“活着”处理 */
        s_daemon_last_seen_ms = now_ms;
        return;
    }
    if (s_daemon_last_check_ms != 0 && now_ms - s_daemon_last_check_ms < 1000)
    {
        return;
    }
    s_daemon_last_check_ms = now_ms;
    if (proc_has_process(cfg->internal_daemon_name))
    {
        s_daemon_alive = true;
        s_daemon_ever_seen = true;
        s_daemon_last_seen_ms = now_ms;
    }
    else
    {
        s_daemon_alive = false;
    }
}

/* 内部总线是否仍在工作：
 *   1) 如果曾经匹配到 daemon 进程名（s_daemon_ever_seen）→ 以进程存活为准，
 *      进程消失 proc_timeout 即判失联（最快，默认 5 s）；
 *   2) 否则（进程名不对/在容器里/被改名）→ 退回“AIW 是否还在变化”，
 *      连续 data_timeout 没有任何原始值变化才判失联（默认 30 s），
 *      避免因进程名不匹配把所有 IO 误判成断开。 */
static bool internal_bus_live(const gw_config_t *cfg, uint64_t now_ms)
{
    bool proc_ok;
    bool data_ok;

    if (!cfg->internal_liveness_enable)
    {
        return true;
    }
    proc_ok = (cfg->internal_daemon_name[0] != '\0')
              && (s_daemon_last_seen_ms != 0)
              && ((now_ms - s_daemon_last_seen_ms)
                  <= (uint64_t)cfg->internal_liveness_timeout_s * 1000ULL);
    data_ok = s_aiw_seen
              && ((now_ms - s_aiw_last_change_ms)
                  <= (uint64_t)cfg->internal_data_timeout_s * 1000ULL);

    if (s_daemon_ever_seen)
    {
        return proc_ok;
    }
    return data_ok;
}

typedef struct
{
    uint16_t oil;
    uint16_t inlet;
    uint16_t outlet;
    uint16_t flow;
    uint16_t winding;
    uint16_t tank;
    uint16_t tank_out;
    uint16_t heater_surf;
    uint8_t  bearing;
    int32_t  blade_ready;
    int32_t  canfd[2];
    int      blades_online;
} gw_io_raw_t;

/* 所有参与判活的原始值做一次 FNV-1a 哈希；变化即认为数据在刷新 */
static uint64_t raw_hash(const gw_io_raw_t *r)
{
    uint64_t h = 1469598103934665603ULL;
    const uint16_t v[] = {
        r->oil, r->inlet, r->outlet, r->flow, r->winding,
        r->tank, r->tank_out, r->heater_surf, (uint16_t)r->bearing
    };
    size_t i;

    for (i = 0; i < sizeof(v) / sizeof(v[0]); i++)
    {
        h ^= v[i];
        h *= 1099511628211ULL;
    }
    h ^= (uint64_t)(uint32_t)r->blade_ready;
    h *= 1099511628211ULL;
    h ^= (uint64_t)(uint32_t)r->canfd[0];
    h *= 1099511628211ULL;
    h ^= (uint64_t)(uint32_t)r->canfd[1];
    h *= 1099511628211ULL;
    return h;
}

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
    s_daemon_last_seen_ms = 0;              /* 0 = 还没匹配到 daemon 进程 */
    s_daemon_last_check_ms = 0;
    s_daemon_alive = true;
    s_daemon_ever_seen = false;
    s_aiw_seen = false;
    s_aiw_hash = 0;
    s_aiw_last_change_ms = gw_now_ms();     /* 数据新鲜度给一个超时窗口 */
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
        s_daemon_alive = false;
        s_daemon_ever_seen = false;
        s_daemon_last_seen_ms = 0;
        s_daemon_last_check_ms = 0;
        s_aiw_seen = false;
        s_aiw_hash = 0;
        s_aiw_last_change_ms = 0;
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
    if (cfg->aiw_flow_meter >= 0 && cfg->aiw_flow_meter < MAX_AI_DATA_SIZE)
    {
        r->flow = s->aiData[cfg->aiw_flow_meter];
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

/* 流量计专用：断线/超量程判据用瞬时值，输出（含量程判断）用滤波值。
 * 与压力点不同，流量用于闭环反馈，原始 4~20 mA 噪声约 0.5% FS，
 * 零流量时还会偶尔跌破 4 mA 被判 out_of_range，故加中值+EMA+零死区。 */
static gw_quality_t flow_to_eng(const gw_config_t *cfg, uint16_t raw,
                                double *out, const char **reason)
{
    double ma = cfg->ai_unit_ua ? (double)raw / 1000.0 : (double)raw;
    double p, y, dt;
    uint64_t now;

    *out = cfg->flow_min;
    if (raw == 0 || ma <= GW_MA_OPEN_LO)
    {
        flow_filter_drop();
        *reason = "无信号";
        return GW_Q_INVALID;
    }
    if (ma < GW_MA_LOW_LIMIT)
    {
        flow_filter_drop();
        *reason = "低于 3.6mA，疑似断线";
        return GW_Q_INVALID;
    }

    p = cfg->flow_min + (ma - GW_MA_SPAN_LO)
        * (cfg->flow_max - cfg->flow_min) / (GW_MA_SPAN_HI - GW_MA_SPAN_LO);

    if (ma > GW_MA_HIGH_LIMIT)
    {
        *out = p;
        flow_filter_drop();
        *reason = "高于 21mA，超量程";
        return GW_Q_OUT_OF_RANGE;
    }

    flow_filter_init_once(cfg);
    now = gw_now_ms();
    if (s_flow_last_ms == 0)
    {
        dt = (cfg->io_poll_ms > 0) ? (double)cfg->io_poll_ms : 100.0;
    }
    else
    {
        dt = (double)(now - s_flow_last_ms);
    }
    if (dt < 1.0)
    {
        dt = 1.0;
    }
    if (dt > 5000.0)
    {
        dt = 5000.0;        /* 长时间无样本后不拿旧状态硬平滑 */
    }
    s_flow_last_ms = now;

    y = gw_filter_apply(&s_flow_filter, p, dt);
    *out = y;

    if (y < cfg->flow_min || y > cfg->flow_max)
    {
        *reason = "换算值超出量程";
        return GW_Q_OUT_OF_RANGE;
    }
    *reason = "";
    return GW_Q_GOOD;
}

/* 内总失联/共享内存不可用时，把所有内部 IO 点标为 disconnected。
 * 调用方必须已持有 model 锁。 */
static void mark_io_disconnected(gw_model_t *m, const gw_config_t *cfg, const char *reason)
{
    gw_model_mark_quality(m, GW_PT_OIL_P, GW_Q_DISCONNECTED, reason);
    gw_model_mark_quality(m, GW_PT_IN_P, GW_Q_DISCONNECTED, reason);
    gw_model_mark_quality(m, GW_PT_OUT_P, GW_Q_DISCONNECTED, reason);
    if (cfg->aiw_flow_meter >= 0)
    {
        gw_model_mark_quality(m, GW_PT_FLOW_METER, GW_Q_DISCONNECTED, reason);
    }
    gw_model_mark_quality(m, GW_PT_WIND_T, GW_Q_DISCONNECTED, reason);
    gw_model_mark_quality(m, GW_PT_BEARING, GW_Q_DISCONNECTED, reason);
    if (cfg->aiw_tank_temp >= 0)
    {
        gw_model_mark_quality(m, GW_PT_TANK_T, GW_Q_DISCONNECTED, reason);
    }
    if (cfg->aiw_tank_outlet_temp >= 0)
    {
        gw_model_mark_quality(m, GW_PT_TANK_OUT_T, GW_Q_DISCONNECTED, reason);
    }
    if (cfg->aiw_heater_surface_temp >= 0)
    {
        gw_model_mark_quality(m, GW_PT_HEATER_SURF_T, GW_Q_DISCONNECTED, reason);
    }
    flow_filter_drop();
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
    m->sys.internal_live = true;
    m->sys.daemon_alive = true;    /* 虚拟总线没有真实 daemon 进程 */
    m->sys.daemon_seen_ms = gw_now_ms();

    /* 内部总线断流判定：桥每轮都会重发全部 AIW，超过阈值没收到就说明断了。
     * 不判的话镜像里的最后一个值会被一直当成 good，界面上是危险的假正常。 */
    if (gw_simbus_aiw_age_ms() > GW_SIM_AIW_TIMEOUT_MS)
    {
        gw_model_mark_quality(m, GW_PT_OIL_P, GW_Q_DISCONNECTED, "内部总线数据超时");
        gw_model_mark_quality(m, GW_PT_IN_P, GW_Q_DISCONNECTED, "内部总线数据超时");
        gw_model_mark_quality(m, GW_PT_OUT_P, GW_Q_DISCONNECTED, "内部总线数据超时");
        if (cfg->aiw_flow_meter >= 0)
        {
            gw_model_mark_quality(m, GW_PT_FLOW_METER, GW_Q_DISCONNECTED,
                                  "内部总线数据超时");
        }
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
        flow_filter_drop();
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

    /* 流量计（v1.3）：4 mA → flow_min，20 mA → flow_max（默认 0~500 m³/h） */
    if (cfg->aiw_flow_meter >= 0)
    {
        SB_AIW(cfg->aiw_flow_meter, raw);
        q = flow_to_eng(cfg, raw, &val, &reason);
        gw_model_mark(m, GW_PT_FLOW_METER, val, q, reason);
    }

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
        m->sys.internal_live = false;
        m->sys.daemon_alive = s_daemon_alive;
        m->sys.daemon_seen_ms = s_daemon_last_seen_ms;
        mark_io_disconnected(m, cfg, "共享内存不可用");
        gw_model_unlock(m);
        return;
    }

    if (read_raw(cfg, &raw) != 0)
    {
        if ((s_poll_errors++ % 100) == 0)
        {
            GW_LOGW("共享内存读取失败，累计 %u 次", s_poll_errors);
        }
        flow_filter_drop();
        return;
    }

    /* ---- 内部总线实时性（v1.3 修正 A1）----
     * 先看数据是否还在刷新，再看 daemon 进程；
     * 两者都停 update 后判内总失联，不再把最后一帧当 good 上报。 */
    {
        uint64_t live_now = gw_now_ms();
        uint64_t h = raw_hash(&raw);
        bool live;

        if (!s_aiw_seen || h != s_aiw_hash)
        {
            s_aiw_hash = h;
            s_aiw_last_change_ms = live_now;
            s_aiw_seen = true;
        }
        update_daemon_liveness(cfg, live_now);
        live = internal_bus_live(cfg, live_now);

        gw_model_lock(m);
        m->sys.internal_live = live;
        m->sys.daemon_alive = s_daemon_alive;
        m->sys.daemon_seen_ms = s_daemon_last_seen_ms;
        if (!live)
        {
            mark_io_disconnected(m, cfg,
                                 "内部总线数据停更（BladeDaemon 未运行或已卡死）");
            gw_model_unlock(m);
            return;
        }
        gw_model_unlock(m);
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

    /* 流量计（v1.3）：AI4/AIW3 → 0~500 m³/h，含中值+EMA+零死区滤波 */
    if (cfg->aiw_flow_meter >= 0)
    {
        q = flow_to_eng(cfg, raw.flow, &val, &reason);
        gw_model_mark(m, GW_PT_FLOW_METER, val, q, reason);
    }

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
