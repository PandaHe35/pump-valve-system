/*************************************************************************************
 * gw_model.c —— 点表、质量码、快照与 JSON 视图、指令校验与幂等
 *************************************************************************************/
#include "gw_model.h"
#include "gw_pipes.h"
#include "gw_simbus.h"

#include <math.h>
#include <ctype.h>

#define GW_SYSTEM_ID "seawater.pump_rig"

/* ================================================================ 点表 */

const gw_pt_desc_t gw_pts[GW_PT_COUNT] = {
    [GW_PT_SPEED] = {
        "seawater.pump.speed", "泵实际转速反馈", "r/min", 0, 4000, 0.1, 0.5, false,
        "变频器 0x10040100 DATA 帧 b0~b1"},
    [GW_PT_FREQ] = {
        "seawater.pump.frequency", "变频器输出频率", "Hz", 0, 120, 0.5, 2, false,
        "变频器 0x10040500 FAULT 帧 b2~b3"},
    [GW_PT_VOLT] = {
        "seawater.pump.motor_voltage", "电机相电压", "V", 0, 400, 0.5, 2, false,
        "变频器 0x10040100 DATA 帧 b2~b3（0.1 V）"},
    [GW_PT_CURR] = {
        "seawater.pump.motor_current", "电机相电流", "A", 0, 60, 0.5, 2, false,
        "变频器 0x10040100 DATA 帧 b4~b5（0.1 A）"},
    [GW_PT_POWER] = {
        "seawater.pump_power.value", "泵组输入功率", "kW", 0, 100, 0.5, 2, false,
        "变频器 0x10040100 DATA 帧 b6~b7（W→kW）"},
    [GW_PT_OIL_P] = {
        "seawater.pump.oil_pressure.value", "电机油压", "MPa", 0, 0.6, 0.5, 2, false,
        "边缘 AI 4~20 mA（新增测点）"},
    [GW_PT_WIND_T] = {
        "seawater.pump.motor_winding_temperature", "电机绕组温度", "℃", 0, 150, 0.5, 2, false,
        "边缘 PT100"},
    [GW_PT_IN_P] = {
        "seawater.pump_inlet_pressure.value", "泵进口压力", "MPa", -0.1, 1.6, 0.5, 2, false,
        "边缘 AI 4~20 mA"},
    [GW_PT_OUT_P] = {
        "seawater.pump_outlet_pressure.value", "泵出口压力", "MPa", -0.1, 2.5, 0.5, 2, false,
        "边缘 AI 4~20 mA"},
    [GW_PT_FLOW] = {
        "seawater.flow.value", "泵总流量（实测优先）", "m³/h", 0, 500, 0.5, 2, false,
        "优先取流量计实测 AI4；无实测时按泵曲线反算"},
    [GW_PT_FLOW_METER] = {
        "seawater.flow_meter.value", "流量计实测流量", "m³/h", 0, 500, 0.5, 2, false,
        "边缘 AI 4~20 mA（AI4 / 107-108：4 mA→0，20 mA→500 m³/h）"},
    [GW_PT_TANK_T] = {
        "seawater.tank_temperature.value", "水罐温度", "℃", 0, 95, 0.5, 2, false,
        "边缘 PT100（默认未接线，需配置通道后启用）"},
    [GW_PT_TANK_OUT_T] = {
        "seawater.tank_outlet_temperature.value", "水罐出口温度", "℃", 0, 100, 0.5, 2, false,
        "边缘 PT100（AIW 由 aiw_tank_outlet_temp 配置）"},
    [GW_PT_HEATER_SURF_T] = {
        "seawater.surface_temperature.value", "热源表面温度", "℃", 0, 120, 0.5, 2, false,
        "边缘 PT100（AIW 由 aiw_heater_surface_temp 配置）"},
    [GW_PT_VIN] = {
        "seawater.inlet_valve.position", "进口阀实际阀位", "%", 0, 100, 0.1, 0.5, false,
        "ZigBee 0x00010100 状态帧 b2~b3（0.1 %）"},
    [GW_PT_VOUT] = {
        "seawater.outlet_valve.position", "出口阀实际阀位", "%", 0, 100, 0.1, 0.5, false,
        "ZigBee 0x00010100 状态帧 b2~b3（0.1 %）"},
    [GW_PT_VQ] = {
        "users.flow_valve.position", "流量调节阀实际阀位", "%", 0, 100, 0.1, 0.5, false,
        "ZigBee 0x00010100 状态帧 b2~b3（0.1 %）"},
    [GW_PT_VP] = {
        "users.pressure_valve.position", "压力调节阀实际阀位", "%", 0, 100, 0.1, 0.5, false,
        "ZigBee 0x00010100 状态帧 b2~b3（0.1 %）"},
    [GW_PT_DPQ] = {
        "users.flow_valve.differential_pressure", "流量调节阀压差", "kPa", 0, 300, 0.5, 2, false,
        "ZigBee 状态帧 AI1−AI2"},
    [GW_PT_DPP] = {
        "users.pressure_valve.differential_pressure", "压力调节阀压差", "kPa", 0, 300, 0.5, 2, false,
        "ZigBee 状态帧 AI1−AI2"},
    [GW_PT_BEARING] = {
        "seawater.pump.bearing_wear", "轴承磨损", "-", 0, 1, 0.1, 0.5, true,
        "边缘 DI"},
    [GW_PT_VFD_FAULT] = {
        "seawater.pump.vfd_fault", "变频器故障", "-", 0, 1, 0.5, 2, true,
        "变频器 0x10040500 FAULT 帧 b0 位图"},
    [GW_PT_RUN_FB] = {
        "seawater.pump.run_feedback", "泵运行反馈", "-", 0, 1, 0.1, 0.5, true,
        "由转速反馈判定（非独立干接点）"},
};

const gw_cmd_desc_t gw_cmds[GW_CMD_COUNT] = {
    [GW_CMD_SPEED] = { "seawater.pump.speed_setpoint", "泵转速给定", "r/min", 0, 2900 },
    [GW_CMD_VIN]   = { "seawater.inlet_valve.position_setpoint", "进口阀阀位给定", "%", 0, 100 },
    [GW_CMD_VOUT]  = { "seawater.outlet_valve.position_setpoint", "出口阀阀位给定", "%", 0, 100 },
    [GW_CMD_VQ]    = { "users.flow_valve.position_setpoint", "流量调节阀阀位给定", "%", 0, 100 },
    [GW_CMD_VP]    = { "users.pressure_valve.position_setpoint", "压力调节阀阀位给定", "%", 0, 100 },
};

/* ============================================================ 设备分组 */

typedef struct
{
    const char *id;
    const char *label;
    const char *kind;
    gw_pt_t     pts[16];
    int         npts;
    gw_cmd_t    cmds[2];
    int         ncmds;
} gw_dev_def_t;

static const gw_dev_def_t k_devs[] = {
    { .id = "seawater.pump", .label = "一体化海水泵组", .kind = "pump",
      .pts = { GW_PT_SPEED, GW_PT_FREQ, GW_PT_VOLT, GW_PT_CURR, GW_PT_POWER,
               GW_PT_OIL_P, GW_PT_WIND_T, GW_PT_IN_P, GW_PT_OUT_P, GW_PT_FLOW,
               GW_PT_TANK_T, GW_PT_BEARING, GW_PT_VFD_FAULT, GW_PT_RUN_FB },
      .npts = 14,
      .cmds = { GW_CMD_SPEED }, .ncmds = 1 },
    { .id = "seawater.thermal", .label = "水罐出口/热源温度", .kind = "sensor",
      .pts = { GW_PT_TANK_OUT_T, GW_PT_HEATER_SURF_T }, .npts = 2 },
    { .id = "seawater.flow_meter", .label = "流量计（AI4）", .kind = "sensor",
      .pts = { GW_PT_FLOW_METER }, .npts = 1 },
    { .id = "seawater.inlet_valve", .label = "进口阀", .kind = "valve",
      .pts = { GW_PT_VIN }, .npts = 1,
      .cmds = { GW_CMD_VIN }, .ncmds = 1 },
    { .id = "seawater.outlet_valve", .label = "出口阀", .kind = "valve",
      .pts = { GW_PT_VOUT }, .npts = 1,
      .cmds = { GW_CMD_VOUT }, .ncmds = 1 },
    { .id = "users.flow_valve", .label = "流量调节阀", .kind = "valve",
      .pts = { GW_PT_VQ, GW_PT_DPQ }, .npts = 2,
      .cmds = { GW_CMD_VQ }, .ncmds = 1 },
    { .id = "users.pressure_valve", .label = "压力调节阀", .kind = "valve",
      .pts = { GW_PT_VP, GW_PT_DPP }, .npts = 2,
      .cmds = { GW_CMD_VP }, .ncmds = 1 },
};

#define GW_DEV_COUNT ((int)(sizeof(k_devs) / sizeof(k_devs[0])))

/* ============================================================== 生命周期 */

void gw_model_init(gw_model_t *m, const gw_config_t *cfg)
{
    int i;

    memset(m, 0, sizeof(*m));
    pthread_mutex_init(&m->lock, NULL);
    m->cfg = cfg;
    m->t0_s = gw_now_s();
    m->t0_ms = gw_now_ms();

    for (i = 0; i < GW_PT_COUNT; i++)
    {
        m->rd[i].q = GW_Q_DISCONNECTED;
        gw_strcpy(m->rd[i].reason, sizeof(m->rd[i].reason), "未采集");
        m->rd[i].present = true;
    }
    /* 未接线的点不进入 manifest（对接要求：没有的仪表不能留空值报 good） */
    if (cfg->aiw_oil_pressure < 0)
    {
        m->rd[GW_PT_OIL_P].present = false;
    }
    if (cfg->aiw_tank_temp < 0)
    {
        m->rd[GW_PT_TANK_T].present = false;
    }
    if (cfg->aiw_tank_outlet_temp < 0)
    {
        m->rd[GW_PT_TANK_OUT_T].present = false;
    }
    if (cfg->aiw_heater_surface_temp < 0)
    {
        m->rd[GW_PT_HEATER_SURF_T].present = false;
    }
    if (!cfg->derive_flow && cfg->aiw_flow_meter < 0)
    {
        m->rd[GW_PT_FLOW].present = false;
    }
    /* 流量计未接线时该点不进 manifest；泵总流量仍可由派生逻辑给出 */
    if (cfg->aiw_flow_meter < 0)
    {
        m->rd[GW_PT_FLOW_METER].present = false;
    }

    m->sys.blades_expected = 0;
    m->sys.internal_live = true;     /* 采集线程会在首轮按 daemon 存活情况校正 */
    m->sys.daemon_alive = false;
    m->sys.daemon_seen_ms = 0;
    m->sys.vfd_state = GW_VFD_IDLE;
    for (i = 0; i < 4; i++)
    {
        m->sys.valve[i].state = cfg->valve_enable[i] ? GW_VALVE_STALE : GW_VALVE_OFF;
        m->sys.valve[i].addr = cfg->valve_addr[i];
        m->sys.valve[i].bound = false;
    }
}

void gw_model_lock(gw_model_t *m)
{
    pthread_mutex_lock(&m->lock);
}

void gw_model_unlock(gw_model_t *m)
{
    pthread_mutex_unlock(&m->lock);
}

double gw_model_now_s(const gw_model_t *m)
{
    return gw_now_s() - m->t0_s;
}

/* ================================================================ 写入 */

void gw_model_mark(gw_model_t *m, gw_pt_t pt, double value, gw_quality_t q, const char *reason)
{
    if (pt < 0 || pt >= GW_PT_COUNT)
    {
        return;
    }
    m->rd[pt].value = value;
    m->rd[pt].is_bool = false;
    m->rd[pt].q = q;
    m->rd[pt].t_ms = gw_now_ms();
    gw_strcpy(m->rd[pt].reason, sizeof(m->rd[pt].reason), reason ? reason : "");
}

void gw_model_mark_bool(gw_model_t *m, gw_pt_t pt, bool value, gw_quality_t q, const char *reason)
{
    if (pt < 0 || pt >= GW_PT_COUNT)
    {
        return;
    }
    m->rd[pt].bval = value;
    m->rd[pt].is_bool = true;
    m->rd[pt].q = q;
    m->rd[pt].t_ms = gw_now_ms();
    gw_strcpy(m->rd[pt].reason, sizeof(m->rd[pt].reason), reason ? reason : "");
}

void gw_model_mark_quality(gw_model_t *m, gw_pt_t pt, gw_quality_t q, const char *reason)
{
    if (pt < 0 || pt >= GW_PT_COUNT)
    {
        return;
    }
    m->rd[pt].q = q;
    if (reason)
    {
        gw_strcpy(m->rd[pt].reason, sizeof(m->rd[pt].reason), reason);
    }
}

void gw_model_set_present(gw_model_t *m, gw_pt_t pt, bool present)
{
    if (pt >= 0 && pt < GW_PT_COUNT)
    {
        m->rd[pt].present = present;
    }
}

void gw_model_apply_staleness(gw_model_t *m)
{
    uint64_t now = gw_now_ms();
    int i;
    for (i = 0; i < GW_PT_COUNT; i++)
    {
        gw_reading_t *r = &m->rd[i];
        if (!r->present || r->q != GW_Q_GOOD)
        {
            continue;
        }
        double age_s = (double)(now - r->t_ms) / 1000.0;
        if (age_s > gw_pts[i].stale_after_s)
        {
            r->q = GW_Q_STALE;
            snprintf(r->reason, sizeof(r->reason), "超过 %.1fs 未更新", gw_pts[i].stale_after_s);
        }
    }
}

/* ======================================================== 派生量 / 趋势 */

static double _density(const gw_model_t *m);
static double _head_m(const gw_model_t *m);
static double _efficiency_pct(const gw_model_t *m);

/* 泵曲线反算总流量：与终端 ControlModel.flow_from_head_m 同一公式。
 * Q = sqrt((shutoff·s² − H·ρg) / k_pump)，m³/s → m³/h。 */
static double derive_flow_m3h(const gw_model_t *m)
{
    const gw_config_t *c = m->cfg;
    double rated = (c && c->pump_rated_speed > 0.0) ? c->pump_rated_speed : 2600.0;
    double k     = (c && c->caps.pump_resistance > 0.0) ? c->caps.pump_resistance : 0.0;
    double shut  = (c && c->caps.shutoff_pa > 0.0) ? c->caps.shutoff_pa : 0.0;
    double s     = m->rd[GW_PT_SPEED].value / rated;
    double rho   = _density(m);

    if (s <= 0.0 || k <= 0.0 || shut <= 0.0)
    {
        return 0.0;
    }
    double head_pa = _head_m(m) * rho * 9.80665;
    if (head_pa < 0.0)
    {
        head_pa = 0.0;
    }
    double shut_s = shut * s * s;
    if (head_pa >= shut_s)
    {
        return 0.0;
    }
    return sqrt((shut_s - head_pa) / k) * 3600.0;
}

void gw_model_tick_derived(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms)
{
    gw_model_lock(m);

    if (m->rd[GW_PT_FLOW].present)
    {
        /* v1.3：有流量计实测就以实测为准。终端 capabilities.io.flow_point 仍指向
         * seawater.flow.value，因此终端不改代码即可拿到真实流量；实测断线/无信号时
         * 才退回泵曲线反算（derive_flow=1 时）。 */
        bool meter_ok = (cfg->aiw_flow_meter >= 0)
                        && m->rd[GW_PT_FLOW_METER].q == GW_Q_GOOD;
        if (meter_ok)
        {
            gw_model_mark(m, GW_PT_FLOW, m->rd[GW_PT_FLOW_METER].value, GW_Q_GOOD,
                          "流量计实测（AI4）");
        }
        else if (cfg->derive_flow)
        {
            if (m->rd[GW_PT_SPEED].q == GW_Q_GOOD
                && m->rd[GW_PT_IN_P].q == GW_Q_GOOD
                && m->rd[GW_PT_OUT_P].q == GW_Q_GOOD)
            {
                gw_model_mark(m, GW_PT_FLOW, derive_flow_m3h(m), GW_Q_GOOD,
                              "泵曲线反算（流量计无实测）");
            }
            else
            {
                gw_model_mark_quality(m, GW_PT_FLOW, GW_Q_DISCONNECTED,
                                      "缺少转速或泵两侧压力");
            }
        }
        else
        {
            gw_model_mark_quality(m, GW_PT_FLOW, GW_Q_DISCONNECTED,
                                  "流量计无实测且未启用派生");
        }
    }

    /* 趋势采样：500 ms 一条，供 /plant/state 的 history */
    if (m->hist_last_ms == 0 || now_ms - m->hist_last_ms >= 500)
    {
        m->hist_last_ms = now_ms;
        int idx = m->hist_head;
        m->hist[idx].time             = gw_model_now_s(m);
        m->hist[idx].flow_m3h         = m->rd[GW_PT_FLOW].value;
        m->hist[idx].head_m           = _head_m(m);
        m->hist[idx].pump_inlet_mpa   = m->rd[GW_PT_IN_P].value;
        m->hist[idx].pump_outlet_mpa  = m->rd[GW_PT_OUT_P].value;
        m->hist[idx].pump_speed_rpm   = m->rd[GW_PT_SPEED].value;
        m->hist[idx].surface_c        = m->rd[GW_PT_HEATER_SURF_T].present
                                        ? m->rd[GW_PT_HEATER_SURF_T].value : 0.0;
        m->hist[idx].pump_efficiency_pct = _efficiency_pct(m);
        m->hist[idx].power_kw         = m->rd[GW_PT_POWER].value;
        m->hist_head = (m->hist_head + 1) % GW_HIST_MAX;
        if (m->hist_count < GW_HIST_MAX)
        {
            m->hist_count++;
        }
    }

    gw_model_unlock(m);
}

/* ============================================================== Manifest */

static void emit_measurement(gw_json_t *j, gw_pt_t pt, double max_override)
{
    const gw_pt_desc_t *d = &gw_pts[pt];
    double maximum = (max_override > 0.0) ? max_override : d->maximum;
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "id", d->id);
    gw_json_kv_str(j, "label", d->label);
    gw_json_kv_str(j, "unit", d->unit);
    gw_json_kv_num(j, "minimum", d->minimum);
    gw_json_kv_num(j, "maximum", maximum);
    gw_json_kv_num(j, "sample_period_s", d->sample_period_s);
    gw_json_kv_num(j, "stale_after_s", d->stale_after_s);
    gw_json_kv_str(j, "signal_type", d->digital ? "digital" : "analog");
    gw_json_kv_str(j, "provenance", d->provenance);
    gw_json_obj_end(j);
}

/* 转速指令上限取 Capabilities 的额定转速，保证 Manifest 与 Capabilities 一致 */
static double cmd_max(const gw_model_t *m, int ci)
{
    if (ci == GW_CMD_SPEED && m->cfg->pump_rated_speed > 0.0)
    {
        return m->cfg->pump_rated_speed;
    }
    return gw_cmds[ci].maximum;
}

void gw_model_manifest(const gw_model_t *m, gw_json_t *j)
{
    int d, i;

    gw_json_obj_begin(j);
    gw_json_kv_str(j, "id", GW_SYSTEM_ID);
    gw_json_kv_str(j, "version", GW_PROTO_VERSION);
    gw_json_key(j, "devices");
    gw_json_arr_begin(j);
    for (d = 0; d < GW_DEV_COUNT; d++)
    {
        gw_json_obj_begin(j);
        gw_json_kv_str(j, "id", k_devs[d].id);
        gw_json_kv_str(j, "label", k_devs[d].label);
        gw_json_kv_str(j, "kind", k_devs[d].kind);

        gw_json_key(j, "measurements");
        gw_json_arr_begin(j);
        for (i = 0; i < k_devs[d].npts; i++)
        {
            if (!m->rd[k_devs[d].pts[i]].present)
            {
                continue;
            }
            emit_measurement(j, k_devs[d].pts[i],
                             k_devs[d].pts[i] == GW_PT_SPEED ? m->cfg->speed_range_max : 0.0);
        }
        gw_json_arr_end(j);

        gw_json_key(j, "commands");
        gw_json_arr_begin(j);
        for (i = 0; i < k_devs[d].ncmds; i++)
        {
            const gw_cmd_desc_t *c = &gw_cmds[k_devs[d].cmds[i]];
            gw_json_obj_begin(j);
            gw_json_kv_str(j, "id", c->id);
            gw_json_kv_str(j, "label", c->label);
            gw_json_kv_str(j, "unit", c->unit);
            gw_json_kv_num(j, "minimum", c->minimum);
            gw_json_kv_num(j, "maximum", cmd_max(m, k_devs[d].cmds[i]));
            gw_json_obj_end(j);
        }
        gw_json_arr_end(j);
        gw_json_obj_end(j);
    }
    gw_json_arr_end(j);
    gw_json_obj_end(j);
}

/* 内置理想管段（无元件、无高差），与 project 的默认配置一致。
 * 现场可按 [capabilities] pipes_file 指向的外部 JSON 覆盖。 */
static const struct
{
    const char *id;
    const char *label;
    const char *from;
    const char *to;
} k_pipes[] = {
    { "TANK_TO_IV",    "水罐出口 → 进口阀",      "TANK_OUT",     "IV_IN" },
    { "IV_TO_PUMP",    "进口阀 → 泵入口",        "IV_OUT",       "PUMP_IN" },
    { "PUMP_TO_OV",    "泵出口 → 出口阀",        "PUMP_OUT",     "OV_IN" },
    { "OV_TO_SUPPLY",  "出口阀 → 供液总管",      "OV_OUT",       "SUPPLY" },
    { "SUPPLY_TO_FCV", "供液总管 → 流量调节阀",  "SUPPLY",       "FCV_IN" },
    { "FCV_TO_TANK",   "流量调节阀 → 回水汇合点", "FCV_OUT",      "RETURN_MERGE" },
    { "SUPPLY_TO_PCV", "供液总管 → 压力调节阀",  "SUPPLY",       "PCV_IN" },
    { "PCV_TO_TANK",   "压力调节阀 → 回水汇合点", "PCV_OUT",      "RETURN_MERGE" },
    { "RETURN_TO_TANK","回水汇合点 → 水罐",      "RETURN_MERGE", "RETURN" },
    { "HEATER_TO_TANK","水罐 → 热源 → 水罐",     "RETURN",       "TANK" },
};
#define GW_PIPE_COUNT ((int)(sizeof(k_pipes) / sizeof(k_pipes[0])))

/* 管段来源：配了 [capabilities] pipes_file 就用文件里的（含元件与高差），
 * 否则退回内置理想管段。这一点很关键：终端 ControlModel 直接拿
 * capabilities.pipes 反算转速↔流量，理想管段在有摩擦损失的真机上会把
 * 流量算高，稳态就会出现偏差。 */
static int model_pipe_count(void)
{
    return gw_pipes_loaded() ? gw_pipes_count() : GW_PIPE_COUNT;
}

static void model_pipe_info(int i, const char **id, const char **label,
                            const char **from, const char **to, double *height,
                            int *ncomp, const gw_pipe_comp_t **comp)
{
    if (gw_pipes_loaded())
    {
        const gw_pipe_t *p = gw_pipes_at(i);
        *id = p->id;
        *label = p->label;
        *from = p->from;
        *to = p->to;
        *height = p->height_m;
        *ncomp = p->ncomp;
        *comp = p->comp;
        return;
    }
    *id = k_pipes[i].id;
    *label = k_pipes[i].label;
    *from = k_pipes[i].from;
    *to = k_pipes[i].to;
    *height = 0.0;
    *ncomp = 0;
    *comp = NULL;
}

/* 终端 control_model.py 认这两种元件：pipe（沿程）/ elbow（局部） */
static void emit_pipe_components(gw_json_t *j, int ncomp,
                                 const gw_pipe_comp_t *comp)
{
    int k;

    gw_json_key(j, "components");
    gw_json_arr_begin(j);
    for (k = 0; k < ncomp; k++)
    {
        gw_json_obj_begin(j);
        if (comp[k].kind == GW_PIPE_COMP_ELBOW)
        {
            gw_json_kv_str(j, "type", "elbow");
            gw_json_kv_int(j, "count", comp[k].count > 0 ? comp[k].count : 1);
            gw_json_kv_num(j, "k", comp[k].k);
            gw_json_kv_num(j, "diameter_m", comp[k].diameter_m);
        }
        else
        {
            gw_json_kv_str(j, "type", "pipe");
            gw_json_kv_num(j, "length_m", comp[k].length_m);
            gw_json_kv_num(j, "diameter_m", comp[k].diameter_m);
            gw_json_kv_num(j, "roughness_m", comp[k].roughness_m);
            gw_json_kv_num(j, "height_m", comp[k].height_m);
        }
        gw_json_obj_end(j);
    }
    gw_json_arr_end(j);
}

/* capabilities.pipes 与 state.pipe_segments 共用同一份数据 */
static void emit_pipes_array(gw_json_t *j)
{
    int i;
    int np = model_pipe_count();

    gw_json_arr_begin(j);
    for (i = 0; i < np; i++)
    {
        const char *id, *label, *from, *to;
        const gw_pipe_comp_t *comp;
        double height;
        int ncomp;

        model_pipe_info(i, &id, &label, &from, &to, &height, &ncomp, &comp);
        gw_json_obj_begin(j);
        gw_json_kv_str(j, "id", id);
        gw_json_kv_str(j, "label", label);
        gw_json_kv_str(j, "from_node", from);
        gw_json_kv_str(j, "to_node", to);
        gw_json_kv_num(j, "height_m", height);
        emit_pipe_components(j, ncomp, comp);
        gw_json_obj_end(j);
    }
    gw_json_arr_end(j);
}

/* ========================================================== Capabilities */

static const char *k_valve_names[4] = { "IV", "OV", "FCV", "PCV" };

void gw_model_capabilities(const gw_model_t *m, gw_json_t *j)
{
    const gw_config_t *c = m->cfg;
    int i;

    gw_json_obj_begin(j);
    gw_json_kv_str(j, "plant_id", GW_SYSTEM_ID);
    gw_json_kv_str(j, "version", GW_PROTO_VERSION);
    gw_json_kv_str(j, "medium", "sea");
    gw_json_kv_num(j, "reference_pressure_pa", c->caps.reference_pressure_pa);
    gw_json_kv_str(j, "pressure_reference", c->caps.pressure_reference);
    gw_json_kv_str(j, "pressure_reference_node", c->caps.pressure_reference_node);
    gw_json_kv_int(j, "initial_temperature_c", 25);
    gw_json_kv_num(j, "density_kg_m3", c->caps.density_kg_m3);

    gw_json_key(j, "efficiency");
    gw_json_obj_begin(j);
    gw_json_kv_num(j, "design_speed_rpm", c->caps.eff_design_speed);
    gw_json_kv_num(j, "bep_flow_m3h", c->caps.eff_bep_flow);
    gw_json_kv_num(j, "bep_head_m", c->caps.eff_bep_head);
    gw_json_kv_num(j, "bep_efficiency_pct", c->caps.eff_bep_pct);
    gw_json_kv_num(j, "high_efficiency_flow_min_m3h", c->caps.eff_q_min);
    gw_json_kv_num(j, "high_efficiency_flow_max_m3h", c->caps.eff_q_max);
    gw_json_obj_end(j);

    gw_json_key(j, "pump");
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "id", "P1");
    gw_json_kv_num(j, "rated_speed_rpm", c->pump_rated_speed);
    gw_json_kv_num(j, "rated_flow_m3h", c->pump_rated_flow);
    gw_json_kv_num(j, "rated_head_m", c->pump_rated_head);
    gw_json_kv_num(j, "shutoff_head_m", c->pump_shutoff_head);
    gw_json_kv_num(j, "shutoff_pa", c->caps.shutoff_pa);
    gw_json_kv_num(j, "resistance", c->caps.pump_resistance);
    gw_json_kv_num(j, "acceleration_time_s", c->caps.accel_s);
    gw_json_kv_num(j, "deceleration_time_s", c->caps.decel_s);
    gw_json_obj_end(j);

    gw_json_key(j, "tank");
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "id", "TANK");
    gw_json_kv_num(j, "resistance", c->caps.tank_resistance);
    gw_json_kv_num(j, "height_m", 0.0);   /* 水罐出入口高差；现场标定后可改 pipes_file */
    gw_json_obj_end(j);


    gw_json_key(j, "valves");
    gw_json_obj_begin(j);
    for (i = 0; i < 4; i++)
    {
        gw_json_key(j, k_valve_names[i]);
        gw_json_obj_begin(j);
        gw_json_kv_num(j, "k_full", c->caps.valve_k_full[i]);
        gw_json_kv_str(j, "characteristic", c->caps.valve_char[i]);
        gw_json_kv_num(j, "rangeability", c->caps.valve_rangeability[i]);
        gw_json_kv_num(j, "opening_time_s", c->caps.valve_open_s[i]);
        gw_json_kv_num(j, "closing_time_s", c->caps.valve_close_s[i]);
        gw_json_obj_end(j);
    }
    gw_json_obj_end(j);

    gw_json_key(j, "io");
    gw_json_obj_begin(j);
    gw_json_kv_num(j, "control_cycle_s", 0.5);
    gw_json_kv_str(j, "pressure_point", gw_pts[GW_PT_OUT_P].id);
    gw_json_kv_str(j, "flow_point", gw_pts[GW_PT_FLOW].id);
    gw_json_kv_str(j, "speed_point", gw_pts[GW_PT_SPEED].id);
    gw_json_obj_end(j);

    gw_json_key(j, "hard_limits");
    gw_json_obj_begin(j);
    gw_json_key(j, "speed_pct");
    gw_json_arr_begin(j);
    gw_json_int(j, 0);
    gw_json_int(j, 100);
    gw_json_arr_end(j);
    gw_json_key(j, "valve_position_pct");
    gw_json_arr_begin(j);
    gw_json_int(j, 0);
    gw_json_int(j, 100);
    gw_json_arr_end(j);
    gw_json_obj_end(j);

    gw_json_kv_str(j, "source", "plant_gateway 实测硬件；标定参数需现场确认");

    /* ---- 终端 ControlModel 需要的管段与介质参数（v1.2 补齐） ---- */
    gw_json_kv_num(j, "viscosity_pa_s", 1.0e-3);

    gw_json_key(j, "pipes");
    emit_pipes_array(j);

    gw_json_obj_end(j);
}

/* ================================================================ Frame */

static void emit_reading(gw_model_t *m, gw_json_t *j, gw_pt_t pt)
{
    const gw_pt_desc_t *d = &gw_pts[pt];
    const gw_reading_t *r = &m->rd[pt];
    double sampled = (r->t_ms > m->t0_ms) ? (double)(r->t_ms - m->t0_ms) / 1000.0 : 0.0;

    gw_json_obj_begin(j);
    gw_json_kv_str(j, "point_id", d->id);
    gw_json_key(j, "value");
    if (r->q == GW_Q_INVALID || r->q == GW_Q_DISCONNECTED)
    {
        gw_json_null(j);                 /* 无效点必须给 null，不能拿旧值充数 */
    }
    else if (r->is_bool)
    {
        gw_json_bool(j, r->bval);
    }
    else
    {
        gw_json_number(j, r->value);
    }
    gw_json_kv_str(j, "unit", d->unit);
    gw_json_kv_num(j, "sampled_at_s", sampled);
    gw_json_kv_str(j, "quality", gw_quality_name(r->q));
    gw_json_kv_str(j, "reason", r->reason);
    gw_json_obj_end(j);
}

void gw_model_frame(gw_model_t *m, gw_json_t *j)
{
    int d, i;

    m->seq++;
    m->frame_total++;

    gw_json_obj_begin(j);
    gw_json_kv_str(j, "system_id", GW_SYSTEM_ID);
    gw_json_kv_num(j, "time_s", gw_model_now_s(m));
    gw_json_kv_int(j, "sequence", (long long)m->seq);
    gw_json_key(j, "readings");
    gw_json_arr_begin(j);
    for (d = 0; d < GW_DEV_COUNT; d++)
    {
        for (i = 0; i < k_devs[d].npts; i++)
        {
            if (!m->rd[k_devs[d].pts[i]].present)
            {
                continue;
            }
            emit_reading(m, j, k_devs[d].pts[i]);
        }
    }
    gw_json_arr_end(j);
    gw_json_obj_end(j);
}

/* =============================================================== Health */

void gw_model_health(const gw_model_t *m, gw_json_t *j)
{
    int i, online = 0, valves_online = 0;
    uint64_t now = gw_now_ms();
    bool link_ok = m->sys.shm_ok && m->sys.blade_ready && m->sys.internal_live;

    for (i = 0; i < 8; i++)
    {
        if (m->sys.bus[i].online)
        {
            online++;
        }
    }
    for (i = 0; i < 4; i++)
    {
        if (m->sys.valve[i].bound)
        {
            valves_online++;
        }
    }

    gw_json_obj_begin(j);
    gw_json_kv_num(j, "time_s", gw_model_now_s(m));
    /* sim 后端：running 必须反映仿真物理层的时钟，否则 HMI 一按暂停，
     * 下一次读 health 又会被"运行中"覆盖回去。real 后端仍按对接说明 4.2
     * 表示"网关/现场通讯链路是否正常"。 */
    if (gw_simbus_virtual_sink())
    {
        bool clock_running = true;
        bool has_clock = (gw_simbus_plant_clock(&clock_running) == 0);
        gw_json_kv_bool(j, "running", has_clock ? clock_running : link_ok);
    }
    else
    {
        gw_json_kv_bool(j, "running", link_ok);
    }
    gw_json_kv_int(j, "speed", 1);
    if (link_ok)
    {
        gw_json_kv_null(j, "error");
    }
    else
    {
        const char *err;
        if (!m->sys.shm_ok)
        {
            err = "BladeDaemon 共享内存不可用";
        }
        else if (!m->sys.internal_live)
        {
            err = "内部总线数据停更（BladeDaemon 未运行或已卡死）";
        }
        else
        {
            err = "内部总线未就绪";
        }
        gw_json_kv_str(j, "error", err);
    }
    gw_json_kv_bool(j, "plc_connected", link_ok);
    gw_json_kv_str(j, "gateway_version", GW_VERSION);
    /* v1.3 修正 A1：内部总线实时性（daemon 消失后不再报假正常） */
    gw_json_kv_bool(j, "internal_live", m->sys.internal_live);
    gw_json_kv_bool(j, "daemon_alive", m->sys.daemon_alive);
    if (m->sys.daemon_seen_ms)
    {
        gw_json_kv_num(j, "daemon_age_s",
                       (double)(now - m->sys.daemon_seen_ms) / 1000.0);
    }
    else
    {
        gw_json_kv_null(j, "daemon_age_s");
    }
    /* v1.2：南向后端标识。HMI 据此显示“仿真链路 / 实机链路”。 */
    gw_json_kv_str(j, "backend_mode",
                   (m->cfg && m->cfg->backend_mode[0]) ? m->cfg->backend_mode : "real");

    /* v1.2：虚拟总线统计（链路诊断面板的数据源） */
    {
        gw_simbus_stats_t sb;
        gw_simbus_stats(&sb);
        gw_json_key(j, "simbus");
        gw_json_obj_begin(j);
        gw_json_kv_bool(j, "active", gw_simbus_active());
        gw_json_kv_bool(j, "connected", sb.connected);
        gw_json_kv_num(j, "last_rx_age_s", sb.last_rx_age_s);
        gw_json_kv_int(j, "rx_lines", (long long)sb.rx_lines);
        gw_json_kv_int(j, "tx_lines", (long long)sb.tx_lines);
        gw_json_kv_int(j, "bad_lines", (long long)sb.bad_lines);
        gw_json_kv_int(j, "can_rx", (long long)sb.can_rx);
        gw_json_kv_int(j, "can_tx", (long long)sb.can_tx);
        gw_json_kv_int(j, "zb_rx", (long long)sb.zb_rx);
        gw_json_kv_int(j, "zb_tx", (long long)sb.zb_tx);
        gw_json_kv_int(j, "aiw_rx", (long long)sb.aiw_rx);
        gw_json_kv_int(j, "plant_ctl_rx", (long long)sb.plant_ctl_rx);
        gw_json_kv_int(j, "reconnect", (long long)sb.reconnect);
        gw_json_obj_end(j);
    }
    gw_json_kv_int(j, "device_online_count", online);
    gw_json_kv_int(j, "blades_online", m->sys.blades_online);
    gw_json_kv_bool(j, "canfd0_online", m->sys.canfd_online[0] != 0);
    gw_json_kv_bool(j, "canfd1_online", m->sys.canfd_online[1] != 0);
    gw_json_kv_bool(j, "zigbee_serial_ok", m->sys.zb_serial_ok);
    gw_json_kv_bool(j, "zigbee_link_ok", m->sys.zb_link_ok);
    gw_json_kv_int(j, "zigbee_valves_online", valves_online);
    gw_json_kv_int(j, "zigbee_rx", (long long)m->sys.zb_rx);
    gw_json_kv_int(j, "zigbee_tx", (long long)m->sys.zb_tx);
    gw_json_kv_int(j, "zigbee_crc_err", (long long)m->sys.zb_crc_err);
    gw_json_kv_int(j, "cmd_total", (long long)m->cmd_total);
    gw_json_kv_int(j, "cmd_rejected", (long long)m->cmd_rejected);
    gw_json_kv_int(j, "cmd_duplicate", (long long)m->cmd_dup);
    gw_json_kv_int(j, "frame_total", (long long)m->frame_total);
    gw_json_kv_num(j, "last_heartbeat_age_s",
                   m->last_heartbeat_ms ? (double)(now - m->last_heartbeat_ms) / 1000.0 : -1.0);
    gw_json_obj_end(j);
}

/* ---- 派生量与小工具（v1.2） ------------------------------------------ */

static double _rated_speed(const gw_model_t *m)
{
    return (m->cfg && m->cfg->pump_rated_speed > 0.0) ? m->cfg->pump_rated_speed : 2600.0;
}

static double _density(const gw_model_t *m)
{
    return (m->cfg && m->cfg->water_density > 0.0) ? m->cfg->water_density : 998.0;
}

/* 泵两侧压差折算扬程（m）。与终端 ControlModel.pump_head_at 完全同一公式。 */
static double _head_m(const gw_model_t *m)
{
    if (m->rd[GW_PT_IN_P].q != GW_Q_GOOD || m->rd[GW_PT_OUT_P].q != GW_Q_GOOD)
    {
        return 0.0;
    }
    return (m->rd[GW_PT_OUT_P].value - m->rd[GW_PT_IN_P].value) * 1e6
           / (_density(m) * 9.80665);
}

static double _flow_m3s(const gw_model_t *m)
{
    return m->rd[GW_PT_FLOW].q == GW_Q_GOOD
           ? m->rd[GW_PT_FLOW].value / 3600.0 : 0.0;
}

static double _useful_kw(const gw_model_t *m)
{
    if (m->rd[GW_PT_OUT_P].q != GW_Q_GOOD || m->rd[GW_PT_IN_P].q != GW_Q_GOOD)
    {
        return 0.0;
    }
    double dp = (m->rd[GW_PT_OUT_P].value - m->rd[GW_PT_IN_P].value) * 1e6;
    return (dp > 0.0 ? dp : 0.0) * _flow_m3s(m) / 1000.0;
}

static double _efficiency_pct(const gw_model_t *m)
{
    double p = m->rd[GW_PT_POWER].value;
    return p > 1e-9 ? _useful_kw(m) / p * 100.0 : 0.0;
}

/* ---- 与终端 runtime.snapshot() / HMI 兼容的视图 -------------------------
 *
 * 终端 runtime.snapshot() 从 /plant/state 读 devices / metrics / history /
 * pipe_segments / time / sequence，并按键名过滤。这里严格按它的消费方式输出：
 *   - devices 以模型设备 ID（P1/IV/OV/FCV/PCV）为键；
 *   - 泵与阀的 actual/target 用 0~1 归一化值（HMI 内部再 ×100）；
 *   - metrics 的键名与 HMI_METRIC_FIELDS 一致。
 */
static void emit_devices_view(const gw_model_t *m, gw_json_t *j)
{
    int i;

    gw_json_key(j, "devices");
    gw_json_obj_begin(j);

    /* 泵：键 "P1"，与终端 runtime._hmi_devices 的 device_id 约定一致 */
    {
        double rated = _rated_speed(m);
        /* 质量码不好时必须发 null，不能发最后值：
         * 否则链路断了界面照样显示一个冻结的数字，看起来像"正常"。 */
        bool ok = m->rd[GW_PT_SPEED].q == GW_Q_GOOD;
        gw_json_key(j, "P1");
        gw_json_obj_begin(j);
        gw_json_kv_str(j, "id", "P1");
        gw_json_kv_str(j, "label", "一体化海水泵组");
        gw_json_kv_str(j, "kind", "pump");
        if (ok && rated > 0.0)
        {
            gw_json_kv_num(j, "actual", m->rd[GW_PT_SPEED].value / rated);
            gw_json_kv_num(j, "target", m->sys.vfd_target_rpm / rated);
        }
        else
        {
            gw_json_kv_null(j, "actual");
            gw_json_kv_null(j, "target");
        }
        if (m->rd[GW_PT_FLOW].q == GW_Q_GOOD)
        {
            gw_json_kv_num(j, "flow_m3h", m->rd[GW_PT_FLOW].value);
        }
        else
        {
            gw_json_kv_null(j, "flow_m3h");
        }
        gw_json_kv_str(j, "status", gw_vfd_state_name(m->sys.vfd_state));
        gw_json_kv_bool(j, "pressure_valid", m->rd[GW_PT_OUT_P].q == GW_Q_GOOD);
        gw_json_obj_end(j);
    }

    /* 四个阀门：键 IV/OV/FCV/PCV，actual/target 归一到 0~1 */
    for (i = 0; i < 4; i++)
    {
        static const char *ids[4]    = { "IV", "OV", "FCV", "PCV" };
        static const char *labels[4] = { "进口阀", "出口阀", "流量调节阀", "压力调节阀" };
        gw_json_key(j, ids[i]);
        gw_json_obj_begin(j);
        gw_json_kv_str(j, "id", ids[i]);
        gw_json_kv_str(j, "label", labels[i]);
        gw_json_kv_str(j, "kind", "valve");
        if (m->sys.valve[i].state != GW_VALVE_STALE)
        {
            gw_json_kv_num(j, "actual", m->sys.valve[i].fb_pct / 100.0);
            gw_json_kv_num(j, "target", m->sys.valve[i].sp_pct / 100.0);
        }
        else
        {
            gw_json_kv_null(j, "actual");
            gw_json_kv_null(j, "target");
        }
        gw_json_kv_str(j, "status", gw_valve_state_name(m->sys.valve[i].state));
        gw_json_obj_end(j);
    }

    /* 水罐 / 热源 / 十段管段：这些是**拓扑图元**，不是测量点。
     * 上位机的工艺流程图按设备 ID 找图元，缺任何一个都会留白，
     * 所以即使实机没有对应测点也必须发出来（数值恒定、状态 passive）。
     * 真正的工艺量仍由 metrics / readings 提供。 */
    {
        static const char *fixed_ids[2]    = { "TANK", "HEATER" };
        static const char *fixed_labels[2] = { "海水水罐", "热源" };
        static const char *fixed_kinds[2]  = { "tank", "heat_source" };
        for (i = 0; i < 2; i++)
        {
            gw_json_key(j, fixed_ids[i]);
            gw_json_obj_begin(j);
            gw_json_kv_str(j, "id", fixed_ids[i]);
            gw_json_kv_str(j, "label", fixed_labels[i]);
            gw_json_kv_str(j, "kind", fixed_kinds[i]);
            gw_json_kv_num(j, "actual", 1.0);
            gw_json_kv_num(j, "target", 1.0);
            gw_json_kv_str(j, "status", "passive");
            gw_json_obj_end(j);
        }
    }
    {
        static const char *pipe_ids[10] = {
            "TANK_TO_IV", "IV_TO_PUMP", "PUMP_TO_OV", "OV_TO_SUPPLY",
            "SUPPLY_TO_FCV", "SUPPLY_TO_PCV", "FCV_TO_TANK", "PCV_TO_TANK",
            "RETURN_TO_TANK", "HEATER_TO_TANK"
        };
        for (i = 0; i < 10; i++)
        {
            gw_json_key(j, pipe_ids[i]);
            gw_json_obj_begin(j);
            gw_json_kv_str(j, "id", pipe_ids[i]);
            gw_json_kv_str(j, "label", pipe_ids[i]);
            gw_json_kv_str(j, "kind", "pipe");
            gw_json_kv_num(j, "actual", 1.0);
            gw_json_kv_num(j, "target", 1.0);
            gw_json_kv_str(j, "status", "passive");
            gw_json_obj_end(j);
        }
    }
    gw_json_obj_end(j);

    gw_json_key(j, "metrics");
    gw_json_obj_begin(j);
    /* 同上：来源点质量码不好就发 null，避免冻结值伪装成正常读数 */
#define M_OR_NULL(key_, pt_)                                                  \
    do {                                                                      \
        if (m->rd[(pt_)].q == GW_Q_GOOD)                                      \
        {                                                                     \
            gw_json_kv_num(j, (key_), m->rd[(pt_)].value);                    \
        }                                                                     \
        else                                                                  \
        {                                                                     \
            gw_json_kv_null(j, (key_));                                       \
        }                                                                     \
    } while (0)

    M_OR_NULL("flow_m3h", GW_PT_FLOW);
    if (m->rd[GW_PT_IN_P].q == GW_Q_GOOD && m->rd[GW_PT_OUT_P].q == GW_Q_GOOD)
    {
        gw_json_kv_num(j, "head_m", _head_m(m));
    }
    else
    {
        gw_json_kv_null(j, "head_m");
    }
    M_OR_NULL("pump_inlet_mpa", GW_PT_IN_P);
    M_OR_NULL("pump_outlet_mpa", GW_PT_OUT_P);
    M_OR_NULL("pump_speed_rpm", GW_PT_SPEED);
    M_OR_NULL("power_kw", GW_PT_POWER);
    M_OR_NULL("pump_power_kw", GW_PT_POWER);
    if (m->rd[GW_PT_SPEED].q == GW_Q_GOOD && m->rd[GW_PT_FLOW].q == GW_Q_GOOD)
    {
        gw_json_kv_num(j, "pump_efficiency_pct", _efficiency_pct(m));
        gw_json_kv_num(j, "pump_useful_power_kw", _useful_kw(m));
    }
    else
    {
        gw_json_kv_null(j, "pump_efficiency_pct");
        gw_json_kv_null(j, "pump_useful_power_kw");
    }
#undef M_OR_NULL
    if (m->rd[GW_PT_HEATER_SURF_T].present)
    {
        if (m->rd[GW_PT_HEATER_SURF_T].q == GW_Q_GOOD)
        {
            gw_json_kv_num(j, "surface_c", m->rd[GW_PT_HEATER_SURF_T].value);
        }
        else
        {
            gw_json_kv_null(j, "surface_c");
        }
    }
    if (m->rd[GW_PT_TANK_T].present)
    {
        if (m->rd[GW_PT_TANK_T].q == GW_Q_GOOD)
        {
            gw_json_kv_num(j, "tank_c", m->rd[GW_PT_TANK_T].value);
        }
        else
        {
            gw_json_kv_null(j, "tank_c");
        }
    }
    if (m->rd[GW_PT_TANK_OUT_T].present)
    {
        if (m->rd[GW_PT_TANK_OUT_T].q == GW_Q_GOOD)
        {
            gw_json_kv_num(j, "tank_outlet_c", m->rd[GW_PT_TANK_OUT_T].value);
        }
        else
        {
            gw_json_kv_null(j, "tank_outlet_c");
        }
    }
    gw_json_obj_end(j);

    /* 通讯异常汇总成 warnings，HMI 直接展示 */
    gw_json_key(j, "warnings");
    gw_json_arr_begin(j);
    if (m->rd[GW_PT_SPEED].q != GW_Q_GOOD)
    {
        gw_json_string(j, "变频器数据不可用");
    }
    for (i = 0; i < 4; i++)
    {
        if (m->sys.valve[i].state == GW_VALVE_STALE)
        {
            gw_json_string(j, "阀门状态帧超时");
        }
    }
    if (m->sys.shm_ok && !m->sys.blade_ready)
    {
        gw_json_string(j, "扩展模块未就绪");
    }
    if (!m->sys.zb_serial_ok)
    {
        gw_json_string(j, "ZigBee 串口未打开");
    }
    else if (!m->sys.zb_link_ok)
    {
        gw_json_string(j, "ZigBee 链路无有效数据");
    }
    gw_json_arr_end(j);

    gw_json_key(j, "history");
    gw_json_arr_begin(j);
    for (int n = 0; n < m->hist_count; n++)
    {
        int idx = (m->hist_head - m->hist_count + n + GW_HIST_MAX) % GW_HIST_MAX;
        gw_json_obj_begin(j);
        gw_json_kv_num(j, "time", m->hist[idx].time);
        gw_json_kv_num(j, "flow_m3h", m->hist[idx].flow_m3h);
        gw_json_kv_num(j, "head_m", m->hist[idx].head_m);
        gw_json_kv_num(j, "pump_inlet_mpa", m->hist[idx].pump_inlet_mpa);
        gw_json_kv_num(j, "pump_outlet_mpa", m->hist[idx].pump_outlet_mpa);
        gw_json_kv_num(j, "pump_speed_rpm", m->hist[idx].pump_speed_rpm);
        gw_json_kv_num(j, "surface_c", m->hist[idx].surface_c);
        gw_json_kv_num(j, "pump_efficiency_pct", m->hist[idx].pump_efficiency_pct);
        gw_json_kv_num(j, "power_kw", m->hist[idx].power_kw);
        gw_json_obj_end(j);
    }
    gw_json_arr_end(j);

    /* 静态管段：HMI 拓扑依赖 id/label/from_node/to_node/components */
    gw_json_key(j, "pipe_segments");
    emit_pipes_array(j);

    gw_json_key(j, "events");
    gw_json_arr_begin(j);
    gw_json_arr_end(j);
}

void gw_model_state(const gw_model_t *m, gw_json_t *j)
{
    int i;

    gw_json_obj_begin(j);
    gw_json_kv_num(j, "time_s", gw_model_now_s(m));
    gw_json_kv_num(j, "time", gw_model_now_s(m));          /* 终端 snapshot() 用 time */
    gw_json_kv_int(j, "sequence", (long long)m->frame_total); /* 终端 snapshot() 用 sequence */
    gw_json_kv_str(j, "state", gw_vfd_state_name(m->sys.vfd_state));
    gw_json_kv_num(j, "vfd_target_rpm", m->sys.vfd_target_rpm);

    gw_json_key(j, "vfd");
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "state", gw_vfd_state_name(m->sys.vfd_state));
    gw_json_kv_num(j, "target_rpm", m->sys.vfd_target_rpm);
    gw_json_kv_num(j, "actual_rpm", m->rd[GW_PT_SPEED].value);
    gw_json_kv_int(j, "fault_bits", (long long)m->sys.vfd_fault_bits);
    gw_json_kv_int(j, "igbt_temperature_c", m->sys.vfd_igbt_c);
    gw_json_kv_int(j, "bus_voltage_v", m->sys.vfd_bus_v);
    gw_json_obj_end(j);

    gw_json_key(j, "internal_bus");
    gw_json_obj_begin(j);
    gw_json_kv_bool(j, "shm_ok", m->sys.shm_ok);
    gw_json_kv_bool(j, "blade_ready", m->sys.blade_ready);
    gw_json_kv_int(j, "blades_online", m->sys.blades_online);
    gw_json_kv_int(j, "blades_expected", m->sys.blades_expected);
    gw_json_kv_int(j, "canfd0_raw", m->sys.canfd_online[0]);
    gw_json_kv_int(j, "canfd1_raw", m->sys.canfd_online[1]);
    gw_json_kv_bool(j, "live", m->sys.internal_live);
    gw_json_kv_bool(j, "daemon_alive", m->sys.daemon_alive);
    gw_json_kv_int(j, "daemon_age_ms",
                   m->sys.daemon_seen_ms
                       ? (long long)(gw_now_ms() - m->sys.daemon_seen_ms) : -1);
    gw_json_obj_end(j);

    emit_devices_view(m, j);

    gw_json_key(j, "can");
    gw_json_arr_begin(j);
    for (i = 0; i < 8; i++)
    {
        gw_json_obj_begin(j);
        gw_json_kv_int(j, "channel", i);
        gw_json_kv_bool(j, "online", m->sys.bus[i].online);
        gw_json_kv_int(j, "rx", (long long)m->sys.bus[i].rx);
        gw_json_kv_int(j, "tx", (long long)m->sys.bus[i].tx);
        gw_json_kv_int(j, "err", (long long)m->sys.bus[i].err);
        gw_json_obj_end(j);
    }
    gw_json_arr_end(j);

    gw_json_key(j, "zigbee");
    gw_json_obj_begin(j);
    gw_json_kv_bool(j, "serial_ok", m->sys.zb_serial_ok);
    gw_json_kv_bool(j, "link_ok", m->sys.zb_link_ok);
    gw_json_kv_int(j, "rx", (long long)m->sys.zb_rx);
    gw_json_kv_int(j, "tx", (long long)m->sys.zb_tx);
    gw_json_kv_int(j, "crc_err", (long long)m->sys.zb_crc_err);
    gw_json_kv_int(j, "parse_err", (long long)m->sys.zb_parse_err);
    gw_json_kv_int(j, "io_err", (long long)m->sys.zb_io_err);
    gw_json_obj_end(j);

    gw_json_key(j, "valves");
    gw_json_arr_begin(j);
    for (i = 0; i < 4; i++)
    {
        gw_json_obj_begin(j);
        gw_json_kv_str(j, "device", k_valve_names[i]);
        gw_json_kv_str(j, "state", gw_valve_state_name(m->sys.valve[i].state));
        gw_json_kv_int(j, "addr", m->sys.valve[i].addr);
        gw_json_kv_bool(j, "bound", m->sys.valve[i].bound);
        gw_json_kv_num(j, "setpoint_pct", m->sys.valve[i].sp_pct);
        gw_json_kv_num(j, "feedback_pct", m->sys.valve[i].fb_pct);
        gw_json_kv_int(j, "status_bits", (long long)m->sys.valve[i].status_bits);
        gw_json_kv_int(j, "rx", (long long)m->sys.valve[i].rx);
        gw_json_kv_int(j, "tx", (long long)m->sys.valve[i].tx);
        gw_json_obj_end(j);
    }
    gw_json_arr_end(j);

    gw_json_key(j, "points");
    gw_json_obj_begin(j);
    for (i = 0; i < GW_PT_COUNT; i++)
    {
        const gw_reading_t *r = &m->rd[i];
        if (!r->present)
        {
            continue;
        }
        gw_json_key(j, gw_pts[i].id);
        gw_json_obj_begin(j);
        gw_json_key(j, "value");
        if (r->is_bool)
        {
            gw_json_bool(j, r->bval);
        }
        else
        {
            gw_json_number(j, r->value);
        }
        gw_json_kv_str(j, "quality", gw_quality_name(r->q));
        gw_json_kv_int(j, "age_ms", (long long)(gw_now_ms() - r->t_ms));
        gw_json_obj_end(j);
    }
    gw_json_obj_end(j);

    /* 工程页（/api/engineering/config）读 state["config"]/["model_parameters"]，
     * 缺 config 会直接 KeyError。这里给的是本网关实际生效的标定参数，不是仿真值。 */
    gw_json_key(j, "config");
    gw_model_capabilities(m, j);

    gw_json_key(j, "model_parameters");
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "note", "实机网关无仿真模型参数，控制算法在终端侧");
    gw_json_obj_end(j);

    gw_json_obj_end(j);
}

/* ============================================================= Topology */

void gw_model_topology(const gw_model_t *m, gw_json_t *j)
{
    const gw_config_t *c = m->cfg;
    int i;

    gw_json_obj_begin(j);
    gw_json_kv_str(j, "system_id", GW_SYSTEM_ID);

    gw_json_key(j, "internal");
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "transport", "CAN-FD / BladeDaemon 共享内存");
    gw_json_kv_str(j, "shm_key", "0x1234");
    gw_json_kv_str(j, "sem_key", "0x5678");
    gw_json_kv_int(j, "aiw_oil_pressure", c->aiw_oil_pressure);
    gw_json_kv_int(j, "aiw_inlet_pressure", c->aiw_inlet_pressure);
    gw_json_kv_int(j, "aiw_outlet_pressure", c->aiw_outlet_pressure);
    gw_json_kv_int(j, "aiw_flow_meter", c->aiw_flow_meter);
    gw_json_kv_int(j, "aiw_winding_temp", c->aiw_winding_temp);
    gw_json_kv_int(j, "aiw_tank_temp", c->aiw_tank_temp);
    gw_json_kv_int(j, "aiw_tank_outlet_temp", c->aiw_tank_outlet_temp);
    gw_json_kv_int(j, "aiw_heater_surface_temp", c->aiw_heater_surface_temp);
    gw_json_kv_int(j, "di_bearing_wear", c->di_bearing_wear);
    gw_json_obj_end(j);

    gw_json_key(j, "can_pump");
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "role", "pump_vfd");
    gw_json_kv_int(j, "channel", c->ch_pump);
    gw_json_kv_int(j, "baud_kbps", c->baud_kbps);
    gw_json_kv_str(j, "protocol", "0x1804xxxx / 0x1004xxxx");
    gw_json_obj_end(j);

    gw_json_key(j, "zigbee");
    gw_json_obj_begin(j);
    gw_json_kv_str(j, "transport", "ZigBee 透传 / RS485（ZBCOM-300IE）");
    gw_json_kv_str(j, "serial_device", c->zb_device);
    gw_json_kv_int(j, "baud", c->zb_baud);
    gw_json_kv_int(j, "channel", c->zb_channel);
    gw_json_kv_int(j, "pan_id", c->zb_pan_id);
    gw_json_kv_int(j, "local_addr", c->zb_local_addr);
    gw_json_kv_int(j, "send_mode", c->zb_send_mode);
    gw_json_key(j, "valves");
    gw_json_arr_begin(j);
    for (i = 0; i < 4; i++)
    {
        if (!c->valve_enable[i])
        {
            continue;
        }
        gw_json_obj_begin(j);
        gw_json_kv_str(j, "device", k_valve_names[i]);
        gw_json_kv_int(j, "addr", c->valve_addr[i]);
        gw_json_kv_int(j, "valve_id", c->valve_id[i]);
        gw_json_kv_bool(j, "bound", m->sys.valve[i].bound);
        gw_json_kv_str(j, "protocol", "0x08010100 / 0x00010100");
        gw_json_obj_end(j);
    }
    gw_json_arr_end(j);
    gw_json_obj_end(j);
    gw_json_obj_end(j);
}

/* ============================================================== 指令 */

static int find_cmd(const char *point_id)
{
    int i;
    for (i = 0; i < GW_CMD_COUNT; i++)
    {
        if (strcmp(gw_cmds[i].id, point_id) == 0)
        {
            return i;
        }
    }
    return -1;
}

static gw_cmd_cache_t *cache_lookup(gw_model_t *m, const char *command_id)
{
    int i;
    for (i = 0; i < GW_CMD_CACHE_SIZE; i++)
    {
        if (m->cache[i].used && strcmp(m->cache[i].command_id, command_id) == 0)
        {
            return &m->cache[i];
        }
    }
    return NULL;
}

int gw_model_command(gw_model_t *m, const char *point_id, double value,
                     const char *unit, const char *command_id, gw_receipt_t *out)
{
    memset(out, 0, sizeof(*out));
    gw_strcpy(out->point_id, sizeof(out->point_id), point_id ? point_id : "");
    gw_strcpy(out->command_id, sizeof(out->command_id), command_id ? command_id : "");
    out->accepted_at_s = gw_model_now_s(m);

    if (!point_id || !unit || !command_id || !command_id[0] || strlen(command_id) >= GW_CMD_ID_MAX)
    {
        gw_strcpy(out->status, sizeof(out->status), "bad_request");
        m->cmd_rejected++;
        return 400;
    }

    int ci = find_cmd(point_id);
    if (ci < 0)
    {
        gw_strcpy(out->status, sizeof(out->status), "unknown_point");
        m->cmd_rejected++;
        return 404;
    }

    /* 幂等：同一 command_id 且内容一致 → 返回上次回执，不重复执行 */
    gw_cmd_cache_t *hit = cache_lookup(m, command_id);
    if (hit)
    {
        if (strcmp(hit->point_id, point_id) == 0 && fabs(hit->value - value) < 1e-9)
        {
            out->accepted = true;
            out->duplicate = true;
            out->accepted_at_s = hit->accepted_at_s;
            gw_strcpy(out->status, sizeof(out->status), "accepted");
            m->cmd_dup++;
            return 200;
        }
        gw_strcpy(out->status, sizeof(out->status), "conflict");
        m->cmd_rejected++;
        return 409;
    }

    if (strcmp(unit, gw_cmds[ci].unit) != 0)
    {
        gw_strcpy(out->status, sizeof(out->status), "unit_mismatch");
        m->cmd_rejected++;
        return 422;
    }
    if (!isfinite(value))
    {
        gw_strcpy(out->status, sizeof(out->status), "not_finite");
        m->cmd_rejected++;
        return 422;
    }
    /* 不静默限幅：超范围直接拒绝；转速上限与 Capabilities 的额定转速一致 */
    if (value < gw_cmds[ci].minimum || value > cmd_max(m, ci))
    {
        gw_strcpy(out->status, sizeof(out->status), "out_of_range");
        m->cmd_rejected++;
        return 422;
    }

    m->sp[ci] = value;
    m->sp_ms[ci] = gw_now_ms();
    m->sp_valid[ci] = true;
    m->cmd_total++;
    out->accepted = true;
    out->duplicate = false;
    gw_strcpy(out->status, sizeof(out->status), "accepted");

    gw_cmd_cache_t *slot = &m->cache[m->cache_next];
    m->cache_next = (m->cache_next + 1) % GW_CMD_CACHE_SIZE;
    memset(slot, 0, sizeof(*slot));
    slot->used = true;
    gw_strcpy(slot->command_id, sizeof(slot->command_id), command_id);
    gw_strcpy(slot->point_id, sizeof(slot->point_id), point_id);
    slot->value = value;
    slot->accepted_at_s = out->accepted_at_s;

    GW_LOGI("指令 %s=%g%s cmd_id=%s", point_id, value, unit, command_id);
    return 200;
}
