/*************************************************************************************
 * gw_config.c —— 配置文件解析
 *
 * 格式：INI 风格 key = value，支持 [section]；'#' 或 ';' 开头为注释。
 * 键既可写全名（can.baud_kbps），也可写在对应 section 下（baud_kbps）。
 *************************************************************************************/
#include "gw_config.h"
#include "gw_common.h"
#include "gw_caps.h"
#include "gw_filter.h"
#include "gw_pipes.h"

#include <ctype.h>
#include <errno.h>
#include <string.h>

static char *trim(char *s)
{
    if (!s)
    {
        return s;
    }
    while (*s && isspace((unsigned char)*s))
    {
        s++;
    }
    char *end = s + strlen(s);
    while (end > s && isspace((unsigned char)end[-1]))
    {
        *--end = '\0';
    }
    return s;
}

void gw_config_defaults(gw_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));

    gw_strcpy(cfg->http_bind, sizeof(cfg->http_bind), "0.0.0.0");
    cfg->http_port   = 8766;

    cfg->log_level   = GW_LOG_INFO;
    cfg->log_target  = 3;
    gw_strcpy(cfg->log_path, sizeof(cfg->log_path), "/opt/plant_gateway/gateway.log");

    cfg->internal_enable  = 1;
    cfg->ready_timeout_s  = 30;
    /* 内部总线实时性（v1.3 修正 A1）：daemon 进程消失超过 5 s 判内部总线失联 */
    cfg->internal_liveness_enable    = 1;
    cfg->internal_liveness_timeout_s = 5;
    cfg->internal_data_timeout_s     = 30;
    gw_strcpy(cfg->internal_daemon_name, sizeof(cfg->internal_daemon_name), "ecu_daemon");
    cfg->ai_unit_ua       = 1;
    cfg->pt100_unit_tenth = 1;

    /* 现场默认接线假设：AI 模块 16 路 → AIW0~15；PT100 模块 → AIW16 起；DI 从 0 起。
     * v1.3 起按本终端实际接线：AI1=进口压力、AI2=出口压力、AI4=流量计；
     * 电机油压未接线（-1），不进入 manifest。 */
    cfg->aiw_oil_pressure    = -1;
    cfg->aiw_inlet_pressure  = 0;
    cfg->aiw_outlet_pressure = 1;
    cfg->aiw_flow_meter      = 3;
    cfg->aiw_winding_temp    = 16;
    cfg->aiw_tank_temp       = -1;
    cfg->aiw_tank_outlet_temp = -1;
    cfg->aiw_heater_surface_temp = -1;
    cfg->di_bearing_wear     = 0;

    cfg->oil_p_min     = 0.0;
    cfg->oil_p_max     = 0.6;
    cfg->inlet_p_min   = -0.1;
    cfg->inlet_p_max   = 0.3;
    cfg->outlet_p_min  = 0.0;
    cfg->outlet_p_max  = 0.6;
    /* 流量计：4 mA → 0 m³/h，20 mA → 500 m³/h（Q = 31.25 × (I − 4)） */
    cfg->flow_min      = 0.0;
    cfg->flow_max      = 500.0;
    /* 流量滤波（v1.3 增补）：中值(3) 抑尖峰 + EMA(300 ms) 抑白噪声 + 1 m³/h 零死区 */
    gw_strcpy(cfg->flow_filter, sizeof(cfg->flow_filter), "median_ema");
    cfg->flow_filter_window   = 3;
    cfg->flow_filter_tau_ms   = 300;
    cfg->flow_zero_deadband   = 1.0;

    cfg->can_enable   = 1;
    cfg->baud_kbps    = 500;
    cfg->ch_pump      = 0;

    /* ZigBee 四阀主站：承接 190905 泵控制器的网络身份（0x2001）。
     * 现场用 ZLG ZBCOM-300IE（成品 RS485 透传猫，内置 AW5161P2）；
     * 终端侧直接接 RS485A，tty 节点按现场枚举修改。 */
    cfg->zb_enable = 1;
    gw_strcpy(cfg->zb_device, sizeof(cfg->zb_device), "/dev/ttyS3");
    cfg->zb_baud               = 115200;
    cfg->zb_channel            = 0x19;
    cfg->zb_pan_id             = 0x1000;
    cfg->zb_local_addr         = 0x2001;
    cfg->zb_dst_addr           = 0x2010;
    cfg->zb_send_mode          = 1;
    cfg->zb_dev_mode           = 0;
    cfg->zb_configure_on_start = 0;   /* ZBCOM-300IE：只读校验，绝不发 AB BC CD */
    cfg->zb_config_timeout_ms  = 1500;
    cfg->zb_connect_retry_ms   = 2000;
    cfg->zb_poll_ms            = 500;
    cfg->zb_slot_ms            = 125;
    cfg->zb_status_timeout_ms  = 3000;

    cfg->valve_addr[0] = 0x2010;
    cfg->valve_addr[1] = 0x2020;
    cfg->valve_addr[2] = 0x2030;
    cfg->valve_addr[3] = 0x2040;
    cfg->valve_id[0]  = 0x10;
    cfg->valve_id[1]  = 0x20;
    cfg->valve_id[2]  = 0x30;
    cfg->valve_id[3]  = 0x40;
    cfg->valve_enable[0] = 1;
    cfg->valve_enable[1] = 1;
    cfg->valve_enable[2] = 1;
    cfg->valve_enable[3] = 1;
    gw_strcpy(cfg->valve_state_file, sizeof(cfg->valve_state_file),
              "/opt/plant_gateway/valve_state.conf");

    cfg->rpm_per_hz         = 60;
    cfg->start_speed_rpm    = 1500;
    cfg->start_time_s       = 15;
    cfg->ramp_step_ms       = 250;
    /* 死区取“半档 + 1 rpm”：一档 = rpm_per_hz（60 rpm）。
     * 小于半档 → 两个相邻档位都在带外，必然来回抖（B6）；
     * 等于整档 → 从任一档位起都判“到位”，可能停在偏一整档的位置（实测 50% 停在 48.5%）。
     * 取 31 rpm 可保证落在最近档位、且中点附近不抖。 */
    cfg->speed_deadband_rpm = 31;
    cfg->zero_means_stop    = 1;

    cfg->io_poll_ms               = 100;
    cfg->svc_cycle_ms             = 50;
    cfg->vfd_data_timeout_ms      = 1500;

    cfg->derive_flow       = 1;
    /* 额定值必须与终端 Capabilities 一致：终端当前按 2600 r/min 计算百分比 */
    cfg->pump_rated_speed  = 2600.0;
    cfg->pump_rated_flow   = 367.9;
    cfg->pump_rated_head   = 12.68;
    cfg->pump_shutoff_head = 23.06;
    cfg->head_offset_m     = 0.6;
    cfg->water_density     = 998.0;
    cfg->speed_range_max   = 3000.0;

    /* [backend] 默认接实机；sim 必须显式配置 */
    gw_strcpy(cfg->backend_mode, sizeof(cfg->backend_mode), "real");
    gw_strcpy(cfg->backend_sim_host, sizeof(cfg->backend_sim_host), "127.0.0.1");
    cfg->backend_sim_port       = 8776;
    cfg->backend_sim_timeout_ms = 800;
    cfg->pipes_file[0]          = '\0';
    cfg->capabilities_file[0]   = '\0';

    /* 能力参数默认值：与终端《对接实体机通讯说明 v1.0》4.4 节一致，
     * 这些是“仿真标定值”，实机必须用厂家曲线/阀门样本/现场标定替换 */
    cfg->caps.pump_resistance = 9729067.694;
    cfg->caps.tank_resistance = 10000.0;
    cfg->caps.shutoff_pa      = 225707.133;
    cfg->caps.valve_k_full[0] = 505237.5;
    cfg->caps.valve_k_full[1] = 505237.5;
    cfg->caps.valve_k_full[2] = 9980000.0;
    cfg->caps.valve_k_full[3] = 9980000.0;
    gw_strcpy(cfg->caps.valve_char[0], sizeof(cfg->caps.valve_char[0]), "linear");
    gw_strcpy(cfg->caps.valve_char[1], sizeof(cfg->caps.valve_char[1]), "linear");
    gw_strcpy(cfg->caps.valve_char[2], sizeof(cfg->caps.valve_char[2]), "equal_percentage");
    gw_strcpy(cfg->caps.valve_char[3], sizeof(cfg->caps.valve_char[3]), "linear");
    cfg->caps.valve_rangeability[0] = 50.0;
    cfg->caps.valve_rangeability[1] = 50.0;
    cfg->caps.valve_rangeability[2] = 50.0;
    cfg->caps.valve_rangeability[3] = 50.0;
    cfg->caps.valve_open_s[0]  = 5.0;
    cfg->caps.valve_open_s[1]  = 5.0;
    cfg->caps.valve_open_s[2]  = 10.0;
    cfg->caps.valve_open_s[3]  = 10.0;
    cfg->caps.valve_close_s[0] = 5.0;
    cfg->caps.valve_close_s[1] = 5.0;
    cfg->caps.valve_close_s[2] = 10.0;
    cfg->caps.valve_close_s[3] = 10.0;
    cfg->caps.density_kg_m3 = 998.0;
    cfg->caps.accel_s = 5.0;
    cfg->caps.decel_s = 5.0;

    /* 高效区（终端 ControlModel 用于 BEP 判断） */
    cfg->caps.eff_design_speed = 2600.0;
    cfg->caps.eff_bep_flow     = 367.9;
    cfg->caps.eff_bep_head     = 12.68;
    cfg->caps.eff_bep_pct      = 68.81;
    cfg->caps.eff_q_min        = 339.14;
    cfg->caps.eff_q_max        = 402.84;

    /* 0 压力面语义：终端据此判断压力基准 */
    gw_strcpy(cfg->caps.pressure_reference, sizeof(cfg->caps.pressure_reference), "tank_return");
    gw_strcpy(cfg->caps.pressure_reference_node, sizeof(cfg->caps.pressure_reference_node), "RETURN");
    cfg->caps.reference_pressure_pa = 0.0;
}

/* --------------------------------------------------------------- 查找 */

static const char *cfg_find(const gw_config_t *cfg, const char *section, const char *key)
{
    int i;
    /* 先按 section.key 精确匹配 */
    for (i = 0; i < cfg->pair_count; i++)
    {
        if (strcmp(cfg->pairs[i].section, section) == 0 &&
            strcmp(cfg->pairs[i].key, key) == 0)
        {
            return cfg->pairs[i].val;
        }
    }
    /* 再按不带 section 的裸键匹配 */
    for (i = 0; i < cfg->pair_count; i++)
    {
        if (cfg->pairs[i].section[0] == '\0' && strcmp(cfg->pairs[i].key, key) == 0)
        {
            return cfg->pairs[i].val;
        }
    }
    return NULL;
}

static int cfg_get_int(const gw_config_t *cfg, const char *sec, const char *key, int def)
{
    const char *v = cfg_find(cfg, sec, key);
    if (!v || !v[0])
    {
        return def;
    }
    return (int)strtol(v, NULL, 0);
}

static double cfg_get_dbl(const gw_config_t *cfg, const char *sec, const char *key, double def)
{
    const char *v = cfg_find(cfg, sec, key);
    if (!v || !v[0])
    {
        return def;
    }
    return strtod(v, NULL);
}

static void cfg_get_str(const gw_config_t *cfg, const char *sec, const char *key,
                        char *out, size_t cap, const char *def)
{
    const char *v = cfg_find(cfg, sec, key);
    gw_strcpy(out, cap, (v && v[0]) ? v : def);
}

/* 解析 "a,b,c,d" 形式的整数列表，不足 4 个时保留原值 */
static void cfg_parse_list4(const char *s, int out[4])
{
    if (!s || !s[0])
    {
        return;
    }
    const char *p = s;
    int i;
    for (i = 0; i < 4 && *p; i++)
    {
        char *end = NULL;
        long v = strtol(p, &end, 0);
        if (end == p)
        {
            break;
        }
        out[i] = (int)v;
        p = end;
        while (*p == ',' || isspace((unsigned char)*p))
        {
            p++;
        }
    }
}

/* 解析 "a,b,c,d" 形式的浮点列表 */
static void cfg_parse_dlist4(const char *s, double out[4])
{
    if (!s || !s[0])
    {
        return;
    }
    const char *p = s;
    int i;
    for (i = 0; i < 4 && *p; i++)
    {
        char *end = NULL;
        double v = strtod(p, &end);
        if (end == p)
        {
            break;
        }
        out[i] = v;
        p = end;
        while (*p == ',' || isspace((unsigned char)*p))
        {
            p++;
        }
    }
}

/* 解析 "s1,s2,s3,s4" 形式的字符串列表 */
static void cfg_parse_slist4(const char *s, char out[4][24])
{
    if (!s || !s[0])
    {
        return;
    }
    const char *p = s;
    int i;
    for (i = 0; i < 4 && *p; i++)
    {
        const char *comma = strchr(p, ',');
        size_t n = comma ? (size_t)(comma - p) : strlen(p);
        while (n > 0 && isspace((unsigned char)p[n - 1]))
        {
            n--;
        }
        while (n > 0 && isspace((unsigned char)*p))
        {
            p++;
            n--;
        }
        if (n >= 24)
        {
            n = 23;
        }
        memcpy(out[i], p, n);
        out[i][n] = '\0';
        if (!comma)
        {
            break;
        }
        p = comma + 1;
    }
}

/* --------------------------------------------------------------- 载入 */

int gw_config_load(gw_config_t *cfg, const char *path)
{
    int i;
    gw_config_defaults(cfg);

    if (!path || !path[0])
    {
        return 0;
    }

    FILE *fp = fopen(path, "r");
    if (!fp)
    {
        GW_LOGW("配置文件 %s 打开失败（%s），使用默认配置", path, strerror(errno));
        return -1;
    }

    char line[512];
    char section[32] = "";
    while (fgets(line, sizeof(line), fp))
    {
        char *s = trim(line);
        if (!s[0] || s[0] == '#' || s[0] == ';')
        {
            continue;
        }
        if (s[0] == '[')
        {
            char *close = strchr(s, ']');
            if (close)
            {
                *close = '\0';
                gw_strcpy(section, sizeof(section), trim(s + 1));
            }
            continue;
        }

        char *eq = strchr(s, '=');
        if (!eq)
        {
            continue;
        }
        *eq = '\0';
        char *key = trim(s);
        char *val = trim(eq + 1);

        /* 行尾注释：仅当 # 前有空白时截断，避免误伤路径中的 # */
        char *hash = strchr(val, '#');
        if (hash && hash > val && isspace((unsigned char)hash[-1]))
        {
            *hash = '\0';
            val = trim(val);
        }
        char *semi = strchr(val, ';');
        if (semi && semi > val && isspace((unsigned char)semi[-1]))
        {
            *semi = '\0';
            val = trim(val);
        }

        if (!key[0] || cfg->pair_count >= GW_CFG_MAX_PAIRS)
        {
            continue;
        }
        gw_cfg_pair_t *pair = &cfg->pairs[cfg->pair_count++];
        gw_strcpy(pair->section, sizeof(pair->section), section);
        gw_strcpy(pair->key, sizeof(pair->key), key);
        gw_strcpy(pair->val, sizeof(pair->val), val);
    }
    fclose(fp);

    /* ---- 逐项取值 ---- */
    cfg_get_str(cfg, "server", "http_bind", cfg->http_bind, sizeof(cfg->http_bind), cfg->http_bind);
    cfg->http_port = cfg_get_int(cfg, "server", "http_port", cfg->http_port);

    cfg->log_level  = cfg_get_int(cfg, "log", "log_level", cfg->log_level);
    cfg->log_target = cfg_get_int(cfg, "log", "log_target", cfg->log_target);
    cfg_get_str(cfg, "log", "log_file_path", cfg->log_path, sizeof(cfg->log_path), cfg->log_path);

    cfg->internal_enable  = cfg_get_int(cfg, "internal", "enable", cfg->internal_enable);
    cfg->ready_timeout_s  = cfg_get_int(cfg, "internal", "ready_timeout_s", cfg->ready_timeout_s);
    cfg->internal_liveness_enable = cfg_get_int(cfg, "internal", "liveness_enable",
                                                cfg->internal_liveness_enable);
    cfg->internal_liveness_timeout_s = cfg_get_int(cfg, "internal", "liveness_timeout_s",
                                                   cfg->internal_liveness_timeout_s);
    cfg->internal_data_timeout_s = cfg_get_int(cfg, "internal", "data_timeout_s",
                                               cfg->internal_data_timeout_s);
    cfg_get_str(cfg, "internal", "daemon_proc_name", cfg->internal_daemon_name,
                sizeof(cfg->internal_daemon_name), cfg->internal_daemon_name);
    cfg->ai_unit_ua       = cfg_get_int(cfg, "internal", "ai_unit_ua", cfg->ai_unit_ua);
    cfg->pt100_unit_tenth = cfg_get_int(cfg, "internal", "pt100_unit_tenth", cfg->pt100_unit_tenth);

    cfg->aiw_oil_pressure    = cfg_get_int(cfg, "io", "aiw_oil_pressure", cfg->aiw_oil_pressure);
    cfg->aiw_inlet_pressure  = cfg_get_int(cfg, "io", "aiw_inlet_pressure", cfg->aiw_inlet_pressure);
    cfg->aiw_outlet_pressure = cfg_get_int(cfg, "io", "aiw_outlet_pressure", cfg->aiw_outlet_pressure);
    cfg->aiw_flow_meter      = cfg_get_int(cfg, "io", "aiw_flow_meter", cfg->aiw_flow_meter);
    cfg->aiw_winding_temp    = cfg_get_int(cfg, "io", "aiw_winding_temp", cfg->aiw_winding_temp);
    cfg->aiw_tank_temp       = cfg_get_int(cfg, "io", "aiw_tank_temp", cfg->aiw_tank_temp);
    cfg->aiw_tank_outlet_temp = cfg_get_int(cfg, "io", "aiw_tank_outlet_temp",
                                            cfg->aiw_tank_outlet_temp);
    cfg->aiw_heater_surface_temp = cfg_get_int(cfg, "io", "aiw_heater_surface_temp",
                                               cfg->aiw_heater_surface_temp);
    cfg->di_bearing_wear     = cfg_get_int(cfg, "io", "di_bearing_wear", cfg->di_bearing_wear);

    cfg->oil_p_min     = cfg_get_dbl(cfg, "io", "oil_p_min", cfg->oil_p_min);
    cfg->oil_p_max     = cfg_get_dbl(cfg, "io", "oil_p_max", cfg->oil_p_max);
    cfg->inlet_p_min   = cfg_get_dbl(cfg, "io", "inlet_p_min", cfg->inlet_p_min);
    cfg->inlet_p_max   = cfg_get_dbl(cfg, "io", "inlet_p_max", cfg->inlet_p_max);
    cfg->outlet_p_min  = cfg_get_dbl(cfg, "io", "outlet_p_min", cfg->outlet_p_min);
    cfg->outlet_p_max  = cfg_get_dbl(cfg, "io", "outlet_p_max", cfg->outlet_p_max);
    cfg->flow_min      = cfg_get_dbl(cfg, "io", "flow_min", cfg->flow_min);
    cfg->flow_max      = cfg_get_dbl(cfg, "io", "flow_max", cfg->flow_max);
    cfg_get_str(cfg, "io", "flow_filter", cfg->flow_filter,
                sizeof(cfg->flow_filter), cfg->flow_filter);
    cfg->flow_filter_window   = cfg_get_int(cfg, "io", "flow_filter_window", cfg->flow_filter_window);
    cfg->flow_filter_tau_ms   = cfg_get_int(cfg, "io", "flow_filter_tau_ms", cfg->flow_filter_tau_ms);
    cfg->flow_zero_deadband   = cfg_get_dbl(cfg, "io", "flow_zero_deadband", cfg->flow_zero_deadband);

    cfg->can_enable = cfg_get_int(cfg, "can", "enable", cfg->can_enable);
    cfg->baud_kbps  = cfg_get_int(cfg, "can", "baud_kbps", cfg->baud_kbps);
    cfg->ch_pump    = cfg_get_int(cfg, "can", "ch_pump", cfg->ch_pump);

    /* ---- [zigbee] 四阀主站 ---- */
    cfg->zb_enable = cfg_get_int(cfg, "zigbee", "enable", cfg->zb_enable);
    cfg_get_str(cfg, "zigbee", "serial_device", cfg->zb_device, sizeof(cfg->zb_device), cfg->zb_device);
    cfg->zb_baud               = cfg_get_int(cfg, "zigbee", "baud", cfg->zb_baud);
    cfg->zb_channel            = cfg_get_int(cfg, "zigbee", "channel", cfg->zb_channel);
    cfg->zb_pan_id             = cfg_get_int(cfg, "zigbee", "pan_id", cfg->zb_pan_id);
    cfg->zb_local_addr         = cfg_get_int(cfg, "zigbee", "local_addr", cfg->zb_local_addr);
    cfg->zb_dst_addr           = cfg_get_int(cfg, "zigbee", "dst_addr", cfg->zb_dst_addr);
    cfg->zb_send_mode          = cfg_get_int(cfg, "zigbee", "send_mode", cfg->zb_send_mode);
    cfg->zb_dev_mode           = cfg_get_int(cfg, "zigbee", "dev_mode", cfg->zb_dev_mode);
    cfg->zb_configure_on_start = cfg_get_int(cfg, "zigbee", "configure_on_start", cfg->zb_configure_on_start);
    cfg->zb_config_timeout_ms  = cfg_get_int(cfg, "zigbee", "config_timeout_ms", cfg->zb_config_timeout_ms);
    cfg->zb_connect_retry_ms   = cfg_get_int(cfg, "zigbee", "connect_retry_ms", cfg->zb_connect_retry_ms);
    cfg->zb_poll_ms            = cfg_get_int(cfg, "zigbee", "poll_ms", cfg->zb_poll_ms);
    cfg->zb_slot_ms            = cfg_get_int(cfg, "zigbee", "slot_ms", cfg->zb_slot_ms);
    cfg->zb_status_timeout_ms  = cfg_get_int(cfg, "zigbee", "status_timeout_ms", cfg->zb_status_timeout_ms);
    cfg_parse_list4(cfg_find(cfg, "zigbee", "valve_addrs"), cfg->valve_addr);
    cfg_parse_list4(cfg_find(cfg, "zigbee", "valve_enable"), cfg->valve_enable);
    /* valve_ids 允许从旧的 [can] 段读取，便于现场沿用 v1.0 配置文件 */
    {
        const char *vids = cfg_find(cfg, "zigbee", "valve_ids");
        if (!vids)
        {
            vids = cfg_find(cfg, "can", "valve_ids");
        }
        cfg_parse_list4(vids, cfg->valve_id);
    }
    cfg_get_str(cfg, "zigbee", "valve_state_file",
                cfg->valve_state_file, sizeof(cfg->valve_state_file),
                cfg->valve_state_file);
    if (!cfg->zb_enable)
    {
        /* ZigBee 关闭时不要把四阀继续标成“启用但超时”，直接按未启用处理 */
        for (i = 0; i < 4; i++)
        {
            cfg->valve_enable[i] = 0;
        }
    }

    cfg->rpm_per_hz         = cfg_get_int(cfg, "can", "rpm_per_hz", cfg->rpm_per_hz);
    cfg->start_speed_rpm    = cfg_get_int(cfg, "can", "start_speed_rpm", cfg->start_speed_rpm);
    cfg->start_time_s       = cfg_get_int(cfg, "can", "start_time_s", cfg->start_time_s);
    cfg->ramp_step_ms       = cfg_get_int(cfg, "can", "ramp_step_ms", cfg->ramp_step_ms);
    cfg->speed_deadband_rpm = cfg_get_int(cfg, "can", "speed_deadband_rpm", cfg->speed_deadband_rpm);
    cfg->zero_means_stop    = cfg_get_int(cfg, "can", "zero_means_stop", cfg->zero_means_stop);

    cfg->io_poll_ms          = cfg_get_int(cfg, "service", "io_poll_ms", cfg->io_poll_ms);
    cfg->svc_cycle_ms        = cfg_get_int(cfg, "service", "svc_cycle_ms", cfg->svc_cycle_ms);
    cfg->vfd_data_timeout_ms = cfg_get_int(cfg, "service", "vfd_data_timeout_ms", cfg->vfd_data_timeout_ms);

    cfg->derive_flow       = cfg_get_int(cfg, "derived", "derive_flow", cfg->derive_flow);
    cfg->pump_rated_speed  = cfg_get_dbl(cfg, "derived", "pump_rated_speed", cfg->pump_rated_speed);
    cfg->pump_rated_flow   = cfg_get_dbl(cfg, "derived", "pump_rated_flow", cfg->pump_rated_flow);
    cfg->pump_rated_head   = cfg_get_dbl(cfg, "derived", "pump_rated_head", cfg->pump_rated_head);
    cfg->pump_shutoff_head = cfg_get_dbl(cfg, "derived", "pump_shutoff_head", cfg->pump_shutoff_head);
    cfg->head_offset_m     = cfg_get_dbl(cfg, "derived", "head_offset_m", cfg->head_offset_m);
    cfg->water_density     = cfg_get_dbl(cfg, "derived", "water_density", cfg->water_density);
    cfg->speed_range_max   = cfg_get_dbl(cfg, "derived", "speed_range_max", cfg->speed_range_max);

    /* [backend] 南向后端 */
    cfg_get_str(cfg, "backend", "mode", cfg->backend_mode,
                sizeof(cfg->backend_mode), cfg->backend_mode);
    cfg_get_str(cfg, "backend", "sim_host", cfg->backend_sim_host,
                sizeof(cfg->backend_sim_host), cfg->backend_sim_host);
    cfg->backend_sim_port       = cfg_get_int(cfg, "backend", "sim_port", cfg->backend_sim_port);
    cfg->backend_sim_timeout_ms = cfg_get_int(cfg, "backend", "sim_timeout_ms",
                                              cfg->backend_sim_timeout_ms);

    /* [capabilities] 标定文件：整份（推荐）与只有管段（兜底） */
    cfg_get_str(cfg, "capabilities", "capabilities_file", cfg->capabilities_file,
                sizeof(cfg->capabilities_file), cfg->capabilities_file);
    cfg_get_str(cfg, "capabilities", "pipes_file", cfg->pipes_file,
                sizeof(cfg->pipes_file), cfg->pipes_file);

    cfg->caps.pump_resistance = cfg_get_dbl(cfg, "capabilities", "pump_resistance", cfg->caps.pump_resistance);
    cfg->caps.tank_resistance = cfg_get_dbl(cfg, "capabilities", "tank_resistance", cfg->caps.tank_resistance);
    cfg->caps.shutoff_pa      = cfg_get_dbl(cfg, "capabilities", "shutoff_pa", cfg->caps.shutoff_pa);
    cfg->caps.density_kg_m3   = cfg_get_dbl(cfg, "capabilities", "density_kg_m3", cfg->caps.density_kg_m3);
    cfg->caps.accel_s         = cfg_get_dbl(cfg, "capabilities", "accel_s", cfg->caps.accel_s);
    cfg->caps.decel_s         = cfg_get_dbl(cfg, "capabilities", "decel_s", cfg->caps.decel_s);
    cfg_parse_dlist4(cfg_find(cfg, "capabilities", "valve_k_full"), cfg->caps.valve_k_full);
    cfg_parse_dlist4(cfg_find(cfg, "capabilities", "valve_rangeability"), cfg->caps.valve_rangeability);
    cfg_parse_slist4(cfg_find(cfg, "capabilities", "valve_char"), cfg->caps.valve_char);
    cfg_parse_dlist4(cfg_find(cfg, "capabilities", "valve_open_s"), cfg->caps.valve_open_s);
    cfg_parse_dlist4(cfg_find(cfg, "capabilities", "valve_close_s"), cfg->caps.valve_close_s);
    cfg->caps.eff_design_speed = cfg_get_dbl(cfg, "capabilities", "eff_design_speed", cfg->caps.eff_design_speed);
    cfg->caps.eff_bep_flow     = cfg_get_dbl(cfg, "capabilities", "eff_bep_flow", cfg->caps.eff_bep_flow);
    cfg->caps.eff_bep_head     = cfg_get_dbl(cfg, "capabilities", "eff_bep_head", cfg->caps.eff_bep_head);
    cfg->caps.eff_bep_pct      = cfg_get_dbl(cfg, "capabilities", "eff_bep_pct", cfg->caps.eff_bep_pct);
    cfg->caps.eff_q_min        = cfg_get_dbl(cfg, "capabilities", "eff_q_min", cfg->caps.eff_q_min);
    cfg->caps.eff_q_max        = cfg_get_dbl(cfg, "capabilities", "eff_q_max", cfg->caps.eff_q_max);
    cfg_get_str(cfg, "capabilities", "pressure_reference",
                cfg->caps.pressure_reference, sizeof(cfg->caps.pressure_reference),
                cfg->caps.pressure_reference);
    cfg_get_str(cfg, "capabilities", "pressure_reference_node",
                cfg->caps.pressure_reference_node, sizeof(cfg->caps.pressure_reference_node),
                cfg->caps.pressure_reference_node);
    cfg->caps.reference_pressure_pa = cfg_get_dbl(cfg, "capabilities", "reference_pressure_pa",
                                                  cfg->caps.reference_pressure_pa);

    /* 量程兜底 */
    if (cfg->http_port <= 0 || cfg->http_port > 65535)
    {
        cfg->http_port = 8766;
    }
    if (cfg->io_poll_ms < 20)  cfg->io_poll_ms = 20;
    if (cfg->svc_cycle_ms < 10) cfg->svc_cycle_ms = 10;
    if (cfg->rpm_per_hz <= 0)  cfg->rpm_per_hz = 60;
    if (cfg->zb_slot_ms < 30)  cfg->zb_slot_ms = 30;
    if (cfg->zb_poll_ms < cfg->zb_slot_ms) cfg->zb_poll_ms = cfg->zb_slot_ms;
    if (cfg->zb_status_timeout_ms < 1000) cfg->zb_status_timeout_ms = 1000;

    return 0;
}

int gw_config_validate(const gw_config_t *cfg)
{
    int i, k, ret = 0;

    if (cfg->ch_pump < 0 || cfg->ch_pump > 7)
    {
        GW_LOGE("ch_pump=%d 非法（0~7）", cfg->ch_pump);
        ret = -1;
    }

    /* ---- 内部总线实时性（v1.3 修正 A1） ---- */
    if (cfg->internal_liveness_timeout_s < 1 || cfg->internal_liveness_timeout_s > 600)
    {
        GW_LOGE("internal.liveness_timeout_s=%d 非法（1~600）",
                cfg->internal_liveness_timeout_s);
        ret = -1;
    }
    if (cfg->internal_data_timeout_s < 1 || cfg->internal_data_timeout_s > 3600)
    {
        GW_LOGE("internal.data_timeout_s=%d 非法（1~3600）",
                cfg->internal_data_timeout_s);
        ret = -1;
    }
    if (cfg->internal_liveness_enable && !cfg->internal_daemon_name[0])
    {
        GW_LOGW("internal.liveness_enable=1 但 daemon_proc_name 为空："
                "内部总线实时性检查将跳过（等同于关闭）");
    }

    /* ---- CAN SET 帧字段范围（v1.3 修正 B3） ----
     * SET 帧里启动时间是 1 字节、启动转速是 2 字节有符号数；
     * 超范围会被截断成错误的启动报文，必须在配置阶段拦住。 */
    if (cfg->start_time_s < 1 || cfg->start_time_s > 255)
    {
        GW_LOGE("can.start_time_s=%d 非法（1~255，SET 帧只有 1 字节）",
                cfg->start_time_s);
        ret = -1;
    }
    if (cfg->start_speed_rpm < 1 || cfg->start_speed_rpm > 32767)
    {
        GW_LOGE("can.start_speed_rpm=%d 非法（1~32767，SET 帧为 i16）",
                cfg->start_speed_rpm);
        ret = -1;
    }
    if (strcmp(cfg->backend_mode, "real") != 0 && strcmp(cfg->backend_mode, "sim") != 0)
    {
        GW_LOGE("backend.mode=%s 非法（只允许 real 或 sim）", cfg->backend_mode);
        ret = -1;
    }
    if (strcmp(cfg->backend_mode, "sim") == 0 && cfg->backend_sim_port <= 0)
    {
        GW_LOGE("backend.mode=sim 时 backend.sim_port 必须有效（当前 %d）",
                cfg->backend_sim_port);
        ret = -1;
    }
    if (cfg->oil_p_min >= cfg->oil_p_max ||
        cfg->inlet_p_min >= cfg->inlet_p_max ||
        cfg->outlet_p_min >= cfg->outlet_p_max)
    {
        GW_LOGE("压力变送器量程必须满足 min < max");
        ret = -1;
    }
    if (cfg->flow_min >= cfg->flow_max)
    {
        GW_LOGE("流量计量程必须满足 flow_min < flow_max（当前 %g / %g）",
                cfg->flow_min, cfg->flow_max);
        ret = -1;
    }
    if (gw_filter_mode_parse(cfg->flow_filter) < 0)
    {
        GW_LOGE("io.flow_filter=%s 非法（none/median/ema/median_ema）", cfg->flow_filter);
        ret = -1;
    }
    if (cfg->flow_filter_window != 3 && cfg->flow_filter_window != 5)
    {
        GW_LOGE("io.flow_filter_window=%d 非法（3 或 5）", cfg->flow_filter_window);
        ret = -1;
    }
    if (cfg->flow_filter_tau_ms < 0 || cfg->flow_filter_tau_ms > 60000)
    {
        GW_LOGE("io.flow_filter_tau_ms=%d 非法（0~60000）", cfg->flow_filter_tau_ms);
        ret = -1;
    }
    if (cfg->flow_zero_deadband < 0.0 ||
        cfg->flow_zero_deadband > (cfg->flow_max - cfg->flow_min))
    {
        GW_LOGE("io.flow_zero_deadband=%g 非法（0~量程跨度）", cfg->flow_zero_deadband);
        ret = -1;
    }

    /* ---- 管段 / 能力参数（终端 ControlModel 的输入） ----
     * 配了就必须能读通：静默退回理想管段会让终端的转速↔流量反算整体偏掉
     * （实测流量偏低 6%、出口压力差 3.4 kPa），比启动失败更难查。 */
    if (cfg->capabilities_file[0])
    {
        if (gw_caps_load(cfg->capabilities_file) != 0)
        {
            GW_LOGE("capabilities.capabilities_file 无效：%s", cfg->capabilities_file);
            ret = -1;
        }
        if (cfg->pipes_file[0])
        {
            GW_LOGW("同时配了 pipes_file，已被 capabilities_file 覆盖（管段取自后者）");
        }
    }
    else if (cfg->pipes_file[0] && gw_pipes_load(cfg->pipes_file) != 0)
    {
        GW_LOGE("capabilities.pipes_file 无效：%s", cfg->pipes_file);
        ret = -1;
    }

    /* ---- AIW 通道号（-1 或 0~255） ----
     * 必须放在 zb_enable 提前 return 之前，否则关掉 ZigBee 时会跳过本段校验。 */
    {
        const struct
        {
            const char *name;
            int         index;
        } aiw_points[] = {
            { "aiw_oil_pressure",        cfg->aiw_oil_pressure },
            { "aiw_inlet_pressure",      cfg->aiw_inlet_pressure },
            { "aiw_outlet_pressure",     cfg->aiw_outlet_pressure },
            { "aiw_flow_meter",          cfg->aiw_flow_meter },
            { "aiw_winding_temp",        cfg->aiw_winding_temp },
            { "aiw_tank_temp",           cfg->aiw_tank_temp },
            { "aiw_tank_outlet_temp",    cfg->aiw_tank_outlet_temp },
            { "aiw_heater_surface_temp", cfg->aiw_heater_surface_temp },
        };
        int n_aiw = (int)(sizeof(aiw_points) / sizeof(aiw_points[0]));
        for (i = 0; i < n_aiw; i++)
        {
            int index = aiw_points[i].index;
            if (index < -1 || index >= GW_CFG_MAX_AIW)
            {
                GW_LOGE("%s=AIW%d 非法（-1 或 0~%d）",
                        aiw_points[i].name, index, GW_CFG_MAX_AIW - 1);
                ret = -1;
            }
        }
        /* 同一路 AIW 被两个测点占用时，接错通道会同时污染两个工程量（v1.3）。
         * -1 表示未接线，不参与冲突判定。 */
        for (i = 0; i < n_aiw; i++)
        {
            if (aiw_points[i].index < 0)
            {
                continue;
            }
            for (k = i + 1; k < n_aiw; k++)
            {
                if (aiw_points[i].index == aiw_points[k].index)
                {
                    GW_LOGE("%s 与 %s 占用同一路 AIW%d，请改成不同通道",
                            aiw_points[i].name, aiw_points[k].name,
                            aiw_points[i].index);
                    ret = -1;
                }
            }
        }
    }

    /* ---- ZigBee 参数 ---- */
    if (!cfg->zb_enable)
    {
        GW_LOGW("四阀 ZigBee 已禁用，阀门点将不可用");
        return ret;
    }
    if (!cfg->zb_device[0])
    {
        GW_LOGE("[zigbee] serial_device 不能为空");
        ret = -1;
    }
    if (cfg->zb_baud != 9600 && cfg->zb_baud != 19200 && cfg->zb_baud != 38400 &&
        cfg->zb_baud != 57600 && cfg->zb_baud != 115200 && cfg->zb_baud != 230400)
    {
        GW_LOGE("zb_baud=%d 不支持（9600/19200/38400/57600/115200/230400）", cfg->zb_baud);
        ret = -1;
    }
    if (cfg->zb_channel < 0 || cfg->zb_channel > 0xFF)
    {
        GW_LOGE("zb_channel=0x%X 非法（0~0xFF）", cfg->zb_channel);
        ret = -1;
    }
    if (cfg->zb_local_addr <= 0 || cfg->zb_local_addr > 0xFFFF)
    {
        GW_LOGE("zb_local_addr=0x%X 非法", cfg->zb_local_addr);
        ret = -1;
    }
    if (cfg->zb_pan_id < 0 || cfg->zb_pan_id > 0xFFFF)
    {
        GW_LOGE("zb_pan_id=0x%X 非法", cfg->zb_pan_id);
        ret = -1;
    }
    if (cfg->zb_local_addr == cfg->valve_addr[0] ||
        cfg->zb_local_addr == cfg->valve_addr[1] ||
        cfg->zb_local_addr == cfg->valve_addr[2] ||
        cfg->zb_local_addr == cfg->valve_addr[3])
    {
        GW_LOGE("zb_local_addr=0x%04X 与某台阀门地址冲突", cfg->zb_local_addr);
        ret = -1;
    }
    if (cfg->zb_poll_ms < cfg->zb_slot_ms * 4)
    {
        GW_LOGW("zigbee.poll_ms=%d 小于 4×slot_ms=%d：每阀实际周期受 slot_ms 限制，"
                "如需更快刷新请同时减小 slot_ms（注意广播碰撞）",
                cfg->zb_poll_ms, cfg->zb_slot_ms * 4);
    }

    for (i = 0; i < 4; i++)
    {
        if (!cfg->valve_enable[i])
        {
            continue;
        }
        if (cfg->valve_addr[i] <= 0 || cfg->valve_addr[i] > 0xFFFF)
        {
            GW_LOGE("valve_addrs[%d]=0x%X 非法", i, cfg->valve_addr[i]);
            ret = -1;
        }
        if (cfg->valve_id[i] <= 0 || cfg->valve_id[i] > 0xFF)
        {
            GW_LOGE("valve_ids[%d]=0x%X 非法（应用层为 1 字节）", i, cfg->valve_id[i]);
            ret = -1;
        }
        for (k = i + 1; k < 4; k++)
        {
            if (!cfg->valve_enable[k])
            {
                continue;
            }
            if (cfg->valve_addr[i] == cfg->valve_addr[k])
            {
                GW_LOGE("阀门 %d 与阀门 %d 的 ZigBee 地址相同（0x%04X）",
                        i, k, cfg->valve_addr[i]);
                ret = -1;
            }
            if (cfg->valve_id[i] == cfg->valve_id[k])
            {
                GW_LOGE("阀门 %d 与阀门 %d 的应用层 ID 相同（0x%02X）",
                        i, k, cfg->valve_id[i]);
                ret = -1;
            }
        }
    }
    return ret;
}

int gw_config_resolve_backend_mode(const gw_config_t *cfg, const char *arg)
{
    if (!arg || !arg[0])
    {
        GW_LOGE("必须显式指定后端模式：--mode real|sim（或环境变量 GW_BACKEND_MODE）");
        GW_LOGE("配置文件中为 mode=%s；不指定即拒绝启动，避免把仿真/实机搞混",
                cfg->backend_mode);
        return -1;
    }
    if (strcmp(arg, "real") != 0 && strcmp(arg, "sim") != 0)
    {
        GW_LOGE("后端模式 %s 非法（只允许 real 或 sim）", arg);
        return -1;
    }
    if (strcmp(arg, cfg->backend_mode) != 0)
    {
        GW_LOGE("后端模式不一致：配置文件 mode=%s，命令行/环境变量=%s。拒绝启动。",
                cfg->backend_mode, arg);
        return -1;
    }
    return 0;
}

void gw_config_dump(const gw_config_t *cfg)
{
    int i;
    GW_LOGI("---- 配置 ----");
    GW_LOGI("HTTP        %s:%d", cfg->http_bind, cfg->http_port);
    GW_LOGI("内部总线    enable=%d ready_timeout=%ds ai_unit=%s pt100_unit=%s",
            cfg->internal_enable, cfg->ready_timeout_s,
            cfg->ai_unit_ua ? "uA" : "mA", cfg->pt100_unit_tenth ? "0.1C" : "C");
    GW_LOGI("内总心跳    enable=%d proc_timeout=%ds data_timeout=%ds daemon=%s",
            cfg->internal_liveness_enable, cfg->internal_liveness_timeout_s,
            cfg->internal_data_timeout_s,
            cfg->internal_daemon_name[0] ? cfg->internal_daemon_name : "（未配置，跳过进程检查）");
    GW_LOGI("IO          oil=AIW%d inlet=AIW%d outlet=AIW%d flow=AIW%d wind=AIW%d "
            "tank=AIW%d tank_out=AIW%d heater=AIW%d bearing=I%d",
            cfg->aiw_oil_pressure, cfg->aiw_inlet_pressure, cfg->aiw_outlet_pressure,
            cfg->aiw_flow_meter, cfg->aiw_winding_temp, cfg->aiw_tank_temp,
            cfg->aiw_tank_outlet_temp, cfg->aiw_heater_surface_temp,
            cfg->di_bearing_wear);
    GW_LOGI("IO 量程     oil=[%.3f,%.3f] inlet=[%.3f,%.3f] outlet=[%.3f,%.3f] MPa "
            "flow=[%g,%g] m3/h",
            cfg->oil_p_min, cfg->oil_p_max, cfg->inlet_p_min, cfg->inlet_p_max,
            cfg->outlet_p_min, cfg->outlet_p_max, cfg->flow_min, cfg->flow_max);
    GW_LOGI("流量滤波    mode=%s window=%d EMA_τ=%dms 零死区=%gm3/h",
            cfg->flow_filter, cfg->flow_filter_window,
            cfg->flow_filter_tau_ms, cfg->flow_zero_deadband);
    GW_LOGI("CAN(泵)     enable=%d baud=%dkbps pump=can%d",
            cfg->can_enable, cfg->baud_kbps, cfg->ch_pump);
    GW_LOGI("ZigBee      enable=%d dev=%s baud=%d chan=0x%02X PAN=0x%04X My=0x%04X "
            "send=%d poll=%dms slot=%dms",
            cfg->zb_enable, cfg->zb_device, cfg->zb_baud, cfg->zb_channel,
            cfg->zb_pan_id, cfg->zb_local_addr, cfg->zb_send_mode,
            cfg->zb_poll_ms, cfg->zb_slot_ms);
    for (i = 0; i < 4; i++)
    {
        GW_LOGI("            阀门%d addr=0x%04X id=0x%02X enable=%d",
                i, cfg->valve_addr[i], cfg->valve_id[i], cfg->valve_enable[i]);
    }
    GW_LOGI("泵控        rpm_per_hz=%d start=%drpm T_bp=%ds ramp=%dms deadband=%drpm zero_stop=%d",
            cfg->rpm_per_hz, cfg->start_speed_rpm, cfg->start_time_s,
            cfg->ramp_step_ms, cfg->speed_deadband_rpm, cfg->zero_means_stop);
    GW_LOGI("派生流量    enable=%d rated=%.0frpm/%.1fm3h/%.1fm shutoff=%.1fm（有流量计实测时以实测优先）",
            cfg->derive_flow, cfg->pump_rated_speed, cfg->pump_rated_flow,
            cfg->pump_rated_head, cfg->pump_shutoff_head);
    GW_LOGI("南向后端    mode=%s sim=%s:%d timeout=%dms",
            cfg->backend_mode, cfg->backend_sim_host, cfg->backend_sim_port,
            cfg->backend_sim_timeout_ms);
    if (cfg->capabilities_file[0])
    {
        GW_LOGI("能力参数    来自标定文件 %s（原样转发给终端）", cfg->capabilities_file);
    }
    else
    {
        GW_LOGI("能力参数    网关内置（pipes=%s）",
                cfg->pipes_file[0] ? cfg->pipes_file : "内置理想管段");
    }
}
