/*************************************************************************************
 * gw_config.h —— 网关配置（gateway.conf）
 *
 * 所有“现场可能不一样”的东西都必须可配：通道号、量程、速率、超时。
 * 代码里不写死任何接线假设。
 *************************************************************************************/
#ifndef GW_CONFIG_H
#define GW_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

#define GW_CFG_MAX_PAIRS 128
#define GW_CFG_STR      128
/* 与 shared_memory.h 的 MAX_AI_DATA_SIZE 保持一致，配置层不引入厂商头文件 */
#define GW_CFG_MAX_AIW  256

typedef struct
{
    char key[64];
    char val[GW_CFG_STR];
    char section[32];
} gw_cfg_pair_t;

/* 装置能力参数（/plant/capabilities）。这些是标定值，不是实测值：
 * 必须来自厂家资料或现场标定，默认值仅取自技术基线文档的示例。 */
typedef struct
{
    double   pump_resistance;       /* Pa/(m3/s)^2 */
    double   shutoff_pa;            /* 关死扬程对应的压差 */
    double   tank_resistance;
    double   valve_k_full[4];       /* IV / OV / FCV / PCV */
    char     valve_char[4][24];     /* linear / equal_percentage / quick_opening */
    double   valve_rangeability[4];
    double   valve_open_s[4];       /* 全行程时间，终端据此等待 */
    double   valve_close_s[4];
    double   density_kg_m3;
    double   accel_s, decel_s;

    /* 高效区（终端 ControlModel 的 BEP 判断） */
    double   eff_design_speed;
    double   eff_bep_flow;
    double   eff_bep_head;
    double   eff_bep_pct;
    double   eff_q_min;
    double   eff_q_max;

    /* 0 压力面语义（终端据此换算扬程与判断压力基准） */
    char     pressure_reference[32];
    char     pressure_reference_node[32];
    double   reference_pressure_pa;
} gw_caps_t;

typedef struct
{
    /* ---- [server] ---- */
    char     http_bind[32];
    int      http_port;

    /* ---- [log] ---- */
    int      log_level;         /* 0=off 1=debug 2=info 3=warn 4=error 5=fatal */
    int      log_target;        /* 1=console 2=file 3=both */
    char     log_path[GW_CFG_STR];

    /* ---- [internal] 内部 CAN-FD（BladeDaemon 共享内存） ---- */
    int      internal_enable;
    int      ready_timeout_s;   /* 等 sts_blade_ready 的超时 */
    int      internal_liveness_enable;    /* 1=检查 BladeDaemon 进程是否存活 */
    int      internal_liveness_timeout_s; /* 进程消失多久后判定内部总线失联 */
    int      internal_data_timeout_s;     /* AIW 多久没有任何变化则判数据停更 */
    char     internal_daemon_name[32];    /* 进程名；空 = 不做进程检查 */
    int      ai_unit_ua;        /* 1: AIW 单位 µA（默认）；0: mA */
    int      pt100_unit_tenth;  /* 1: AIW 单位 0.1℃（默认）；0: ℃ */

    /* ---- [io] 通道与量程 ---- */
    int      aiw_oil_pressure;      /* 电机油压 AIW 序号，-1 表示未接线 */
    int      aiw_inlet_pressure;    /* 泵进口压力 */
    int      aiw_outlet_pressure;   /* 泵出口压力 */
    int      aiw_flow_meter;        /* 流量计 4~20 mA（v1.3，AI4），-1 表示未接线 */
    int      aiw_winding_temp;      /* 绕组温度 PT100 所在 AIW 序号 */
    int      aiw_tank_temp;         /* 水罐温度，-1 表示未接线 */
    int      aiw_tank_outlet_temp;  /* 水罐出口温度 PT100，-1 表示未接线 */
    int      aiw_heater_surface_temp; /* 热源表面温度 PT100，-1 表示未接线 */
    int      di_bearing_wear;       /* 轴承磨损 DI 通道序号 */

    double   oil_p_min, oil_p_max;      /* MPa @ 4mA / 20mA */
    double   inlet_p_min, inlet_p_max;
    double   outlet_p_min, outlet_p_max;
    double   flow_min, flow_max;        /* m³/h @ 4mA / 20mA（v1.3） */

    /* ---- [io] 流量滤波（v1.3 增补，默认 中值3 + EMA 500ms + 零死区 1） ---- */
    char     flow_filter[16];           /* none | median | ema | median_ema */
    int      flow_filter_window;        /* 中值窗口：3 或 5 点 */
    int      flow_filter_tau_ms;        /* EMA 时间常数（ms），0 = 关闭 EMA */
    double   flow_zero_deadband;        /* |Q| <= 该值归零（m³/h），0 = 关闭 */

    /* ---- [can] 外部经典 CAN：v1.1 只保留泵（变频器） ---- */
    int      can_enable;
    int      baud_kbps;
    int      ch_pump;

    /* ---- [zigbee] 四阀 ZigBee 主站（190905 协议） ----
     * 网关经 RS485A（7 芯）接 ZLG ZBCOM-300IE（成品透传猫，内置 AW5161P2），
     * 占用原泵控制器的 0x2001 地址。
     * 业务帧见 gw_zigbee.c：55 AA 应用帧；AB BC CD 只是裸 ZM 模块的私有配置命令。 */
    int      zb_enable;
    char     zb_device[GW_CFG_STR];   /* /dev/ttyS3 等；按现场 RS485 tty 节点改 */
    int      zb_baud;                 /* 115200 */
    int      zb_channel;              /* 0x19 */
    int      zb_pan_id;               /* 0x1000 */
    int      zb_local_addr;           /* 0x2001，替代原泵板 */
    int      zb_dst_addr;             /* 0x2010；广播模式下仅作模块配置占位 */
    int      zb_send_mode;            /* 0=单播 1=广播（190905 用 1） */
    int      zb_dev_mode;             /* 0=终端 1=路由（190905 泵站用 0） */
    int      zb_configure_on_start;   /* 1=读到配置且不一致时自动改写并复位（仅裸 ZM5161P2-2）；
                                       * 0=只读校验、不写模块（ZBCOM-300IE 等成品透传猫必须用 0） */
    int      zb_config_timeout_ms;
    int      zb_connect_retry_ms;
    int      zb_poll_ms;              /* 每台阀的轮询周期 */
    int      zb_slot_ms;              /* 相邻两帧的最小间隔，避免广播碰撞 */
    int      zb_status_timeout_ms;

    int      valve_addr[4];     /* ZigBee 短地址 0x2010/0x2020/0x2030/0x2040 */
    int      valve_id[4];       /* 应用层设备 ID 0x10/0x20/0x30/0x40 */
    int      valve_enable[4];
    /* 最近一次给定持久化：重启后用该值“保持”，避免首次上电误关阀。
     * 置空字符串表示不持久化（则重启后必须等上位机重新下发才轮询）。 */
    char     valve_state_file[GW_CFG_STR];

    int      rpm_per_hz;        /* 额定转速 / 额定频率，默认 60 r/min per Hz */
    int      start_speed_rpm;   /* SET 帧启动转速默认值 */
    int      start_time_s;      /* SET 帧启动时间 T_bp */
    int      ramp_step_ms;      /* 升/降频节拍 */
    int      speed_deadband_rpm;
    int      zero_means_stop;   /* speed_setpoint=0 视为停机（方案 B，需安全评审） */

    /* ---- [service] 周期与超时 ---- */
    int      io_poll_ms;
    int      svc_cycle_ms;
    int      vfd_data_timeout_ms;

    /* ---- [derived] 由压力/转速反算流量（旧系统同法，标注为派生值） ---- */
    int      derive_flow;
    double   pump_rated_speed;
    double   pump_rated_flow;
    double   pump_rated_head;
    double   pump_shutoff_head;
    double   head_offset_m;
    double   water_density;
    double   speed_range_max;   /* 转速测点的 Manifest 上限（略高于额定，便于发现超速） */

    /* ---- [backend] 南向传输后端（v1.2） ----
     * real = 真实驱动（BladeDaemon 共享内存 / CANM* / RS485）
     * sim  = 虚拟总线（gw_simbus），用于“三条链路在环”验证
     * 注意：mode=sim 时三条真实驱动都不打开；切回 real 必须显式配置。 */
    char     backend_mode[16];              /* "real" / "sim" */
    char     backend_sim_host[GW_CFG_STR];  /* 仿真物理层地址（阶段2 使用） */
    int      backend_sim_port;
    int      backend_sim_timeout_ms;

    /* ---- [capabilities] ---- */
    gw_caps_t caps;

    /* ---- [pipes] 终端控制模型用的管段数据 ----
     * 留空时使用内置的 10 段理想管段（无损失、无高差），与 project 默认一致。
     * 配了 pipes_file 就在 gw_config_validate() 里真读真解析，读不通直接拒绝启动；
     * 同时配了 capabilities_file 时以它的 pipes 为准（本项只作兜底）。 */
    char     pipes_file[GW_CFG_STR];

    /* ---- [capabilities] 整份标定文件（推荐） ----
     * 指向物理层 /plant/capabilities 的导出；网关原样回给终端，不做增删。
     * 配了它，[capabilities] 段的数值与 pipes_file 都不再参与输出（只作兜底）。 */
    char     capabilities_file[GW_CFG_STR];

    /* ---- 原始键值对（便于 -d 打印与排错） ---- */
    int              pair_count;
    gw_cfg_pair_t    pairs[GW_CFG_MAX_PAIRS];
} gw_config_t;

/* 载入配置；文件不存在时使用全部默认值并返回 0 */
int  gw_config_load(gw_config_t *cfg, const char *path);
void gw_config_defaults(gw_config_t *cfg);
void gw_config_dump(const gw_config_t *cfg);

/* 校验：通道号不得重复、量程必须有 min<max 等。返回 0 正常。 */
int  gw_config_validate(const gw_config_t *cfg);

/* 南向后端双重确认：arg（命令行 --mode 或环境变量 GW_BACKEND_MODE）必须
 * 显式给出，且与 cfg->backend_mode 完全一致。返回 0 通过，-1 拒绝启动。 */
int  gw_config_resolve_backend_mode(const gw_config_t *cfg, const char *arg);

#ifdef __cplusplus
}
#endif

#endif /* GW_CONFIG_H */
