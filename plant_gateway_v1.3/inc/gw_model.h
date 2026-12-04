/*************************************************************************************
 * gw_model.h —— 点表模型：测量点、指令点、质量码、快照与 JSON 视图
 *
 * 这一层是终端与现场之间的“唯一事实来源”：
 *   - 采集/协议模块只调用 gw_model_mark*() 写入读数；
 *   - HTTP 层只调用 gw_model_*_json() 读取快照；
 *   - 指令只经 gw_model_command() 校验后落到 sp[]。
 *************************************************************************************/
#ifndef GW_MODEL_H
#define GW_MODEL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <pthread.h>

#include "gw_common.h"
#include "gw_config.h"
#include "gw_json.h"

#define GW_CMD_CACHE_SIZE 128
#define GW_CMD_ID_MAX     64
#define GW_PT_ID_MAX      64
/* /plant/state 的 history 环：0.5 s 一条，1800 条约 15 分钟 */
#define GW_HIST_MAX       1800

/* ------------------------------------------------------------ 测量点 */
typedef enum
{
    GW_PT_SPEED = 0,    /* 泵实际转速            r/min */
    GW_PT_FREQ,         /* 变频器输出频率        Hz    */
    GW_PT_VOLT,         /* 电机相电压            V     */
    GW_PT_CURR,         /* 电机相电流            A     */
    GW_PT_POWER,        /* 泵组输入功率          kW    */
    GW_PT_OIL_P,        /* 电机油压              MPa   */
    GW_PT_WIND_T,       /* 电机绕组温度          ℃     */
    GW_PT_IN_P,         /* 泵进口压力            MPa   */
    GW_PT_OUT_P,        /* 泵出口压力            MPa   */
    GW_PT_FLOW,         /* 泵总流量（派生或实测）m³/h  */
    GW_PT_FLOW_METER,   /* 流量计实测流量（v1.3）m³/h  */
    GW_PT_TANK_T,       /* 水罐温度              ℃     */
    GW_PT_TANK_OUT_T,   /* 水罐出口温度          ℃     */
    GW_PT_HEATER_SURF_T,/* 热源表面温度          ℃     */
    GW_PT_VIN,          /* 进口阀开度            %     */
    GW_PT_VOUT,         /* 出口阀开度            %     */
    GW_PT_VQ,           /* 流量调节阀开度        %     */
    GW_PT_VP,           /* 压力调节阀开度        %     */
    GW_PT_DPQ,          /* 流量阀压差            kPa   */
    GW_PT_DPP,          /* 压力阀压差            kPa   */
    GW_PT_BEARING,      /* 轴承磨损 DI           —     */
    GW_PT_VFD_FAULT,    /* 变频器故障汇总        —     */
    GW_PT_RUN_FB,       /* 泵运行反馈            —     */
    GW_PT_COUNT
} gw_pt_t;

typedef struct
{
    const char *id;
    const char *label;
    const char *unit;
    double      minimum;
    double      maximum;
    double      sample_period_s;
    double      stale_after_s;
    bool        digital;
    const char *provenance;
} gw_pt_desc_t;

extern const gw_pt_desc_t gw_pts[GW_PT_COUNT];

/* ------------------------------------------------------------ 指令点 */
typedef enum
{
    GW_CMD_SPEED = 0,   /* 转速给定   r/min */
    GW_CMD_VIN,         /* 进口阀开度 %     */
    GW_CMD_VOUT,        /* 出口阀开度 %     */
    GW_CMD_VQ,          /* 流量阀开度 %     */
    GW_CMD_VP,          /* 压力阀开度 %     */
    GW_CMD_COUNT
} gw_cmd_t;

typedef struct
{
    const char *id;
    const char *label;
    const char *unit;
    double      minimum;
    double      maximum;
} gw_cmd_desc_t;

extern const gw_cmd_desc_t gw_cmds[GW_CMD_COUNT];

/* ------------------------------------------------------------ 运行时 */
typedef struct
{
    double         value;
    bool           bval;
    bool           is_bool;
    gw_quality_t   q;
    uint64_t       t_ms;        /* 最近一次真实采集时刻 */
    char           reason[48];
    bool           present;     /* 是否出现在 manifest / frame 中 */
} gw_reading_t;

typedef struct
{
    char   command_id[GW_CMD_ID_MAX];
    char   point_id[GW_PT_ID_MAX];
    double value;
    double accepted_at_s;
    bool   used;
} gw_cmd_cache_t;

/* 总线与设备的运行状态（受 model 锁保护），供 /plant/health、/plant/state 使用 */
typedef struct
{
    bool     shm_ok;
    bool     blade_ready;
    int      blades_online;
    int      blades_expected;
    int      canfd_online[2];
    /* 内部总线实时性（v1.3 修正 A1）：daemon 进程存活状态与最后可见时刻 */
    bool     internal_live;
    bool     daemon_alive;
    uint64_t daemon_seen_ms;

    struct
    {
        bool     online;
        uint32_t rx;
        uint32_t tx;
        uint32_t err;
    } bus[8];

    int      vfd_state;         /* gw_vfd_state_t */
    double   vfd_target_rpm;
    uint32_t vfd_fault_bits;    /* 0x10040500 FAULT b0 */
    int      vfd_igbt_c;        /* 0x10040500 FAULT b1-50 */
    int      vfd_bus_v;         /* 0x10040500 FAULT b4~b5 */

    /* ZigBee 主站链路（v1.1 新增；v1.0 的四阀是 CAN，没有这组字段） */
    bool     zb_serial_ok;
    bool     zb_link_ok;
    uint32_t zb_rx;
    uint32_t zb_tx;
    uint32_t zb_crc_err;
    uint32_t zb_parse_err;
    uint32_t zb_io_err;

    struct
    {
        int      state;
        int      addr;          /* ZigBee 短地址 */
        bool     bound;         /* 已收到连接应答 */
        double   sp_pct;
        double   fb_pct;
        uint32_t rx;
        uint32_t tx;
        uint16_t status_bits;
    } valve[4];
} gw_sys_t;

typedef struct
{
    pthread_mutex_t   lock;
    const gw_config_t *cfg;

    gw_reading_t      rd[GW_PT_COUNT];
    double            sp[GW_CMD_COUNT];
    uint64_t          sp_ms[GW_CMD_COUNT];
    bool              sp_valid[GW_CMD_COUNT];

    uint32_t          seq;
    double            t0_s;
    uint64_t          t0_ms;

    gw_cmd_cache_t    cache[GW_CMD_CACHE_SIZE];
    int               cache_next;
    uint64_t          cmd_total;
    uint64_t          cmd_rejected;
    uint64_t          cmd_dup;

    uint64_t          frame_total;
    uint64_t          last_heartbeat_ms;

    /* 上位机趋势用的采样环（v1.2）。字段名与终端 HMI_HISTORY_FIELDS 对齐。 */
    struct
    {
        double time;
        double flow_m3h;
        double head_m;
        double pump_inlet_mpa;
        double pump_outlet_mpa;
        double pump_speed_rpm;
        double surface_c;
        double pump_efficiency_pct;
        double power_kw;
    } hist[GW_HIST_MAX];
    int               hist_head;      /* 下一条写入位置 */
    int               hist_count;     /* 已有条数 */
    uint64_t          hist_last_ms;   /* 上次采样时刻 */

    gw_sys_t          sys;
} gw_model_t;

typedef struct
{
    char command_id[GW_CMD_ID_MAX];
    char point_id[GW_PT_ID_MAX];
    bool accepted;
    bool duplicate;
    double accepted_at_s;
    char status[32];
} gw_receipt_t;

/* 生命周期 */
void gw_model_init(gw_model_t *m, const gw_config_t *cfg);
void gw_model_lock(gw_model_t *m);
void gw_model_unlock(gw_model_t *m);
double gw_model_now_s(const gw_model_t *m);

/* 写入读数（调用方需保证 model 锁已持有，或在采集线程内单点调用） */
void gw_model_mark(gw_model_t *m, gw_pt_t pt, double value, gw_quality_t q, const char *reason);
void gw_model_mark_bool(gw_model_t *m, gw_pt_t pt, bool value, gw_quality_t q, const char *reason);
void gw_model_mark_quality(gw_model_t *m, gw_pt_t pt, gw_quality_t q, const char *reason);
void gw_model_set_present(gw_model_t *m, gw_pt_t pt, bool present);
/* 超过 stale_after 的 good 读数降级为 stale */
void gw_model_apply_staleness(gw_model_t *m);

/* 周期派生量：泵曲线反算总流量 + 趋势采样（由 svc_thread 调用，自带加锁） */
void gw_model_tick_derived(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms);

/* JSON 视图 */
void gw_model_manifest(const gw_model_t *m, gw_json_t *j);
void gw_model_capabilities(const gw_model_t *m, gw_json_t *j);
void gw_model_frame(gw_model_t *m, gw_json_t *j);
void gw_model_health(const gw_model_t *m, gw_json_t *j);
void gw_model_state(const gw_model_t *m, gw_json_t *j);
void gw_model_topology(const gw_model_t *m, gw_json_t *j);

/* 指令：返回 HTTP 语义状态码（200/400/404/409/422） */
int gw_model_command(gw_model_t *m, const char *point_id, double value,
                     const char *unit, const char *command_id, gw_receipt_t *out);

#ifdef __cplusplus
}
#endif

#endif /* GW_MODEL_H */
