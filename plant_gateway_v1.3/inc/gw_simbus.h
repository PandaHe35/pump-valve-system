/*************************************************************************************
 * gw_simbus.h —— 虚拟总线（阶段2：接管三条链路）
 *
 * 目的：把“三条链路”搬到终端与物理模型之间做在环验证。
 *   backend.mode = real → 共享内存 / CANM* / RS485（真实驱动，本模块完全不介入）
 *   backend.mode = sim  → 本模块提供 AIW/DI 原始量、CAN 帧、ZigBee 字节流
 *
 * 三条链路的接管方式（全部在“字节层”，不动状态机）：
 *   内部 IO  → gw_io.read_raw() 从 simbus 的 AIW/DI 镜像读（而非共享内存）
 *   泵 CAN   → gw_can_send() 在 sim 模式转给 simbus；收帧经 gw_can_deliver()
 *              走 gw_vfd 原有的回调，DATA/FAULT 解析逻辑不变
 *   四阀     → gw_zigbee_send() 在 sim 模式用真实 gw_zb_frame_build() 组帧后
 *              交给 simbus；收帧经 gw_zigbee_deliver() 用真实 gw_zb_frame_parse()
 *
 * 线路协议（一侧网关、一侧仿真桥，行分隔 ASCII）：
 *   网关 → 桥：  CAN_TX <id_hex> <data_hex>     变频器给定等
 *                ZB_TX <frame_hex>             完整 55 AA 帧（含 CRC）
 *   桥 → 网关：  CAN_RX <id_hex> <data_hex>     变频器 DATA/FAULT
 *                ZB_RX <frame_hex>             阀门状态帧
 *                AIW <idx> <raw>               原始模拟量（4~20 mA / PT100 计数）
 *                DI <idx> <raw>                数字量
 *                PING                          心跳
 *
 * 为什么不用“工程值”而用字节：这样 CRC-16/MODBUS、帧重同步、量程判据、
 * 质量码、指令幂等、阀门轮询状态机全部被真实执行，验证才有意义。
 *************************************************************************************/
#ifndef GW_SIMBUS_H
#define GW_SIMBUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gw_config.h"
#include "shared_memory.h"

/* ------------------------------------------------------------ 生命周期 */

/* 启动虚拟总线。mode != sim 时返回 0 且 active=false。 */
int  gw_simbus_init(const gw_config_t *cfg);
void gw_simbus_stop(void);
bool gw_simbus_active(void);

/* 是否有“虚拟接收方”（仿真桥 + 物理层）。real 模式恒为 false：
 * 真实设备没有仿真时钟，暂停/倍率/复位对它无意义。 */
bool gw_simbus_virtual_sink(void);

/* 把物理层时钟命令（play/pause/step/speed/reset）经仿真桥转给物理层，
 * 并等待回执。只有 sim 模式且桥连通时可用。
 * 返回：0 有回执（applied/running 有效）；-1 不支持或桥无响应。 */
int  gw_simbus_plant_control(const char *action, double value, bool *applied,
                             bool *running);

/* 最近一次从仿真物理层获知的时钟状态。返回 0 表示已知（*running 有效），
 * -1 表示还没有收到过回执（此时调用方应退回自己的判断）。 */
int  gw_simbus_plant_clock(bool *running);
void gw_simbus_set_plant_clock(bool running);

/* 连接仿真桥（sim 模式下由 main 调用）；失败不阻塞网关启动，会在
 * service 周期内重连。 */
int  gw_simbus_connect(void);
void gw_simbus_service(void);

/* ------------------------------------------------------- 仿真 → 网关 */

/* 处理一行线路协议。返回 0 表示已处理，-1 表示未知/非法行。
 * 纯函数式入口，便于主机侧单测（不依赖 socket）。 */
int gw_simbus_feed_line(const char *line);

/* 直接写 AIW/DI 原始计数（桥不可达时的本地调试入口） */
void gw_simbus_set_aiw(int index, uint16_t raw);
void gw_simbus_set_di(int index, uint8_t raw);

/* 供 gw_io.c 在 sim 模式下替代共享内存读取 */
int gw_simbus_get_aiw(int index, uint16_t *out);

/* 最近一次收到 AIW 距今的毫秒数；从未收到返回 (uint64_t)-1。
 * 用于 sim 模式下判断内部总线是否已断流（否则冻结值会被当成 good）。 */
uint64_t gw_simbus_aiw_age_ms(void);
int gw_simbus_get_di(int index, uint8_t *out);

/* ------------------------------------------------------- 网关 → 仿真 */

/* gw_can_send() 在 sim 模式下的落点：组 CAN_TX 行 */
int gw_simbus_emit_can(uint32_t id, const uint8_t *data, int len);

/* gw_zigbee_send() 在 sim 模式下的落点：把已组好的 55 AA 帧（含 CRC）
 * 直接发 ZB_TX 行。返回 0 成功。 */
int gw_simbus_emit_zb_frame(const uint8_t *frame, int n);

/* ------------------------------------------------------------ 统计 */

typedef struct
{
    uint64_t rx_lines;
    uint64_t tx_lines;
    uint64_t bad_lines;
    uint64_t can_rx;
    uint64_t can_tx;
    uint64_t zb_rx;
    uint64_t zb_tx;
    uint64_t aiw_rx;
    uint64_t reconnect;
    uint64_t plant_ctl_rx;      /* 桥回执的物理层时钟命令数 */
    bool     connected;
    double   last_rx_age_s;     /* 最近一次收到数据的年龄；-1 表示从未收到 */
} gw_simbus_stats_t;

void gw_simbus_stats(gw_simbus_stats_t *out);

/* ------------------------------------------------------- 工程量换算 */

/* 压力：MPa → 4~20 mA 原始计数（unit_ua=1 时按 µA，4000~20000） */
uint16_t gw_simbus_raw_from_mpa(double mpa, double p_min, double p_max, int unit_ua);
/* 温度：℃ → PT100 原始计数（unit_tenth=1 时 ×10） */
uint16_t gw_simbus_raw_from_temp(double celsius, int unit_tenth);

#ifdef __cplusplus
}
#endif

#endif /* GW_SIMBUS_H */
