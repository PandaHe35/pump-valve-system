/*************************************************************************************
 * gw_can.h —— 外部经典 CAN 总线（CANM* 接口）通道管理
 *
 * 目标机的经典 CAN 是 PCIe CAN 卡：/dev/pcie_can0..7，由 libpcie_mcdev 的
 * CANMOpen/CANMInit/CANMSend/CANMReceive 访问（不是 SocketCAN，也不是 CANFD 接口）。
 * 内部 CAN-FD（IO 模块）由 BladeDaemon 经 /dev/pcie_canfd0/1 负责，与本模块无关。
 *************************************************************************************/
#ifndef GW_CAN_H
#define GW_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "gw_common.h"
#include "gw_config.h"
#include "gw_model.h"
#include "ietCanLib.h"

#define GW_CAN_CHANNELS 8

typedef void (*gw_can_cb_t)(int ch, const struct CanmMsg *msg, void *user);

/* 打开设备并初始化使用的通道；返回 0 表示至少一路可用 */
int  gw_can_open(const gw_config_t *cfg);

/* 注册某通道的收帧回调（必须在 gw_can_start 之前） */
int  gw_can_register(int ch, gw_can_cb_t cb, void *user);

/* 启动各通道接收线程 */
int  gw_can_start(gw_model_t *m, const gw_config_t *cfg);

/* 停止并回收接收线程 */
void gw_can_stop(void);

/* 发送一帧扩展数据帧；返回 0 成功 */
int  gw_can_send(int ch, uint32_t id, const uint8_t *data, int len);

/* 服务线程每秒调用：刷新总线状态并在 bus-off 后尝试恢复 */
void gw_can_service(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms);

/* 虚拟总线注入：把一帧交给该通道已注册的接收回调（与 rx_thread 同路径）。
 * 仅在 backend.mode=sim 时使用。返回 0 成功，-1 参数错，-2 无回调。 */
int  gw_can_deliver(int ch, const struct CanmMsg *msg);

bool gw_can_channel_is_open(int ch);

#ifdef __cplusplus
}
#endif

#endif /* GW_CAN_H */
