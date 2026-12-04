/*************************************************************************************
 * gw_zigbee.h —— ZigBee 透传模块串口层（Linux termios）
 *
 * 硬件路径：
 *   终端 RS485A(7 芯：1=A 2=B 3=GND) ── 屏蔽双绞线 ── ZLG ZBCOM-300IE
 *   ZBCOM-300IE 是成品 RS485 透传猫（24 V 供电，内置 AW5161P2，与 190905 同源），
 *   不需要载板/转接板，也不需要再串 TTL-RS485 板。
 *   串口参数：115200 8N1，无流控（与 190905 的 uart7_init(100,115200) 一致）
 *
 * 两层协议：
 *   1) 模块配置：AB BC CD D1(读) / D6(写/复位) —— **仅适用于裸 ZM5161P2-2**；
 *      ZBCOM-300IE 会把这类命令当业务数据发出去，因此 configure_on_start 必须为 0；
 *   2) 业务数据：55 AA …（见 gw_zb_proto.h），模块负责无线透传。
 *
 * 说明：
 *   - 模块配置只在启动时做一次；读不到配置就按“已配置模块”继续，绝不盲写；
 *   - 接收线程用 poll 超时，USB 拔插后由 service 周期重连；
 *   - 发送加锁，避免阀门状态机与绑定帧交叉。
 *************************************************************************************/
#ifndef GW_ZIGBEE_H
#define GW_ZIGBEE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "gw_common.h"
#include "gw_config.h"
#include "gw_model.h"
#include "gw_zb_proto.h"

typedef void (*gw_zb_rx_cb_t)(const gw_zb_frame_t *frame, void *user);

/* 打开串口、配置模块、启动接收线程。成功返回 0。 */
int  gw_zigbee_start(gw_model_t *m, const gw_config_t *cfg);
void gw_zigbee_stop(void);

/* 注册业务帧回调（同一时刻只保留一个；阀门模块使用） */
void gw_zigbee_register(gw_zb_rx_cb_t cb, void *user);

/* 发送一条应用帧。返回 0 成功。 */
int  gw_zigbee_send(uint32_t id, uint16_t device, const uint8_t *data, uint8_t len);

/* 周期服务：USB 掉线重连、统计写回模型 */
void gw_zigbee_service(gw_model_t *m, uint64_t now_ms);

/* 虚拟总线注入：把一段字节流交给真实帧解析器（gw_zb_frame_parse）并分发
 * 到已注册回调。仅在 backend.mode=sim 时使用。返回 0 成功。 */
int  gw_zigbee_deliver(const uint8_t *bytes, size_t n);

bool gw_zigbee_serial_ok(void);     /* 串口是否已打开 */
bool gw_zigbee_link_ok(void);       /* 最近是否收到过有效帧 */

#ifdef __cplusplus
}
#endif

#endif /* GW_ZIGBEE_H */
