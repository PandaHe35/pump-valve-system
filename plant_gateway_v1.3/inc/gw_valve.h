/*************************************************************************************
 * gw_valve.h —— 四阀 ZigBee 协议（190905 版）
 *
 * v1.1 起四阀不再走 CAN，控制/状态全部经 ZigBee 透传：
 *   连接  0x08010FFF  Device=1(主站)   Data = 阀门ID(1B)
 *   控制  0x08010100  Device=阀门ID    Data[6] = {0,0, 开度x10(i16), 阀门ID(i16)}
 *   状态  0x00010100  Device=阀门ID    Data[8] = {状态(u16), 开度x10(i16), AI1(i16), AI2(i16)}
 *
 * 地址映射（190905 readme）：
 *   进口阀 0x2010 / ID 0x10，出口阀 0x2020 / 0x20，
 *   流量阀 0x2030 / 0x30，压力阀 0x2040 / 0x40。
 *
 * 注意：
 *   1) 阀门只在下发控制帧后才回状态帧，因此必须周期轮询；
 *   2) 首次上电若没有任何给定，绝不能用 0% 去“读状态”（会关阀）。
 *      本模块把最近一次成功给定持久化到 valve_state_file，重启后用该值保持；
 *      从未给定过的阀保持静止且状态报 disconnected，等待上位机下发。
 *   3) 广播信道上四阀共用一条链路，轮询按 slot_ms 错开发送，避免碰撞。
 *************************************************************************************/
#ifndef GW_VALVE_H
#define GW_VALVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "gw_common.h"
#include "gw_config.h"
#include "gw_model.h"
#include "gw_zb_proto.h"

int  gw_valve_init(gw_model_t *m, const gw_config_t *cfg);
void gw_valve_tick(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms);
void gw_valve_shutdown(void);   /* 退出前落盘最近给定 */

#ifdef __cplusplus
}
#endif

#endif /* GW_VALVE_H */
