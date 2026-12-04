/*************************************************************************************
 * gw_vfd.h —— 变频器（海水泵）CAN 协议：0x1804xxxx 下发 / 0x1004xxxx 回读
 *
 * 帧表来源：《海水泵阀系统 协议帧表与点表 v1.0》02/03 页 + 旧工程 CONVT_Comm.c
 *   0x18040000 SET     启动转速 + 启动时间（握手/参数变更）
 *   0x10040000 SETREQ  变频器回显（0x55 成功 / 0xAA 失败）
 *   0x18040200 START   启动
 *   0x18040201 STOP    停机
 *   0x18040100 ADD     升频 1 Hz
 *   0x18040101 DEC     降频 1 Hz
 *   0x10040100 DATA    转速 / 相电压 / 相电流 / 功率（500 ms）
 *   0x10040500 FAULT   故障位 / IGBT 温度 / 频率 / 母线电压
 *************************************************************************************/
#ifndef GW_VFD_H
#define GW_VFD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "gw_common.h"
#include "gw_config.h"
#include "gw_model.h"
#include "ietCanLib.h"

/* 帧 ID（29 位扩展帧） */
#define GW_VFD_ID_SET     0x18040000u
#define GW_VFD_ID_SETREQ  0x10040000u
#define GW_VFD_ID_ADD     0x18040100u
#define GW_VFD_ID_DEC     0x18040101u
#define GW_VFD_ID_START   0x18040200u
#define GW_VFD_ID_STOP    0x18040201u
#define GW_VFD_ID_DATA    0x10040100u
#define GW_VFD_ID_FAULT   0x10040500u

/* 初始化并发起首次 SET 握手 */
int  gw_vfd_init(gw_model_t *m, const gw_config_t *cfg);

/* 接收线程回调 */
void gw_vfd_on_frame(int ch, const struct CanmMsg *msg, void *user);

/* 服务线程周期调用：状态机、升降温、超时判定、回写模型 */
void gw_vfd_tick(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms);

/* 主动停机（优雅退出时调用，尽力而为） */
void gw_vfd_shutdown(gw_model_t *m, const gw_config_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* GW_VFD_H */
