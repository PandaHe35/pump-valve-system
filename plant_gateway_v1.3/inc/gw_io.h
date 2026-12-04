/*************************************************************************************
 * gw_io.h —— 内部 CAN-FD 总线（BladeDaemon 共享内存）采集
 *
 * 应用不直接操作 /dev/pcie_canfd*：BladeDaemon 负责与 IO 模块的 CAN-FD 同步、
 * 心跳与数据搬运，应用只从共享内存读 aiData/diData 并写 doData/aoData。
 *************************************************************************************/
#ifndef GW_IO_H
#define GW_IO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "gw_config.h"
#include "gw_model.h"

/* 挂接共享内存（不等待模块就绪）；成功返回 0 */
int  gw_io_attach(const gw_config_t *cfg);

/* 等待 sts_blade_ready=1 并打开 TPDO；成功返回 0，超时返回 -1（网关仍可运行） */
int  gw_io_wait_ready(const gw_config_t *cfg, int timeout_s);

/* 采集一轮并写入模型；由采集线程周期调用 */
void gw_io_poll(gw_model_t *m, const gw_config_t *cfg);

/* 解除挂接 */
void gw_io_detach(void);

bool gw_io_attached(void);

#ifdef __cplusplus
}
#endif

#endif /* GW_IO_H */
