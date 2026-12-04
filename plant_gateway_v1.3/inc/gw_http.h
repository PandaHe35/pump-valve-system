/*************************************************************************************
 * gw_http.h —— 北向 HTTP/JSON 服务（供终端 PlantClient 使用）
 *************************************************************************************/
#ifndef GW_HTTP_H
#define GW_HTTP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "gw_model.h"

/* 启动监听线程；成功返回 0 */
int  gw_http_start(gw_model_t *m, const char *bind_addr, int port);
void gw_http_stop(void);

#ifdef __cplusplus
}
#endif

#endif /* GW_HTTP_H */
