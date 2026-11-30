/*************************************************************************************
 * gw_api.h —— 路由与请求/响应结构
 *************************************************************************************/
#ifndef GW_API_H
#define GW_API_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>

#include "gw_model.h"

typedef struct
{
    char        method[8];
    char        path[128];
    const char *body;
    size_t      body_len;
} gw_req_t;

typedef struct
{
    int    status;
    char  *body;        /* malloc 出来的 JSON 文本 */
    size_t len;
} gw_resp_t;

void gw_api_handle(gw_model_t *m, const gw_req_t *req, gw_resp_t *resp);
void gw_api_free(gw_resp_t *resp);

/* 极简 JSON 取值（请求体是扁平对象） */
int  gw_json_pick_string(const char *body, const char *key, char *out, size_t cap);
int  gw_json_pick_number(const char *body, const char *key, double *out);

#ifdef __cplusplus
}
#endif

#endif /* GW_API_H */
