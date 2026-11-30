/*************************************************************************************
 * gw_json.h —— 极简 JSON 写入器
 *
 * 只负责“拼装”合法 JSON 文本：不建 DOM、不做解析。网关下行的
 * /plant/commands 请求体由 gw_api.c 用字段提取函数解析。
 *************************************************************************************/
#ifndef GW_JSON_H
#define GW_JSON_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdbool.h>

typedef struct
{
    char  *buf;
    size_t len;
    size_t cap;
    bool   oom;             /* 扩容失败后置位，输出退化为合法空对象 */
    int    depth;           /* 当前容器深度 */
    bool   first[17];       /* 每层容器是否还没有元素 */
    bool   expect_value;    /* 刚写完键，下一个值是它的值（不补逗号） */
} gw_json_t;

void        gw_json_init(gw_json_t *j, size_t cap);
void        gw_json_free(gw_json_t *j);
const char *gw_json_str(const gw_json_t *j);
size_t      gw_json_len(const gw_json_t *j);

void gw_json_raw(gw_json_t *j, const char *s);
void gw_json_key(gw_json_t *j, const char *k);      /* 写 "k": */
void gw_json_string(gw_json_t *j, const char *s);   /* 写带转义的字符串 */
void gw_json_number(gw_json_t *j, double v);
void gw_json_int(gw_json_t *j, long long v);
void gw_json_bool(gw_json_t *j, bool v);
void gw_json_null(gw_json_t *j);

/* 便捷：键值对，键自动加引号；字符串/数值/布尔/空 */
void gw_json_kv_str(gw_json_t *j, const char *k, const char *v);
void gw_json_kv_num(gw_json_t *j, const char *k, double v);
void gw_json_kv_int(gw_json_t *j, const char *k, long long v);
void gw_json_kv_bool(gw_json_t *j, const char *k, bool v);
void gw_json_kv_null(gw_json_t *j, const char *k);

void gw_json_obj_begin(gw_json_t *j);
void gw_json_obj_end(gw_json_t *j);
void gw_json_arr_begin(gw_json_t *j);
void gw_json_arr_end(gw_json_t *j);

#ifdef __cplusplus
}
#endif

#endif /* GW_JSON_H */
