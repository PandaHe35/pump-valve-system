/*************************************************************************************
 * gw_json.c —— 极简 JSON 写入器实现（自动处理逗号与嵌套）
 *
 * 调用方不需要手工写逗号：
 *   gw_json_obj_begin(j);
 *   gw_json_kv_str(j, "a", "1");
 *   gw_json_kv_num(j, "b", 2);
 *   gw_json_arr_begin(j);  ... 元素 ...  gw_json_arr_end(j);
 *   gw_json_obj_end(j);
 *************************************************************************************/
#include "gw_json.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define JW_MAX_DEPTH 16

static bool jw_reserve(gw_json_t *j, size_t extra)
{
    if (j->oom)
    {
        return false;
    }
    size_t need = j->len + extra + 1;
    if (need <= j->cap)
    {
        return true;
    }
    size_t cap = j->cap ? j->cap : 512;
    while (cap < need)
    {
        cap *= 2;
    }
    char *p = (char *)realloc(j->buf, cap);
    if (!p)
    {
        j->oom = true;
        return false;
    }
    j->buf = p;
    j->cap = cap;
    return true;
}

static void jw_putn(gw_json_t *j, const char *s, size_t n)
{
    if (!jw_reserve(j, n))
    {
        return;
    }
    memcpy(j->buf + j->len, s, n);
    j->len += n;
    j->buf[j->len] = '\0';
}

void gw_json_init(gw_json_t *j, size_t cap)
{
    memset(j, 0, sizeof(*j));
    if (cap < 256)
    {
        cap = 256;
    }
    j->buf = (char *)malloc(cap);
    if (!j->buf)
    {
        j->oom = true;
        return;
    }
    j->buf[0] = '\0';
    j->cap = cap;
    j->depth = 0;
    j->expect_value = false;
}

void gw_json_free(gw_json_t *j)
{
    if (j->buf)
    {
        free(j->buf);
    }
    memset(j, 0, sizeof(*j));
}

const char *gw_json_str(const gw_json_t *j)
{
    return j->buf ? j->buf : "{}";
}

size_t gw_json_len(const gw_json_t *j)
{
    return j->len;
}

/* 在“当前容器”里开始一个新元素：需要时补逗号 */
static void jw_sep(gw_json_t *j)
{
    if (j->expect_value)
    {
        j->expect_value = false;    /* 这是上一对键的值，不补逗号 */
        return;
    }
    if (j->depth <= 0)
    {
        return;
    }
    if (!j->first[j->depth])
    {
        jw_putn(j, ",", 1);
    }
    j->first[j->depth] = false;
}

void gw_json_raw(gw_json_t *j, const char *s)
{
    if (s)
    {
        jw_putn(j, s, strlen(s));
    }
}

void gw_json_string(gw_json_t *j, const char *s)
{
    if (!s)
    {
        jw_sep(j);
        jw_putn(j, "\"\"", 2);
        return;
    }
    jw_sep(j);
    jw_putn(j, "\"", 1);
    for (const unsigned char *p = (const unsigned char *)s; *p; ++p)
    {
        switch (*p)
        {
        case '"':  jw_putn(j, "\\\"", 2); break;
        case '\\': jw_putn(j, "\\\\", 2); break;
        case '\n': jw_putn(j, "\\n", 2);  break;
        case '\r': jw_putn(j, "\\r", 2);  break;
        case '\t': jw_putn(j, "\\t", 2);  break;
        default:
            if (*p < 0x20)
            {
                char tmp[8];
                snprintf(tmp, sizeof(tmp), "\\u%04x", *p);
                jw_putn(j, tmp, strlen(tmp));
            }
            else
            {
                jw_putn(j, (const char *)p, 1);
            }
        }
    }
    jw_putn(j, "\"", 1);
}

void gw_json_key(gw_json_t *j, const char *k)
{
    gw_json_string(j, k);       /* 逗号由 jw_sep 统一处理 */
    jw_putn(j, ":", 1);
    j->expect_value = true;
}

void gw_json_number(gw_json_t *j, double v)
{
    if (!isfinite(v))
    {
        gw_json_null(j);
        return;
    }
    jw_sep(j);

    char tmp[48];
    double iv = floor(v);
    if (v == iv && fabs(v) < 1e15)
    {
        snprintf(tmp, sizeof(tmp), "%.0f", iv);
        jw_putn(j, tmp, strlen(tmp));
        return;
    }

    /* 小数用 %.4f 已经够（压力 1e-4 MPa、阀位 0.01%），但更小的量会被四舍五入成 0：
     * 管路粗糙度 4.5e-5、1e-6 级别的系数都会丢，导致终端拿到 0 后模型静默失真。
     * 因此 |v| < 1e-3 时改用 %g（JSON 接受 4.5e-05 这种写法）。 */
    if (fabs(v) < 1e-3)
    {
        snprintf(tmp, sizeof(tmp), "%.6g", v);
        jw_putn(j, tmp, strlen(tmp));
        return;
    }

    snprintf(tmp, sizeof(tmp), "%.4f", v);
    /* 去掉多余的尾随 0（保留至少一位小数） */
    char *dot = strchr(tmp, '.');
    if (dot)
    {
        char *end = tmp + strlen(tmp) - 1;
        while (end > dot + 1 && *end == '0')
        {
            *end-- = '\0';
        }
    }
    jw_putn(j, tmp, strlen(tmp));
}

void gw_json_int(gw_json_t *j, long long v)
{
    jw_sep(j);
    char tmp[32];
    snprintf(tmp, sizeof(tmp), "%lld", v);
    jw_putn(j, tmp, strlen(tmp));
}

void gw_json_bool(gw_json_t *j, bool v)
{
    jw_sep(j);
    jw_putn(j, v ? "true" : "false", v ? 4 : 5);
}

void gw_json_null(gw_json_t *j)
{
    jw_sep(j);
    jw_putn(j, "null", 4);
}

void gw_json_kv_str(gw_json_t *j, const char *k, const char *v)
{
    gw_json_key(j, k);
    gw_json_string(j, v);
}

void gw_json_kv_num(gw_json_t *j, const char *k, double v)
{
    gw_json_key(j, k);
    gw_json_number(j, v);
}

void gw_json_kv_int(gw_json_t *j, const char *k, long long v)
{
    gw_json_key(j, k);
    gw_json_int(j, v);
}

void gw_json_kv_bool(gw_json_t *j, const char *k, bool v)
{
    gw_json_key(j, k);
    gw_json_bool(j, v);
}

void gw_json_kv_null(gw_json_t *j, const char *k)
{
    gw_json_key(j, k);
    gw_json_null(j);
}

void gw_json_obj_begin(gw_json_t *j)
{
    jw_sep(j);
    jw_putn(j, "{", 1);
    if (j->depth < JW_MAX_DEPTH)
    {
        j->depth++;
        j->first[j->depth] = true;
    }
}

void gw_json_obj_end(gw_json_t *j)
{
    jw_putn(j, "}", 1);
    if (j->depth > 0)
    {
        j->depth--;
    }
}

void gw_json_arr_begin(gw_json_t *j)
{
    jw_sep(j);
    jw_putn(j, "[", 1);
    if (j->depth < JW_MAX_DEPTH)
    {
        j->depth++;
        j->first[j->depth] = true;
    }
}

void gw_json_arr_end(gw_json_t *j)
{
    jw_putn(j, "]", 1);
    if (j->depth > 0)
    {
        j->depth--;
    }
}
