/*************************************************************************************
 * gw_caps.c —— capabilities 标定文件的读取与校验
 *
 * 只做三件事：
 *   1) 把文件读进内存（原样保留，供 /plant/capabilities 直接返回）；
 *   2) 做最低限度的结构校验：必须是 JSON 对象、必须含终端 ControlModel 需要的
 *      顶层键、pipes 必须能被 gw_pipes 结构化解析（这一项是真解析，不是找字符串）；
 *   3) 用同一份文件喂 gw_pipes。
 *
 * 不在这里做完整的 JSON DOM——网关不需要理解全部字段，只需保证“原样转发 + 必需项在”。
 *************************************************************************************/
#include "gw_caps.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gw_common.h"
#include "gw_pipes.h"

#define CAPS_FILE_MAX (512 * 1024)

static char  *s_raw = NULL;
static size_t s_len = 0;

void gw_caps_reset(void)
{
    free(s_raw);
    s_raw = NULL;
    s_len = 0;
}

const char *gw_caps_raw(size_t *len)
{
    if (len)
    {
        *len = s_len;
    }
    return s_raw;
}

bool gw_caps_loaded(void)
{
    return s_raw != NULL && s_len > 0;
}

static const char *skip_ws(const char *p, const char *end)
{
    while (p < end && isspace((unsigned char)*p))
    {
        p++;
    }
    return p;
}

/* 顶层键存在性检查。不解析嵌套，只确认 "<key>" 后跟冒号——
 * 对“这份文件是我们自己从物理层导出”的场景足够；真正的结构校验交给 pipes 解析。 */
static bool has_key(const char *raw, size_t len, const char *key)
{
    char pat[64];
    size_t klen = strlen(key);
    size_t plen;
    const char *p;

    if (klen + 3 > sizeof(pat))
    {
        return false;
    }
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    plen = strlen(pat);

    p = raw;
    while ((p = strstr(p, pat)) != NULL && (size_t)(p - raw) < len)
    {
        const char *q = skip_ws(p + plen, raw + len);
        if (q < raw + len && *q == ':')
        {
            return true;
        }
        p += plen;
    }
    return false;
}

int gw_caps_load(const char *path)
{
    FILE *f;
    long size;
    char *buf;
    size_t got;
    const char *begin;
    const char *end;
    static const char *k_required[] = {
        "pump", "tank", "valves", "pipes", "efficiency", "density_kg_m3",
    };
    size_t i;

    gw_caps_reset();

    if (!path || !path[0])
    {
        return 0;
    }

    f = fopen(path, "rb");
    if (!f)
    {
        GW_LOGE("capabilities_file 打不开：%s（%s）", path, strerror(errno));
        return -1;
    }
    if (fseek(f, 0, SEEK_END) != 0 || (size = ftell(f)) < 0 || fseek(f, 0, SEEK_SET) != 0)
    {
        GW_LOGE("capabilities_file 读取失败：%s", path);
        fclose(f);
        return -1;
    }
    if (size <= 0 || size > CAPS_FILE_MAX)
    {
        GW_LOGE("capabilities_file 大小异常（%ld 字节，上限 %d）：%s",
                size, CAPS_FILE_MAX, path);
        fclose(f);
        return -1;
    }

    buf = (char *)malloc((size_t)size + 1);
    if (!buf)
    {
        GW_LOGE("capabilities_file 内存不足：%s", path);
        fclose(f);
        return -1;
    }
    got = fread(buf, 1, (size_t)size, f);
    fclose(f);
    if (got != (size_t)size)
    {
        GW_LOGE("capabilities_file 未读完：%s", path);
        free(buf);
        return -1;
    }
    buf[got] = '\0';

    begin = skip_ws(buf, buf + got);
    end = buf + got;
    while (end > begin && isspace((unsigned char)end[-1]))
    {
        end--;
    }
    if (begin >= end || *begin != '{' || end[-1] != '}')
    {
        GW_LOGE("capabilities_file 不是 JSON 对象：%s", path);
        free(buf);
        return -1;
    }

    for (i = 0; i < sizeof(k_required) / sizeof(k_required[0]); i++)
    {
        if (!has_key(buf, got, k_required[i]))
        {
            GW_LOGE("capabilities_file 缺少必需字段 \"%s\"：%s", k_required[i], path);
            free(buf);
            return -1;
        }
    }

    /* pipes 必须能结构化解析：既校验了 JSON，也给 /plant/state 的管段视图用 */
    if (gw_pipes_load(path) != 0)
    {
        GW_LOGE("capabilities_file 里的 pipes 无法解析：%s", path);
        free(buf);
        return -1;
    }

    s_raw = buf;
    s_len = got;
    GW_LOGI("capabilities 来自标定文件（原样转发）：%s（%lu 字节，管段 %d 段）",
            path, (unsigned long)s_len, gw_pipes_count());
    return 0;
}
