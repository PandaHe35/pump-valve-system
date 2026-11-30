/*************************************************************************************
 * gw_pipes.c —— [capabilities] pipes_file 的读取与解析
 *
 * 刻意写成“够用就好”的 JSON 子集解析器：只认对象/数组/字符串/数字/字面量，
 * 不建 DOM、不追求通用性，避免为了一份管段文件引入第三方库。
 *
 * 文件上限 256 KB；管段最多 GW_PIPES_MAX 段、每段最多 GW_PIPE_COMPS_MAX 个元件，
 * 超出部分会被跳过而不是报错（防止现场多写几段就起不来）。
 *************************************************************************************/
#include "gw_pipes.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gw_common.h"

#define PIPE_FILE_MAX (256 * 1024)

static gw_pipe_t s_pipes[GW_PIPES_MAX];
static int       s_count = 0;
static bool      s_loaded = false;

typedef struct
{
    const char *p;
    const char *end;
} jcur_t;

/* ---------------------------------------------------------------- 基础词法 */

static void j_ws(jcur_t *c)
{
    while (c->p < c->end)
    {
        char ch = *c->p;
        if (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r')
        {
            c->p++;
        }
        else
        {
            break;
        }
    }
}

static int j_expect(jcur_t *c, char ch)
{
    j_ws(c);
    if (c->p >= c->end || *c->p != ch)
    {
        return -1;
    }
    c->p++;
    return 0;
}

static size_t j_utf8(unsigned cp, char *out, size_t cap, size_t used)
{
    unsigned char buf[4];
    size_t n = 0;
    size_t i;

    if (cp < 0x80)
    {
        buf[n++] = (unsigned char)cp;
    }
    else if (cp < 0x800)
    {
        buf[n++] = (unsigned char)(0xC0 | (cp >> 6));
        buf[n++] = (unsigned char)(0x80 | (cp & 0x3F));
    }
    else
    {
        buf[n++] = (unsigned char)(0xE0 | (cp >> 12));
        buf[n++] = (unsigned char)(0x80 | ((cp >> 6) & 0x3F));
        buf[n++] = (unsigned char)(0x80 | (cp & 0x3F));
    }
    for (i = 0; i < n; i++)
    {
        if (used + 1 < cap)
        {
            out[used++] = (char)buf[i];
        }
    }
    return used;
}

/* 解析带引号的字符串；out 可为 NULL（只跳过）。 */
static int j_string(jcur_t *c, char *out, size_t cap)
{
    size_t n = 0;

    j_ws(c);
    if (c->p >= c->end || *c->p != '"')
    {
        return -1;
    }
    c->p++;

    while (c->p < c->end)
    {
        unsigned char ch = (unsigned char)*c->p++;

        if (ch == '"')
        {
            if (out && cap)
            {
                out[n < cap ? n : cap - 1] = '\0';
            }
            return 0;
        }
        if (ch == '\\')
        {
            unsigned char esc;
            if (c->p >= c->end)
            {
                return -1;
            }
            esc = (unsigned char)*c->p++;
            switch (esc)
            {
            case '"':  ch = '"';  break;
            case '\\': ch = '\\'; break;
            case '/':  ch = '/';  break;
            case 'b':  ch = '\b'; break;
            case 'f':  ch = '\f'; break;
            case 'n':  ch = '\n'; break;
            case 'r':  ch = '\r'; break;
            case 't':  ch = '\t'; break;
            case 'u':
            {
                unsigned cp = 0;
                int k;
                for (k = 0; k < 4; k++)
                {
                    char h;
                    if (c->p >= c->end)
                    {
                        return -1;
                    }
                    h = *c->p++;
                    cp <<= 4;
                    if (h >= '0' && h <= '9')      { cp |= (unsigned)(h - '0'); }
                    else if (h >= 'a' && h <= 'f') { cp |= (unsigned)(h - 'a' + 10); }
                    else if (h >= 'A' && h <= 'F') { cp |= (unsigned)(h - 'A' + 10); }
                    else { return -1; }
                }
                if (out)
                {
                    n = j_utf8(cp, out, cap, n);
                }
                continue;
            }
            default:
                return -1;
            }
        }
        if (out && n + 1 < cap)
        {
            out[n++] = (char)ch;
        }
    }
    return -1;
}

static int j_number(jcur_t *c, double *out)
{
    char *endp = NULL;
    double v;

    j_ws(c);
    if (c->p >= c->end)
    {
        return -1;
    }
    errno = 0;
    v = strtod(c->p, &endp);
    if (endp == c->p || endp > c->end)
    {
        return -1;
    }
    c->p = endp;
    if (out)
    {
        *out = v;
    }
    return 0;
}

static int j_skip(jcur_t *c);

static int j_obj_start(jcur_t *c)
{
    return j_expect(c, '{');
}

static int j_arr_start(jcur_t *c)
{
    return j_expect(c, '[');
}

/* 返回 1=还有元素，0=容器结束，-1=语法错 */
static int j_obj_next(jcur_t *c)
{
    j_ws(c);
    if (c->p >= c->end)
    {
        return -1;
    }
    if (*c->p == '}')
    {
        c->p++;
        return 0;
    }
    if (*c->p == ',')
    {
        c->p++;
        j_ws(c);
        if (c->p >= c->end)
        {
            return -1;
        }
        if (*c->p == '}')
        {
            c->p++;
            return 0;
        }
    }
    return 1;
}

static int j_arr_next(jcur_t *c)
{
    j_ws(c);
    if (c->p >= c->end)
    {
        return -1;
    }
    if (*c->p == ']')
    {
        c->p++;
        return 0;
    }
    if (*c->p == ',')
    {
        c->p++;
        j_ws(c);
        if (c->p >= c->end)
        {
            return -1;
        }
        if (*c->p == ']')
        {
            c->p++;
            return 0;
        }
    }
    return 1;
}

static int j_skip(jcur_t *c)
{
    int r;

    j_ws(c);
    if (c->p >= c->end)
    {
        return -1;
    }

    if (*c->p == '"')
    {
        return j_string(c, NULL, 0);
    }
    if (*c->p == '{')
    {
        if (j_obj_start(c))
        {
            return -1;
        }
        while ((r = j_obj_next(c)) == 1)
        {
            if (j_string(c, NULL, 0) || j_expect(c, ':') || j_skip(c))
            {
                return -1;
            }
        }
        return r < 0 ? -1 : 0;
    }
    if (*c->p == '[')
    {
        if (j_arr_start(c))
        {
            return -1;
        }
        while ((r = j_arr_next(c)) == 1)
        {
            if (j_skip(c))
            {
                return -1;
            }
        }
        return r < 0 ? -1 : 0;
    }
    if (*c->p == '-' || isdigit((unsigned char)*c->p))
    {
        return j_number(c, NULL);
    }
    if (c->end - c->p >= 4 && strncmp(c->p, "true", 4) == 0)
    {
        c->p += 4;
        return 0;
    }
    if (c->end - c->p >= 5 && strncmp(c->p, "false", 5) == 0)
    {
        c->p += 5;
        return 0;
    }
    if (c->end - c->p >= 4 && strncmp(c->p, "null", 4) == 0)
    {
        c->p += 4;
        return 0;
    }
    return -1;
}

/* ------------------------------------------------------------ 业务结构解析 */

static int parse_comp(jcur_t *c, gw_pipe_comp_t *comp)
{
    int r;

    memset(comp, 0, sizeof(*comp));
    comp->kind = GW_PIPE_COMP_PIPE;      /* 缺省按直管 */

    if (j_obj_start(c))
    {
        return -1;
    }
    while ((r = j_obj_next(c)) == 1)
    {
        char key[32];

        if (j_string(c, key, sizeof(key)) || j_expect(c, ':'))
        {
            return -1;
        }
        if (strcmp(key, "type") == 0)
        {
            char type[24];
            if (j_string(c, type, sizeof(type)))
            {
                return -1;
            }
            comp->kind = (strcmp(type, "elbow") == 0)
                             ? GW_PIPE_COMP_ELBOW : GW_PIPE_COMP_PIPE;
        }
        else if (strcmp(key, "length_m") == 0)
        {
            if (j_number(c, &comp->length_m)) { return -1; }
        }
        else if (strcmp(key, "diameter_m") == 0)
        {
            if (j_number(c, &comp->diameter_m)) { return -1; }
        }
        else if (strcmp(key, "roughness_m") == 0)
        {
            if (j_number(c, &comp->roughness_m)) { return -1; }
        }
        else if (strcmp(key, "height_m") == 0)
        {
            if (j_number(c, &comp->height_m)) { return -1; }
        }
        else if (strcmp(key, "count") == 0)
        {
            double v = 1.0;
            if (j_number(c, &v)) { return -1; }
            comp->count = (int)v;
        }
        else if (strcmp(key, "k") == 0)
        {
            if (j_number(c, &comp->k)) { return -1; }
        }
        else if (j_skip(c))
        {
            return -1;
        }
    }
    return r < 0 ? -1 : 0;
}

static int parse_components(jcur_t *c, gw_pipe_t *pipe)
{
    int r;

    if (j_arr_start(c))
    {
        return -1;
    }
    while ((r = j_arr_next(c)) == 1)
    {
        if (pipe->ncomp < GW_PIPE_COMPS_MAX)
        {
            if (parse_comp(c, &pipe->comp[pipe->ncomp]))
            {
                return -1;
            }
            pipe->ncomp++;
        }
        else if (j_skip(c))
        {
            return -1;
        }
    }
    return r < 0 ? -1 : 0;
}

static int parse_pipe(jcur_t *c, gw_pipe_t *pipe)
{
    int r;

    memset(pipe, 0, sizeof(*pipe));

    if (j_obj_start(c))
    {
        return -1;
    }
    while ((r = j_obj_next(c)) == 1)
    {
        char key[32];

        if (j_string(c, key, sizeof(key)) || j_expect(c, ':'))
        {
            return -1;
        }
        if (strcmp(key, "id") == 0)
        {
            if (j_string(c, pipe->id, sizeof(pipe->id))) { return -1; }
        }
        else if (strcmp(key, "label") == 0)
        {
            if (j_string(c, pipe->label, sizeof(pipe->label))) { return -1; }
        }
        else if (strcmp(key, "from_node") == 0)
        {
            if (j_string(c, pipe->from, sizeof(pipe->from))) { return -1; }
        }
        else if (strcmp(key, "to_node") == 0)
        {
            if (j_string(c, pipe->to, sizeof(pipe->to))) { return -1; }
        }
        else if (strcmp(key, "height_m") == 0)
        {
            if (j_number(c, &pipe->height_m)) { return -1; }
        }
        else if (strcmp(key, "components") == 0)
        {
            if (parse_components(c, pipe)) { return -1; }
        }
        else if (j_skip(c))
        {
            return -1;
        }
    }
    if (r < 0)
    {
        return -1;
    }
    return pipe->id[0] ? 0 : -1;
}

/* ------------------------------------------------------------------ 对外 */

void gw_pipes_reset(void)
{
    memset(s_pipes, 0, sizeof(s_pipes));
    s_count = 0;
    s_loaded = false;
}

int gw_pipes_load(const char *path)
{
    FILE *f;
    long size;
    char *buf;
    size_t got;
    jcur_t c;
    int r;
    int count = 0;
    bool found = false;

    gw_pipes_reset();

    if (!path || !path[0])
    {
        return 0;
    }

    f = fopen(path, "rb");
    if (!f)
    {
        GW_LOGE("pipes_file 打不开：%s（%s）", path, strerror(errno));
        return -1;
    }
    if (fseek(f, 0, SEEK_END) != 0 || (size = ftell(f)) < 0 || fseek(f, 0, SEEK_SET) != 0)
    {
        GW_LOGE("pipes_file 读取失败：%s", path);
        fclose(f);
        return -1;
    }
    if (size <= 0 || size > PIPE_FILE_MAX)
    {
        GW_LOGE("pipes_file 大小异常（%ld 字节，上限 %d）：%s", size, PIPE_FILE_MAX, path);
        fclose(f);
        return -1;
    }

    buf = (char *)malloc((size_t)size + 1);
    if (!buf)
    {
        GW_LOGE("pipes_file 内存不足：%s", path);
        fclose(f);
        return -1;
    }
    got = fread(buf, 1, (size_t)size, f);
    fclose(f);
    if (got != (size_t)size)
    {
        GW_LOGE("pipes_file 未读完：%s", path);
        free(buf);
        return -1;
    }
    buf[got] = '\0';

    c.p = buf;
    c.end = buf + got;

    if (j_obj_start(&c))
    {
        GW_LOGE("pipes_file 不是 JSON 对象：%s", path);
        free(buf);
        return -1;
    }
    while ((r = j_obj_next(&c)) == 1)
    {
        char key[32];

        if (j_string(&c, key, sizeof(key)) || j_expect(&c, ':'))
        {
            GW_LOGE("pipes_file JSON 语法错误（键）：%s", path);
            free(buf);
            return -1;
        }
        if (strcmp(key, "pipes") == 0)
        {
            int r2;
            if (j_arr_start(&c))
            {
                GW_LOGE("pipes_file 的 pipes 不是数组：%s", path);
                free(buf);
                return -1;
            }
            while ((r2 = j_arr_next(&c)) == 1)
            {
                if (count < GW_PIPES_MAX)
                {
                    if (parse_pipe(&c, &s_pipes[count]))
                    {
                        GW_LOGE("pipes_file 第 %d 段管段无效：%s", count + 1, path);
                        free(buf);
                        return -1;
                    }
                    count++;
                }
                else if (j_skip(&c))
                {
                    free(buf);
                    return -1;
                }
            }
            if (r2 < 0)
            {
                GW_LOGE("pipes_file 的 pipes 数组未闭合：%s", path);
                free(buf);
                return -1;
            }
            found = true;
        }
        else if (j_skip(&c))
        {
            GW_LOGE("pipes_file JSON 语法错误（值）：%s", path);
            free(buf);
            return -1;
        }
    }
    free(buf);

    if (r < 0 || !found || count == 0)
    {
        GW_LOGE("pipes_file 里没有有效的 pipes 数组：%s", path);
        return -1;
    }

    s_count = count;
    s_loaded = true;
    GW_LOGI("管段数据来自 pipes_file：%s（%d 段）", path, count);
    return 0;
}

bool gw_pipes_loaded(void)
{
    return s_loaded && s_count > 0;
}

int gw_pipes_count(void)
{
    return s_count;
}

const gw_pipe_t *gw_pipes_at(int index)
{
    if (index < 0 || index >= s_count)
    {
        return NULL;
    }
    return &s_pipes[index];
}
