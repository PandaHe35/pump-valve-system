/*************************************************************************************
 * gw_api.c —— 路由实现与极简请求体解析
 *************************************************************************************/
#include "gw_api.h"
#include "gw_caps.h"
#include "gw_simbus.h"

#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------- 请求体取值 */

/* 定位 "key" 后的冒号，返回值的起始指针；找不到返回 NULL */
static const char *find_value(const char *body, const char *key)
{
    if (!body || !key)
    {
        return NULL;
    }
    size_t klen = strlen(key);
    const char *p = body;

    while ((p = strchr(p, '"')) != NULL)
    {
        const char *name = p + 1;
        const char *end = strchr(name, '"');
        if (!end)
        {
            return NULL;
        }
        if ((size_t)(end - name) == klen && strncmp(name, key, klen) == 0)
        {
            const char *c = end + 1;
            while (*c && *c != ':')
            {
                c++;
            }
            if (*c != ':')
            {
                return NULL;
            }
            c++;
            while (*c && isspace((unsigned char)*c))
            {
                c++;
            }
            return c;
        }
        p = end + 1;
    }
    return NULL;
}

int gw_json_pick_string(const char *body, const char *key, char *out, size_t cap)
{
    const char *v = find_value(body, key);
    if (!v || *v != '"')
    {
        return -1;
    }
    v++;
    size_t n = 0;
    while (*v && *v != '"' && n + 1 < cap)
    {
        if (*v == '\\' && v[1])
        {
            v++;
            switch (*v)
            {
            case 'n': out[n++] = '\n'; break;
            case 't': out[n++] = '\t'; break;
            case 'r': out[n++] = '\r'; break;
            default:  out[n++] = *v;   break;
            }
        }
        else
        {
            out[n++] = *v;
        }
        v++;
    }
    out[n] = '\0';
    return (*v == '"') ? 0 : -1;
}

int gw_json_pick_number(const char *body, const char *key, double *out)
{
    const char *v = find_value(body, key);
    if (!v)
    {
        return -1;
    }
    char *end = NULL;
    double d = strtod(v, &end);
    if (end == v)
    {
        return -1;
    }
    *out = d;
    return 0;
}

/* ------------------------------------------------------------ 响应 */

/* 原样转发（capabilities 标定文件） */
static void resp_raw(gw_resp_t *resp, int status, const char *body, size_t len)
{
    resp->status = status;
    resp->len = len;
    resp->body = (char *)malloc(len + 1);
    if (resp->body)
    {
        memcpy(resp->body, body, len);
        resp->body[len] = '\0';
    }
    else
    {
        resp->len = 0;
    }
}

static void resp_json(gw_resp_t *resp, int status, gw_json_t *j)
{
    resp->status = status;
    resp->len = gw_json_len(j);
    resp->body = (char *)malloc(resp->len + 1);
    if (resp->body)
    {
        memcpy(resp->body, gw_json_str(j), resp->len + 1);
    }
    else
    {
        resp->len = 0;
    }
    gw_json_free(j);
}

static void resp_error(gw_resp_t *resp, int status, const char *code, const char *message)
{
    gw_json_t j;
    gw_json_init(&j, 256);
    gw_json_obj_begin(&j);
    gw_json_kv_int(&j, "error_status", status);
    gw_json_kv_str(&j, "error", code);
    gw_json_kv_str(&j, "message", message);
    gw_json_obj_end(&j);
    resp_json(resp, status, &j);
}

void gw_api_free(gw_resp_t *resp)
{
    if (resp->body)
    {
        free(resp->body);
        resp->body = NULL;
    }
    resp->len = 0;
}

/* ------------------------------------------------------------ 指令 */

static void handle_command(gw_model_t *m, const gw_req_t *req, gw_resp_t *resp)
{
    char point_id[GW_PT_ID_MAX] = { 0 };
    char unit[16] = { 0 };
    char command_id[GW_CMD_ID_MAX] = { 0 };
    double value = 0.0;

    if (gw_json_pick_string(req->body, "point_id", point_id, sizeof(point_id)) != 0 ||
        gw_json_pick_string(req->body, "unit", unit, sizeof(unit)) != 0 ||
        gw_json_pick_string(req->body, "command_id", command_id, sizeof(command_id)) != 0 ||
        gw_json_pick_number(req->body, "value", &value) != 0)
    {
        resp_error(resp, 400, "bad_request", "缺少 point_id / value / unit / command_id");
        return;
    }

    gw_receipt_t rc;
    int status = gw_model_command(m, point_id, value, unit, command_id, &rc);

    gw_json_t j;
    gw_json_init(&j, 512);
    gw_json_obj_begin(&j);
    gw_json_kv_str(&j, "command_id", rc.command_id);
    gw_json_kv_str(&j, "point_id", rc.point_id);
    gw_json_kv_bool(&j, "accepted", rc.accepted);
    gw_json_kv_bool(&j, "duplicate", rc.duplicate);
    gw_json_kv_num(&j, "accepted_at_s", rc.accepted_at_s);
    gw_json_kv_str(&j, "status", rc.status);
    gw_json_obj_end(&j);
    resp_json(resp, status, &j);
}

/* ------------------------------------------------------------ 路由 */

void gw_api_handle(gw_model_t *m, const gw_req_t *req, gw_resp_t *resp)
{
    bool is_get = strcmp(req->method, "GET") == 0;
    bool is_post = strcmp(req->method, "POST") == 0;

    if (is_get && strcmp(req->path, "/plant/manifest") == 0)
    {
        gw_json_t j;
        gw_json_init(&j, 8192);
        gw_model_lock(m);
        gw_model_manifest(m, &j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }
    if (is_get && strcmp(req->path, "/plant/capabilities") == 0)
    {
        size_t raw_len = 0;
        const char *raw = gw_caps_raw(&raw_len);

        if (raw && raw_len)
        {
            /* 标定文件存在：原样转发，网关不增删任何字段 */
            resp_raw(resp, 200, raw, raw_len);
            return;
        }

        gw_json_t j;
        gw_json_init(&j, 4096);
        gw_model_lock(m);
        gw_model_capabilities(m, &j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }
    if (is_get && strcmp(req->path, "/plant/frame") == 0)
    {
        gw_json_t j;
        gw_json_init(&j, 8192);
        gw_model_lock(m);
        gw_model_apply_staleness(m);
        gw_model_frame(m, &j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }
    if (is_get && strcmp(req->path, "/plant/health") == 0)
    {
        gw_json_t j;
        gw_json_init(&j, 1024);
        gw_model_lock(m);
        gw_model_health(m, &j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }
    if (is_get && strcmp(req->path, "/plant/state") == 0)
    {
        gw_json_t j;
        gw_json_init(&j, 8192);
        gw_model_lock(m);
        gw_model_state(m, &j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }
    if (is_get && strcmp(req->path, "/plant/topology") == 0)
    {
        gw_json_t j;
        gw_json_init(&j, 4096);
        gw_model_lock(m);
        gw_model_topology(m, &j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }
    if (is_post && strcmp(req->path, "/plant/commands") == 0)
    {
        gw_model_lock(m);
        handle_command(m, req, resp);
        gw_model_unlock(m);
        return;
    }
    if (is_post && strcmp(req->path, "/plant/heartbeat") == 0)
    {
        gw_json_t j;
        gw_json_init(&j, 256);
        gw_model_lock(m);
        m->last_heartbeat_ms = gw_now_ms();
        gw_json_obj_begin(&j);
        gw_json_kv_bool(&j, "ok", true);
        gw_json_kv_num(&j, "time_s", gw_model_now_s(m));
        gw_json_obj_end(&j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }

    /* 终端 HMI 的仿真控制盘（play/pause/step/speed/reset）。
     * 实机没有"仿真时钟"，这些动作没有意义；返回 200 + applied=false，
     * 让 HMI 能正常显示而不是弹 404/422 错误。真正的泵/阀动作走 /plant/commands。 */
    if (is_post && strcmp(req->path, "/plant/control") == 0)
    {
        char action[32] = { 0 };
        double value = 0.0;
        gw_json_pick_string(req->body, "action", action, sizeof(action));
        gw_json_pick_number(req->body, "value", &value);

        /* sim 后端：时钟在仿真物理层手里，网关把它转给仿真桥并等回执，
         * 然后把真实结果回给终端（否则 HMI 的"暂停仿真"永远按不动）。 */
        if (gw_simbus_virtual_sink())
        {
            bool applied = false;
            bool running = true;
            bool got = (gw_simbus_plant_control(action, value, &applied,
                                                &running) == 0);

            gw_json_t j;
            gw_json_init(&j, 512);
            gw_model_lock(m);
            gw_json_obj_begin(&j);
            gw_json_kv_num(&j, "time_s", gw_model_now_s(m));
            gw_json_kv_bool(&j, "running", got ? running : true);
            gw_json_kv_int(&j, "speed", 1);
            gw_json_kv_null(&j, "error");
            gw_json_kv_bool(&j, "applied", applied);
            gw_json_kv_str(&j, "action", action);
            gw_json_kv_str(&j, "reason", got
                ? (applied ? "已由仿真物理层执行"
                           : "仿真物理层拒绝执行该动作")
                : "仿真桥未响应，仿真物理层的时钟未改变");
            gw_json_obj_end(&j);
            gw_model_unlock(m);
            resp_json(resp, 200, &j);
            return;
        }

        /* real 后端（或 sim 但虚拟总线未启用）：真实设备没有仿真时钟。 */
        gw_json_t j;
        gw_json_init(&j, 512);
        gw_model_lock(m);
        gw_json_obj_begin(&j);
        gw_json_kv_num(&j, "time_s", gw_model_now_s(m));
        gw_json_kv_bool(&j, "running", true);
        gw_json_kv_int(&j, "speed", 1);
        gw_json_kv_null(&j, "error");
        gw_json_kv_bool(&j, "applied", false);
        gw_json_kv_str(&j, "action", action);
        gw_json_kv_str(&j, "reason",
                       "实机网关没有仿真时钟/倍率；泵与阀请用 /plant/commands 下发绝对给定");
        gw_json_obj_end(&j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }

    /* 终端工程页的模型参数写入。实机参数来自现场标定（gateway.conf），
     * 运行期不允许被远程改写，返回当前值 + applied=false。 */
    if (is_post && strcmp(req->path, "/plant/config") == 0)
    {
        gw_json_t j;
        gw_json_init(&j, 8192);
        gw_model_lock(m);
        gw_json_obj_begin(&j);
        gw_json_kv_bool(&j, "applied", false);
        gw_json_kv_str(&j, "reason",
                       "实机参数由 gateway.conf 与现场标定决定，运行期不可远程改写");
        gw_json_key(&j, "capabilities");
        gw_model_capabilities(m, &j);
        gw_json_key(&j, "state");
        gw_model_state(m, &j);
        gw_json_obj_end(&j);
        gw_model_unlock(m);
        resp_json(resp, 200, &j);
        return;
    }

    resp_error(resp, 404, "not_found", "接口不存在");
}
