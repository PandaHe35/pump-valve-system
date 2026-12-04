/*************************************************************************************
 * gw_http.c —— 极简 HTTP/1.1 服务
 *
 * 设计取舍：
 *   - 一连接一线程（detach），并限制并发数，避免慢客户端拖住 10 Hz 的轮询；
 *   - 只支持 GET / POST，Connection: close，不做 chunked / keep-alive；
 *   - 请求头最大 8 KB，请求体最大 8 KB，日志只记方法与路径。
 *************************************************************************************/
#include "gw_http.h"
#include "gw_api.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <strings.h>
#include <unistd.h>

#define HTTP_MAX_CONN     32
#define HTTP_HDR_MAX      8192
#define HTTP_BODY_MAX     8192
#define HTTP_RCV_TIMEOUT  3      /* 秒 */
#define HTTP_SND_TIMEOUT_MS 3000 /* 单次发送等待可写的最长时间 */

static int             s_listen_fd = -1;
static volatile int    s_running = 0;
static pthread_t       s_thread;
static gw_model_t     *s_model = NULL;
static pthread_mutex_t s_conn_lock = PTHREAD_MUTEX_INITIALIZER;
static int             s_active_conn = 0;

typedef struct
{
    int fd;
} conn_ctx_t;

/* ------------------------------------------------------------ 响应 */

/* 写满整段；遇到 EAGAIN 用 poll 等可写，避免大响应（如 /plant/state 的历史）
 * 在慢客户端上被截断。返回 false 表示对端已不可写。 */
static bool send_all(int fd, const char *buf, size_t len)
{
    size_t sent = 0;
    while (sent < len)
    {
        ssize_t n = send(fd, buf + sent, len - sent, MSG_NOSIGNAL);
        if (n > 0)
        {
            sent += (size_t)n;
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        {
            struct pollfd pfd = { fd, POLLOUT, 0 };
            if (poll(&pfd, 1, HTTP_SND_TIMEOUT_MS) <= 0)
            {
                return false;
            }
            continue;
        }
        return false;
    }
    return true;
}

static const char *status_text(int status)
{
    switch (status)
    {
    case 200: return "OK";
    case 400: return "Bad Request";
    case 404: return "Not Found";
    case 409: return "Conflict";
    case 422: return "Unprocessable Entity";
    case 503: return "Service Unavailable";
    default:  return "Internal Server Error";
    }
}

/* 直接用静态字符串回一个响应（不分配内存，用于错误路径） */
static void send_simple(int fd, int status, const char *body)
{
    char head[320];
    size_t blen = body ? strlen(body) : 0;

    int n = snprintf(head, sizeof(head),
                     "HTTP/1.1 %d %s\r\n"
                     "Content-Type: application/json; charset=utf-8\r\n"
                     "Content-Length: %zu\r\n"
                     "Connection: close\r\n"
                     "Cache-Control: no-store\r\n"
                     "\r\n",
                     status, status_text(status), blen);
    if (!send_all(fd, head, (size_t)n))
    {
        return;
    }
    send_all(fd, body, blen);
}

static void respond(int fd, gw_resp_t *resp)
{
    char head[320];
    const char *body;
    size_t blen;

    /* 响应体分配失败（OOM）：给一个真正的 500，而不是 200 + "{}" */
    if (!resp->body || resp->len == 0)
    {
        send_simple(fd, 500,
                    "{\"error_status\":500,\"error\":\"oom\","
                    "\"message\":\"响应内存不足\"}");
        return;
    }
    body = resp->body;
    blen = resp->len;

    int n = snprintf(head, sizeof(head),
                     "HTTP/1.1 %d %s\r\n"
                     "Content-Type: application/json; charset=utf-8\r\n"
                     "Content-Length: %zu\r\n"
                     "Connection: close\r\n"
                     "Cache-Control: no-store\r\n"
                     "\r\n",
                     resp->status, status_text(resp->status), blen);
    if (!send_all(fd, head, (size_t)n))
    {
        return;
    }
    send_all(fd, body, blen);
}

/* ------------------------------------------------------------ 请求解析 */

static int read_request(int fd, char *buf, size_t cap, size_t *hdr_len)
{
    size_t used = 0;
    while (used + 1 < cap)
    {
        ssize_t n = recv(fd, buf + used, cap - used - 1, 0);
        if (n == 0)
        {
            break;
        }
        if (n < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            return -1;
        }
        used += (size_t)n;
        buf[used] = '\0';
        char *end = strstr(buf, "\r\n\r\n");
        if (end)
        {
            *hdr_len = (size_t)(end - buf) + 4;
            return (int)used;
        }
    }
    return (int)used;
}

static void handle_conn(int fd)
{
    char *buf = (char *)malloc(HTTP_HDR_MAX + HTTP_BODY_MAX + 2);
    if (!buf)
    {
        close(fd);
        return;
    }

    size_t hdr_len = 0;
    int got = read_request(fd, buf, HTTP_HDR_MAX, &hdr_len);
    gw_resp_t resp = { 500, NULL, 0 };

    if (got <= 0 || hdr_len == 0)
    {
        send_simple(fd, 400,
                    "{\"error_status\":400,\"error\":\"bad_request\","
                    "\"message\":\"请求格式错误或请求头超长\"}");
        free(buf);
        close(fd);
        return;
    }

    gw_req_t req;
    memset(&req, 0, sizeof(req));

    /* 请求行：METHOD SP PATH SP VERSION */
    char *line_end = strstr(buf, "\r\n");
    if (line_end)
    {
        *line_end = '\0';
    }
    char *sp1 = strchr(buf, ' ');
    if (sp1)
    {
        *sp1 = '\0';
        char *path = sp1 + 1;
        char *sp2 = strchr(path, ' ');
        if (sp2)
        {
            *sp2 = '\0';
        }
        gw_strcpy(req.method, sizeof(req.method), buf);
        gw_strcpy(req.path, sizeof(req.path), path);

        /* 去掉 query string */
        char *q = strchr(req.path, '?');
        if (q)
        {
            *q = '\0';
        }
    }

    /* Content-Length */
    size_t content_len = 0;
    for (char *p = line_end ? line_end + 2 : buf; p && *p;)
    {
        char *eol = strstr(p, "\r\n");
        if (!eol)
        {
            break;
        }
        if (strncasecmp(p, "Content-Length:", 15) == 0)
        {
            content_len = (size_t)strtoul(p + 15, NULL, 10);
        }
        p = eol + 2;
    }
    if (content_len > HTTP_BODY_MAX)
    {
        send_simple(fd, 400,
                    "{\"error_status\":400,\"error\":\"body_too_large\","
                    "\"message\":\"请求体超过 8 KB 上限\"}");
        free(buf);
        close(fd);
        return;
    }

    /* 读满请求体 */
    size_t have = (size_t)got > hdr_len ? (size_t)got - hdr_len : 0;
    while (have < content_len)
    {
        ssize_t n = recv(fd, buf + hdr_len + have, content_len - have, 0);
        if (n <= 0)
        {
            break;
        }
        have += (size_t)n;
    }
    buf[hdr_len + have] = '\0';
    req.body = buf + hdr_len;
    req.body_len = have;

    gw_api_handle(s_model, &req, &resp);
    respond(fd, &resp);
    gw_api_free(&resp);
    free(buf);
    close(fd);
}

static void *conn_thread(void *arg)
{
    conn_ctx_t *ctx = (conn_ctx_t *)arg;
    int fd = ctx->fd;
    free(ctx);

    struct timeval tv;
    tv.tv_sec = HTTP_RCV_TIMEOUT;
    tv.tv_usec = 0;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    handle_conn(fd);

    pthread_mutex_lock(&s_conn_lock);
    s_active_conn--;
    pthread_mutex_unlock(&s_conn_lock);
    return NULL;
}

/* ------------------------------------------------------------ 监听 */

static void *listen_thread(void *arg)
{
    (void)arg;
    GW_LOGI("HTTP 服务线程启动");

    while (s_running)
    {
        struct pollfd pfd;
        pfd.fd = s_listen_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;

        int pr = poll(&pfd, 1, 500);
        if (pr <= 0)
        {
            continue;
        }

        struct sockaddr_in peer;
        socklen_t peer_len = sizeof(peer);
        int fd = accept(s_listen_fd, (struct sockaddr *)&peer, &peer_len);
        if (fd < 0)
        {
            if (errno != EINTR)
            {
                GW_LOGW("accept 失败: %s", strerror(errno));
            }
            continue;
        }

        pthread_mutex_lock(&s_conn_lock);
        bool too_many = (s_active_conn >= HTTP_MAX_CONN);
        if (!too_many)
        {
            s_active_conn++;
        }
        pthread_mutex_unlock(&s_conn_lock);

        if (too_many)
        {
            GW_LOGW("并发连接超过 %d，拒绝新连接", HTTP_MAX_CONN);
            send_simple(fd, 503,
                        "{\"error_status\":503,\"error\":\"busy\","
                        "\"message\":\"并发连接过多，请稍后重试\"}");
            close(fd);
            continue;
        }

        conn_ctx_t *ctx = (conn_ctx_t *)malloc(sizeof(*ctx));
        if (!ctx)
        {
            close(fd);
            pthread_mutex_lock(&s_conn_lock);
            s_active_conn--;
            pthread_mutex_unlock(&s_conn_lock);
            continue;
        }
        ctx->fd = fd;

        pthread_t tid;
        if (pthread_create(&tid, NULL, conn_thread, ctx) != 0)
        {
            close(fd);
            free(ctx);
            pthread_mutex_lock(&s_conn_lock);
            s_active_conn--;
            pthread_mutex_unlock(&s_conn_lock);
            continue;
        }
        pthread_detach(tid);
    }

    GW_LOGI("HTTP 服务线程退出");
    return NULL;
}

int gw_http_start(gw_model_t *m, const char *bind_addr, int port)
{
    s_model = m;

    s_listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (s_listen_fd < 0)
    {
        GW_LOGE("socket 创建失败: %s", strerror(errno));
        return -1;
    }

    int on = 1;
    setsockopt(s_listen_fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    if (!bind_addr || !bind_addr[0] || strcmp(bind_addr, "0.0.0.0") == 0)
    {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    }
    else if (inet_pton(AF_INET, bind_addr, &addr.sin_addr) != 1)
    {
        GW_LOGE("监听地址非法: %s", bind_addr);
        close(s_listen_fd);
        s_listen_fd = -1;
        return -1;
    }

    if (bind(s_listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        GW_LOGE("bind %s:%d 失败: %s", bind_addr, port, strerror(errno));
        close(s_listen_fd);
        s_listen_fd = -1;
        return -1;
    }
    if (listen(s_listen_fd, 16) < 0)
    {
        GW_LOGE("listen 失败: %s", strerror(errno));
        close(s_listen_fd);
        s_listen_fd = -1;
        return -1;
    }

    s_running = 1;
    if (pthread_create(&s_thread, NULL, listen_thread, NULL) != 0)
    {
        GW_LOGE("HTTP 线程创建失败");
        s_running = 0;
        close(s_listen_fd);
        s_listen_fd = -1;
        return -1;
    }

    GW_LOGI("HTTP 监听 %s:%d", bind_addr, port);
    return 0;
}

void gw_http_stop(void)
{
    if (!s_running)
    {
        return;
    }
    s_running = 0;
    if (s_listen_fd >= 0)
    {
        shutdown(s_listen_fd, SHUT_RDWR);
    }
    pthread_join(s_thread, NULL);
    if (s_listen_fd >= 0)
    {
        close(s_listen_fd);
        s_listen_fd = -1;
    }
    GW_LOGI("HTTP 服务已停止");
}
