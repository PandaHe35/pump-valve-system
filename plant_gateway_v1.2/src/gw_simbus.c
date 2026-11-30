/*************************************************************************************
 * gw_simbus.c —— 虚拟总线（阶段2：接管三条链路）
 *
 * 设计要点见 gw_simbus.h。本文件分三层：
 *   1) 纯逻辑层：feed_line()、emit_can()、emit_zb()、工程量换算
 *      —— 不碰 socket，可在主机侧单测；
 *   2) 传输层：一条 TCP 连接 + 读线程，行分隔 ASCII；
 *   3) 状态层：AIW/DI 镜像与统计。
 *************************************************************************************/
#include "gw_simbus.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "gw_can.h"
#include "gw_common.h"
#include "gw_zigbee.h"
#include "gw_zb_proto.h"

#define SB_SPAN_LO      4.0
#define SB_SPAN_HI      20.0
#define SB_LINE_MAX     1024
#define SB_RX_MAX       (16 * 1024)

/* 只有这种后端才真的有"接收方"（仿真桥 + 仿真物理层）。real 模式发出去的
 * 帧是要驱动真实设备的，不属于仿真时钟控制范围。s_sim 在下面定义，
 * 因此这里用前向声明 + 定义后置实现。 */
static bool sb_sim_worthy(void);

/* s_sim 定义见下方 */

typedef struct
{
    bool      active;
    char      mode[16];         /* real / sim：只有 sim 才有虚拟接收方 */
    char      host[GW_CFG_STR];
    int       port;
    int       timeout_ms;

    int       fd;
    bool      connected;
    pthread_t tid;
    bool      thread_ok;
    volatile bool running;
    pthread_mutex_t tx_lock;
    uint64_t  next_connect_ms;

    uint16_t  aiw[MAX_AI_DATA_SIZE];
    uint8_t   di[MAX_DI_DATA_SIZE];

    gw_simbus_stats_t st;
    uint64_t  last_rx_ms;
    uint64_t  last_aiw_ms;      /* 最近一次 AIW 帧，用于超时判定 */
} gw_simbus_t;

/* 以下两个函数体在 s_sim 定义之后（见 C 语言前向声明位置）*/

static gw_simbus_t s_sim;

static bool sb_sim_worthy(void)
{
    return s_sim.active && strcmp(s_sim.mode, "sim") == 0;
}

/* 最近一次从物理层获知的时钟状态（PLANT_CTL 回执时更新）。
 * 返回 0 表示"已知"，-1 表示还没收到过回执。 */
static bool   s_plant_clock_known = false;
static bool   s_plant_clock_running = true;

int gw_simbus_plant_clock(bool *running)
{
    if (!s_plant_clock_known)
    {
        return -1;
    }
    if (running)
    {
        *running = s_plant_clock_running;
    }
    return 0;
}

void gw_simbus_set_plant_clock(bool running)
{
    s_plant_clock_known = true;
    s_plant_clock_running = running;
}

bool gw_simbus_virtual_sink(void)
{
    return sb_sim_worthy();
}

/* ============================================================ 小工具 */

static uint16_t round_u16(double v)
{
    if (v <= 0.0)
    {
        return 0;
    }
    if (v >= 65535.0)
    {
        return 0xFFFF;
    }
    return (uint16_t)(v + 0.5);
}

static int hex_nibble(int c)
{
    if (c >= '0' && c <= '9') { return c - '0'; }
    if (c >= 'a' && c <= 'f') { return c - 'a' + 10; }
    if (c >= 'A' && c <= 'F') { return c - 'A' + 10; }
    return -1;
}

/* "0A1B2C" → bytes。返回字节数，非法返回 -1。 */
static int hex_decode(const char *s, uint8_t *out, int cap)
{
    int n = 0;
    while (s[0] && s[1])
    {
        int hi = hex_nibble(s[0]);
        int lo = hex_nibble(s[1]);
        if (hi < 0 || lo < 0 || n >= cap)
        {
            return -1;
        }
        out[n++] = (uint8_t)((hi << 4) | lo);
        s += 2;
    }
    return s[0] ? -1 : n;
}

static void hex_encode(const uint8_t *b, int n, char *out, size_t cap)
{
    static const char *H = "0123456789ABCDEF";
    size_t o = 0;
    int i;
    for (i = 0; i < n && o + 2 < cap; i++)
    {
        out[o++] = H[(b[i] >> 4) & 0x0F];
        out[o++] = H[b[i] & 0x0F];
    }
    out[o] = '\0';
}

/* ============================================================ 生命周期 */

int gw_simbus_init(const gw_config_t *cfg)
{
    memset(&s_sim, 0, sizeof(s_sim));
    s_sim.fd = -1;
    pthread_mutex_init(&s_sim.tx_lock, NULL);

    if (!cfg || strcmp(cfg->backend_mode, "sim") != 0)
    {
        s_sim.active = false;
        return 0;
    }

    s_sim.active = true;
    gw_strcpy(s_sim.mode, sizeof(s_sim.mode), cfg->backend_mode);
    gw_strcpy(s_sim.host, sizeof(s_sim.host), cfg->backend_sim_host);
    s_sim.port       = cfg->backend_sim_port;
    s_sim.timeout_ms = cfg->backend_sim_timeout_ms > 0
                       ? cfg->backend_sim_timeout_ms : 800;

    /* 未写入的 AIW 保持 0：按 gw_io 判据即“无信号 → invalid”，
     * 满足“仿真里没有的仪表不得报 good”。 */
    GW_LOGI("虚拟总线启用（backend.mode=sim）目标 %s:%d timeout=%dms",
            s_sim.host, s_sim.port, s_sim.timeout_ms);
    return 0;
}

void gw_simbus_stop(void)
{
    if (s_sim.thread_ok)
    {
        s_sim.running = false;
        pthread_join(s_sim.tid, NULL);
        s_sim.thread_ok = false;
    }
    pthread_mutex_lock(&s_sim.tx_lock);
    if (s_sim.fd >= 0)
    {
        close(s_sim.fd);
        s_sim.fd = -1;
    }
    s_sim.connected = false;
    pthread_mutex_unlock(&s_sim.tx_lock);

    if (s_sim.active)
    {
        GW_LOGI("虚拟总线已停止");
    }
    s_sim.active = false;
}

bool gw_simbus_active(void)
{
    return s_sim.active;
}

/* ---------------------------------------------- 物理层时钟命令（转发） */

#define SB_CTL_WAIT_MS 3000

static void sb_send_line(const char *line);

static pthread_mutex_t s_ctl_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  s_ctl_cond = PTHREAD_COND_INITIALIZER;
static char  s_ctl_action[32];
static bool  s_ctl_reply_ok;
static bool  s_ctl_reply_running;
static int   s_ctl_pending;      /* >0 表示还有一次请求在等回执 */
static int   s_ctl_done;         /* 回执序号，与 s_ctl_pending 配对 */

static bool sb_ctl_supported(const char *action)
{
    return action &&
           (strcmp(action, "play") == 0 || strcmp(action, "pause") == 0 ||
            strcmp(action, "step") == 0 || strcmp(action, "speed") == 0 ||
            strcmp(action, "reset") == 0);
}

int gw_simbus_plant_control(const char *action, double value, bool *applied,
                            bool *running)
{
    char line[96];
    char value_s[32] = "";
    int my_seq;
    struct timespec ts;

    if (applied)
    {
        *applied = false;
    }
    if (!sb_sim_worthy() || !sb_ctl_supported(action))
    {
        return -1;
    }
    if (value > -1e9 && value < 1e9 && value != 0.0)
    {
        snprintf(value_s, sizeof(value_s), "%.0f", value);
    }
    snprintf(line, sizeof(line), "PLANT_CTL %s %s\n", action, value_s);

    pthread_mutex_lock(&s_ctl_lock);
    s_ctl_pending++;
    my_seq = s_ctl_pending;
    gw_strcpy(s_ctl_action, sizeof(s_ctl_action), action);
    s_ctl_reply_ok = false;
    pthread_mutex_unlock(&s_ctl_lock);

    sb_send_line(line);

    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += SB_CTL_WAIT_MS / 1000;
    ts.tv_nsec += (long)(SB_CTL_WAIT_MS % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L)
    {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&s_ctl_lock);
    while (s_ctl_done < my_seq)
    {
        if (pthread_cond_timedwait(&s_ctl_cond, &s_ctl_lock, &ts) != 0)
        {
            break;                  /* 超时：桥没有回执 */
        }
    }
    if (s_ctl_done < my_seq)
    {
        pthread_mutex_unlock(&s_ctl_lock);
        return -1;
    }
    if (applied)
    {
        *applied = s_ctl_reply_ok;
    }
    if (running)
    {
        *running = s_ctl_reply_running;
    }
    /* 记下物理层时钟状态，供 /plant/health 的 running 使用 */
    s_plant_clock_known = true;
    s_plant_clock_running = s_ctl_reply_running;
    pthread_mutex_unlock(&s_ctl_lock);
    return 0;
}

/* ============================================================ 线路协议 */

int gw_simbus_feed_line(const char *line)
{
    char cmd[16];
    int n;

    if (!line)
    {
        return -1;
    }
    while (*line == ' ' || *line == '\t' || *line == '\r')
    {
        line++;
    }
    if (*line == '\0' || *line == '#')
    {
        return 0;                       /* 空行/注释行忽略 */
    }

    n = sscanf(line, "%15s", cmd);
    if (n != 1)
    {
        return -1;
    }

    if (strcmp(cmd, "AIW") == 0)
    {
        int idx = -1;
        unsigned raw = 0;
        if (sscanf(line, "%*s %d %u", &idx, &raw) != 2)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        gw_simbus_set_aiw(idx, (uint16_t)raw);
        s_sim.st.aiw_rx++;
        return 0;
    }
    if (strcmp(cmd, "DI") == 0)
    {
        int idx = -1;
        unsigned raw = 0;
        if (sscanf(line, "%*s %d %u", &idx, &raw) != 2)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        gw_simbus_set_di(idx, (uint8_t)(raw ? 1 : 0));
        s_sim.st.aiw_rx++;
        return 0;
    }
    if (strcmp(cmd, "CAN_RX") == 0)
    {
        unsigned id = 0;
        char hex[64];
        uint8_t data[8];        int len;
        struct CanmMsg msg;

        if (sscanf(line, "%*s %x %63s", &id, hex) != 2)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        len = hex_decode(hex, data, (int)sizeof(data));
        if (len < 0)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        memset(&msg, 0, sizeof(msg));
        msg.ID  = id;
        msg.IDE = 1;                    /* 扩展帧，与现场一致 */
        msg.len = (uint8_t)len;
        memcpy(msg.data, data, (size_t)len);
        if (gw_can_deliver(0, &msg) != 0)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        s_sim.st.can_rx++;
        return 0;
    }
    if (strcmp(cmd, "PLANT_CTL_RX") == 0)
    {
        /* 桥对 PLANT_CTL 的回执：动作名 OK running */
        char act[32] = { 0 };
        int ok = 0;
        int run = 0;

        if (sscanf(line, "%*s %31s %d %d", act, &ok, &run) != 3)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        pthread_mutex_lock(&s_ctl_lock);
        s_ctl_reply_ok = (ok != 0);
        s_ctl_reply_running = (run != 0);
        s_ctl_done = s_ctl_pending;     /* 让等待方看到“已回执” */
        pthread_cond_broadcast(&s_ctl_cond);
        pthread_mutex_unlock(&s_ctl_lock);
        s_sim.st.plant_ctl_rx++;
        return 0;
    }
    if (strcmp(cmd, "ZB_RX") == 0)
    {
        char hex[GW_ZB_MAX_FRAME * 2 + 8];
        uint8_t buf[GW_ZB_MAX_FRAME];
        int len;

        if (sscanf(line, "%*s %511s", hex) != 1)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        len = hex_decode(hex, buf, (int)sizeof(buf));
        if (len <= 0)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        if (gw_zigbee_deliver(buf, (size_t)len) != 0)
        {
            s_sim.st.bad_lines++;
            return -1;
        }
        s_sim.st.zb_rx++;
        return 0;
    }
    if (strcmp(cmd, "PING") == 0)
    {
        return 0;
    }

    s_sim.st.bad_lines++;
    return -1;
}

/* 发送一行（未连接时丢弃并计数） */
static void sb_send_line(const char *line)
{
    size_t len;
    ssize_t w;

    s_sim.st.tx_lines++;
    if (!s_sim.connected || s_sim.fd < 0)
    {
        return;
    }
    len = strlen(line);
    pthread_mutex_lock(&s_sim.tx_lock);
    w = send(s_sim.fd, line, len, MSG_NOSIGNAL);
    if (w != (ssize_t)len)
    {
        /* 连接已坏：交给读线程重连 */
        s_sim.connected = false;
    }
    pthread_mutex_unlock(&s_sim.tx_lock);
}

int gw_simbus_emit_can(uint32_t id, const uint8_t *data, int len)
{
    char hex[32];
    char line[96];

    if (!s_sim.active)
    {
        return -1;
    }
    if (len > 8)
    {
        len = 8;
    }
    hex_encode(data, len, hex, sizeof(hex));
    snprintf(line, sizeof(line), "CAN_TX %08X %s\n", id, hex);
    sb_send_line(line);
    s_sim.st.can_tx++;
    return 0;
}

int gw_simbus_emit_zb_frame(const uint8_t *frame, int n)
{
    char hex[GW_ZB_MAX_FRAME * 2 + 8];
    char line[GW_ZB_MAX_FRAME * 2 + 32];

    if (!s_sim.active || !frame || n <= 0 || n > GW_ZB_MAX_FRAME)
    {
        return -1;
    }
    /* 帧由 gw_zigbee_send 用真实编码器生成，这里只做十六进制透传 */
    hex_encode(frame, n, hex, sizeof(hex));
    snprintf(line, sizeof(line), "ZB_TX %s\n", hex);
    sb_send_line(line);
    s_sim.st.zb_tx++;
    return 0;
}

/* ============================================================ 镜像访问 */

void gw_simbus_set_aiw(int index, uint16_t raw)
{
    if (index >= 0 && index < MAX_AI_DATA_SIZE)
    {
        s_sim.aiw[index] = raw;
        s_sim.last_aiw_ms = gw_now_ms();
    }
}

/* 最近一次收到 AIW 距今多少毫秒；从未收到时返回大数 */
uint64_t gw_simbus_aiw_age_ms(void)
{
    if (s_sim.last_aiw_ms == 0)
    {
        return (uint64_t)-1;
    }
    return gw_now_ms() - s_sim.last_aiw_ms;
}

void gw_simbus_set_di(int index, uint8_t raw)
{
    if (index >= 0 && index < MAX_DI_DATA_SIZE)
    {
        s_sim.di[index] = raw ? 1 : 0;
    }
}

int gw_simbus_get_aiw(int index, uint16_t *out)
{
    if (!s_sim.active || index < 0 || index >= MAX_AI_DATA_SIZE || !out)
    {
        return -1;
    }
    *out = s_sim.aiw[index];
    return 0;
}

int gw_simbus_get_di(int index, uint8_t *out)
{
    if (!s_sim.active || index < 0 || index >= MAX_DI_DATA_SIZE || !out)
    {
        return -1;
    }
    *out = s_sim.di[index];
    return 0;
}

void gw_simbus_stats(gw_simbus_stats_t *out)
{
    if (!out)
    {
        return;
    }
    *out = s_sim.st;
    out->connected = s_sim.connected;
    out->last_rx_age_s = s_sim.last_rx_ms
        ? (double)(gw_now_ms() - s_sim.last_rx_ms) / 1000.0 : -1.0;
}

/* ============================================================ 工程量换算 */

uint16_t gw_simbus_raw_from_mpa(double mpa, double p_min, double p_max, int unit_ua)
{
    double span = p_max - p_min;
    double ma;

    if (fabs(span) < 1e-12)
    {
        return 0;
    }
    ma = SB_SPAN_LO + (mpa - p_min) * (SB_SPAN_HI - SB_SPAN_LO) / span;
    if (ma <= 0.0)
    {
        return 0;
    }
    /* 4~20 mA 之外仍线性外推编码，让 gw_io 的 out_of_range 判据能触发 */
    return round_u16(unit_ua ? ma * 1000.0 : ma);
}

uint16_t gw_simbus_raw_from_temp(double celsius, int unit_tenth)
{
    if (celsius <= 0.0)
    {
        return 0;                       /* 0 在两侧协议里都表示“无信号” */
    }
    return round_u16(unit_tenth ? celsius * 10.0 : celsius);
}

/* ============================================================ 传输层 */

static bool sb_try_connect(void)
{
    struct sockaddr_in addr;
    int fd;

    fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
    {
        return false;
    }
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port   = htons((uint16_t)s_sim.port);
    if (inet_pton(AF_INET, s_sim.host, &addr.sin_addr) != 1)
    {
        close(fd);
        return false;
    }
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0)
    {
        close(fd);
        return false;
    }
    /* 阻塞式 socket + poll-before-recv：不依赖 fcntl(O_NONBLOCK)，
     * 在主机桩环境与目标机上都成立。 */
    pthread_mutex_lock(&s_sim.tx_lock);
    s_sim.fd = fd;
    s_sim.connected = true;
    pthread_mutex_unlock(&s_sim.tx_lock);

    s_sim.st.reconnect++;
    GW_LOGI("仿真桥已连接 %s:%d（第 %lu 次）", s_sim.host, s_sim.port,
            (unsigned long)s_sim.st.reconnect);
    return true;
}

static void sb_close_conn(void)
{
    pthread_mutex_lock(&s_sim.tx_lock);
    if (s_sim.fd >= 0)
    {
        close(s_sim.fd);
        s_sim.fd = -1;
    }
    s_sim.connected = false;
    pthread_mutex_unlock(&s_sim.tx_lock);
}

static void sb_handle_buffer(char *buf, size_t *used)
{
    size_t start = 0;
    size_t i;

    for (i = 0; i < *used; i++)
    {
        if (buf[i] == '\n')
        {
            buf[i] = '\0';
            gw_simbus_feed_line(buf + start);
            s_sim.st.rx_lines++;
            s_sim.last_rx_ms = gw_now_ms();
            start = i + 1;
        }
    }
    if (start > 0)
    {
        memmove(buf, buf + start, *used - start);
        *used -= start;
    }
    if (*used >= SB_LINE_MAX)
    {
        *used = 0;                      /* 超长行丢弃，防止无换行数据撑爆缓冲 */
        s_sim.st.bad_lines++;
    }
}

static void *sb_thread(void *arg)
{
    static char rx[SB_RX_MAX];
    size_t used = 0;

    (void)arg;
    while (s_sim.running)
    {
        struct pollfd pfd;
        int pr;

        if (!s_sim.connected)
        {
            uint64_t now = gw_now_ms();
            if (now >= s_sim.next_connect_ms)
            {
                if (!sb_try_connect())
                {
                    s_sim.next_connect_ms = now + 1000;   /* 1 s 重试 */
                }
            }
            if (!s_sim.connected)
            {
                gw_sleep_ms(100);
                continue;
            }
            used = 0;
        }

        pfd.fd = s_sim.fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        pr = poll(&pfd, 1, 100);

        if (pr < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            sb_close_conn();
            continue;
        }
        if (pr == 0)
        {
            continue;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
        {
            GW_LOGW("仿真桥连接中断，准备重连");
            sb_close_conn();
            continue;
        }
        if (pfd.revents & POLLIN)
        {
            ssize_t n = recv(s_sim.fd, rx + used, sizeof(rx) - used - 1, 0);
            if (n <= 0)
            {
                if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK))
                {
                    GW_LOGW("仿真桥断开（recv=%d）", (int)n);
                    sb_close_conn();
                }
                continue;
            }
            used += (size_t)n;
            rx[used] = '\0';
            sb_handle_buffer(rx, &used);
        }
    }
    sb_close_conn();
    return NULL;
}

int gw_simbus_connect(void)
{
    if (!s_sim.active || s_sim.thread_ok)
    {
        return 0;
    }
    s_sim.running = true;
    if (pthread_create(&s_sim.tid, NULL, sb_thread, NULL) != 0)
    {
        GW_LOGW("虚拟总线读线程创建失败");
        s_sim.running = false;
        return -1;
    }
    s_sim.thread_ok = true;
    return 0;
}

void gw_simbus_service(void)
{
    /* 读线程自管重连；此函数保留给后续统计上报/超时降级使用 */
}
