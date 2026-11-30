/*************************************************************************************
 * gw_zigbee.c —— ZigBee 透传模块串口层
 *
 * 与 190905 的对应关系：
 *   zigbee_module_init()      → zb_module_configure()
 *   zigbee_readCfg_cmd/rsp()  → zb_module_read_config()
 *   zigbee_writeCfg_cmd()     → zb_module_write_config()
 *   zigbee_reset_cmd()        → zb_module_reset()
 *   Msg_send_deal/Msg_receive → gw_zb_frame_build/gw_zb_frame_parse
 *
 * 模块配置写完后会复位，复位期间串口可能 1~3 s 无响应；这里按 190905 的
 * 时序等待（写 1 s + 复位 2 s），并且只在“读到配置且字段不一致”时才改写。
 *************************************************************************************/
#include "gw_zigbee.h"
#include "gw_simbus.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <termios.h>
#include <unistd.h>

#ifndef O_NOCTTY
#define O_NOCTTY 0
#endif
#ifndef O_NONBLOCK
#define O_NONBLOCK 0
#endif

#define ZB_CFG_INFO_LEN     65
/* 190905 的写命令实际发 72 字节：4 头 + 2 旧地址 + 65 dev_info + 1 字节填充。
 * 最后一个字节在旧代码里是未初始化栈值；这里固定 0，保证可重复。 */
#define ZB_CFG_WRITE_LEN    (7 + ZB_CFG_INFO_LEN)
#define ZB_CFG_RESET_LEN    7
#define ZB_RX_BUF_SIZE      2048
#define ZB_REOPEN_MS        2000
#define ZB_TX_TIMEOUT_MS    300

/* dev_info 偏移（与 190905 zigbee.c 一致） */
#define ZB_OFS_DEVMODE      32
#define ZB_OFS_CHANNEL      33
#define ZB_OFS_PANID        34
#define ZB_OFS_MYADDR       36
#define ZB_OFS_DSTADDR      46
#define ZB_OFS_SENDMODE     64

static struct
{
    bool               inited;
    bool               enabled;
    const gw_config_t *cfg;
    gw_model_t        *model;

    pthread_mutex_t    lock;        /* 保护 fd/统计/callback */
    pthread_mutex_t    tx_lock;
    int                fd;
    volatile bool      running;
    pthread_t          tid;

    gw_zb_rx_cb_t      cb;
    void              *user;

    bool               configured;
    bool               config_ok;
    uint64_t           last_rx_ms;
    uint64_t           last_open_try_ms;

    uint32_t           rx;
    uint32_t           tx;
    uint32_t           crc_err;
    uint32_t           parse_err;
    uint32_t           io_err;
} s;

/* ------------------------------------------------------------ 工具 */

static int zb_speed(int baud)
{
    switch (baud)
    {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
#ifdef B230400
    case 230400: return B230400;
#endif
    default:     return B115200;
    }
}

static void zb_put_u16le(uint8_t *p, int v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

static int zb_get_u16le(const uint8_t *p)
{
    return (int)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 直接写串口（配置阶段用，此时接收线程尚未启动） */
static int zb_raw_write(int fd, const uint8_t *buf, size_t len, int timeout_ms)
{
    size_t off = 0;
    while (off < len)
    {
        ssize_t n = write(fd, buf + off, len - off);
        if (n > 0)
        {
            off += (size_t)n;
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        {
            struct pollfd pfd = { fd, POLLOUT, 0 };
            int r = poll(&pfd, 1, timeout_ms);
            if (r <= 0)
            {
                return -1;
            }
            continue;
        }
        return -1;
    }
    return 0;
}

/* ------------------------------------------------------------ 模块配置 */

static int zb_module_read_config(int fd, uint8_t info[ZB_CFG_INFO_LEN])
{
    const uint8_t req[5] = { 0xAB, 0xBC, 0xCD, 0xD1, 0x05 };
    uint8_t buf[192];
    size_t used = 0;
    uint64_t deadline = gw_now_ms() + (uint64_t)s.cfg->zb_config_timeout_ms;

    tcflush(fd, TCIFLUSH);
    if (zb_raw_write(fd, req, sizeof(req), ZB_TX_TIMEOUT_MS) != 0)
    {
        return -1;
    }

    /* 模块可能在应答前带若干字节噪声，这里按字节流找 AB BC CD D1 */
    while (used < sizeof(buf) && gw_now_ms() < deadline)
    {
        struct pollfd pfd = { fd, POLLIN, 0 };
        int r = poll(&pfd, 1, 100);
        if (r > 0 && (pfd.revents & POLLIN))
        {
            ssize_t n = read(fd, buf + used, sizeof(buf) - used);
            if (n > 0)
            {
                used += (size_t)n;
            }
            else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
            {
                continue;
            }
            else
            {
                break;
            }
        }

        for (size_t i = 0; i + 4 + ZB_CFG_INFO_LEN <= used; i++)
        {
            if (buf[i] == 0xAB && buf[i + 1] == 0xBC &&
                buf[i + 2] == 0xCD && buf[i + 3] == 0xD1)
            {
                memcpy(info, &buf[i + 4], ZB_CFG_INFO_LEN);
                return 0;
            }
        }
    }

    GW_LOGW("ZigBee 模块读配置失败（收到 %u 字节，未找到 AB BC CD D1 应答）",
            (unsigned)used);
    return -1;
}

static int zb_module_reset(int fd, const uint8_t old_addr[2])
{
    uint8_t cmd[ZB_CFG_RESET_LEN] = { 0xAB, 0xBC, 0xCD, 0xD6, 0, 0, 0 };
    cmd[4] = old_addr[0];
    cmd[5] = old_addr[1];
    return zb_raw_write(fd, cmd, sizeof(cmd), ZB_TX_TIMEOUT_MS);
}

static int zb_module_write_config(int fd, const uint8_t info[ZB_CFG_INFO_LEN])
{
    uint8_t cmd[ZB_CFG_WRITE_LEN] = { 0 };
    uint8_t old_addr[2];

    /* 190905 用 dev_info[36..37]（旧 MyAddr）作为写配置/复位命令的标识 */
    old_addr[0] = info[ZB_OFS_MYADDR];
    old_addr[1] = info[ZB_OFS_MYADDR + 1];

    cmd[0] = 0xAB;
    cmd[1] = 0xBC;
    cmd[2] = 0xCD;
    cmd[3] = 0xD6;
    cmd[4] = old_addr[0];
    cmd[5] = old_addr[1];
    memcpy(&cmd[6], info, ZB_CFG_INFO_LEN);

    if (zb_raw_write(fd, cmd, sizeof(cmd), ZB_TX_TIMEOUT_MS) != 0)
    {
        return -1;
    }
    gw_sleep_ms(1000);

    if (zb_module_reset(fd, old_addr) != 0)
    {
        GW_LOGW("ZigBee 模块复位命令发送失败（配置已写入）");
    }
    gw_sleep_ms(2000);
    tcflush(fd, TCIFLUSH);
    return 0;
}

static bool zb_config_matches(const uint8_t info[ZB_CFG_INFO_LEN], const gw_config_t *cfg)
{
    return info[ZB_OFS_DEVMODE] == (uint8_t)cfg->zb_dev_mode &&
           info[ZB_OFS_CHANNEL] == (uint8_t)cfg->zb_channel &&
           zb_get_u16le(&info[ZB_OFS_PANID]) == cfg->zb_pan_id &&
           zb_get_u16le(&info[ZB_OFS_MYADDR]) == cfg->zb_local_addr &&
           zb_get_u16le(&info[ZB_OFS_DSTADDR]) == cfg->zb_dst_addr &&
           info[ZB_OFS_SENDMODE] == (uint8_t)cfg->zb_send_mode;
}

static void zb_module_configure(int fd)
{
    uint8_t info[ZB_CFG_INFO_LEN];

    if (s.configured)
    {
        return;
    }
    s.configured = true;

    /* configure_on_start=0：仍然读一次做校验/留日志，但绝不改写模块。
     * 现场是 ZLG ZBCOM-300IE（内置 AW5161P2），AB BC CD 是裸 ZM516x 的私有
     * 配置命令，ZBCOM 会把它当业务数据发到空中；所以只能先用 WirelessCfg
     * / zbcom_300ie_cfg.py 配好，再由网关只读使用。 */
    bool write_allowed = s.cfg->zb_configure_on_start != 0;

    int got = -1;
    for (int attempt = 0; attempt < 3; attempt++)
    {
        got = zb_module_read_config(fd, info);
        if (got == 0)
        {
            break;
        }
        gw_sleep_ms(400);   /* 模块可能刚上电，给它一点时间 */
    }
    if (got != 0)
    {
        /* 读不到就不要盲写：可能不是同款模块，盲写会把模块参数清掉 */
        GW_LOGW("ZigBee 模块配置：读取失败，按“已配置模块”继续；"
                "若阀门通讯异常，请用厂家工具确认信道/PAN/地址");
        return;
    }

    GW_LOGI("ZigBee 当前配置：DevMode=%u Chan=0x%02X PAN=0x%04X My=0x%04X Dst=0x%04X Send=%u",
            info[ZB_OFS_DEVMODE], info[ZB_OFS_CHANNEL],
            zb_get_u16le(&info[ZB_OFS_PANID]),
            zb_get_u16le(&info[ZB_OFS_MYADDR]),
            zb_get_u16le(&info[ZB_OFS_DSTADDR]),
            info[ZB_OFS_SENDMODE]);

    if (zb_config_matches(info, s.cfg))
    {
        s.config_ok = true;
        GW_LOGI("ZigBee 模块配置与 gateway.conf 一致，无需改写");
        return;
    }

    if (!write_allowed)
    {
        GW_LOGW("ZigBee 模块配置与 gateway.conf 不一致；configure_on_start=0，"
                "保持模块现有配置不写入。若四阀通讯正常可忽略此提示；"
                "否则请用 ZLG WirelessCfg 按文档配置信道/PAN/地址/广播模式。");
        return;
    }

    info[ZB_OFS_DEVMODE] = (uint8_t)s.cfg->zb_dev_mode;
    info[ZB_OFS_CHANNEL] = (uint8_t)s.cfg->zb_channel;
    zb_put_u16le(&info[ZB_OFS_PANID], s.cfg->zb_pan_id);
    zb_put_u16le(&info[ZB_OFS_MYADDR], s.cfg->zb_local_addr);
    zb_put_u16le(&info[ZB_OFS_DSTADDR], s.cfg->zb_dst_addr);
    info[ZB_OFS_SENDMODE] = (uint8_t)s.cfg->zb_send_mode;

    GW_LOGW("ZigBee 模块配置不一致，写入新配置并复位（约 3 s）…");
    if (zb_module_write_config(fd, info) != 0)
    {
        GW_LOGE("ZigBee 模块配置写入失败，按原配置继续");
        return;
    }
    s.config_ok = true;
    GW_LOGI("ZigBee 模块配置完成：Chan=0x%02X PAN=0x%04X My=0x%04X",
            s.cfg->zb_channel, s.cfg->zb_pan_id, s.cfg->zb_local_addr);
}

/* ------------------------------------------------------------ 串口 */

static int zb_serial_open(const gw_config_t *cfg)
{
    int fd = open(cfg->zb_device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
    {
        GW_LOGW("打开 ZigBee 串口 %s 失败：%s", cfg->zb_device, strerror(errno));
        return -1;
    }

    struct termios tio;
    if (tcgetattr(fd, &tio) != 0)
    {
        GW_LOGW("tcgetattr(%s) 失败：%s", cfg->zb_device, strerror(errno));
        close(fd);
        return -1;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~(CRTSCTS | CSTOPB | PARENB | CSIZE);
    tio.c_cflag |= CS8;
    tio.c_iflag &= ~(IXON | IXOFF | IXANY);
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 1;

    speed_t sp = (speed_t)zb_speed(cfg->zb_baud);
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);

    if (tcsetattr(fd, TCSANOW, &tio) != 0)
    {
        GW_LOGW("tcsetattr(%s) 失败：%s", cfg->zb_device, strerror(errno));
        close(fd);
        return -1;
    }
    tcflush(fd, TCIOFLUSH);
    GW_LOGI("ZigBee 串口已打开：%s %d 8N1", cfg->zb_device, cfg->zb_baud);
    return fd;
}

/* ------------------------------------------------------------ 接收线程 */

static void zb_dispatch(uint8_t *buf, size_t *used)
{
    size_t off = 0;

    while (off < *used)
    {
        gw_zb_frame_t f;
        size_t consumed = 0;
        int r = gw_zb_frame_parse(buf + off, *used - off, &f, &consumed);

        if (r == 1)
        {
            gw_zb_rx_cb_t cb;
            void *user;

            pthread_mutex_lock(&s.lock);
            s.rx++;
            s.last_rx_ms = gw_now_ms();
            cb = s.cb;
            user = s.user;
            pthread_mutex_unlock(&s.lock);

            if (cb)
            {
                cb(&f, user);
            }
            off += consumed;
        }
        else if (r == 0)
        {
            off += consumed;
            break;
        }
        else
        {
            pthread_mutex_lock(&s.lock);
            if (consumed > 0 && consumed <= 2)
            {
                s.crc_err++;
            }
            else
            {
                s.parse_err++;
            }
            pthread_mutex_unlock(&s.lock);
            off += (consumed > 0) ? consumed : 1;
        }
    }

    if (off > 0)
    {
        memmove(buf, buf + off, *used - off);
        *used -= off;
    }
    if (*used >= ZB_RX_BUF_SIZE)
    {
        /* 极端噪声导致缓冲区满：整段丢弃，重新同步 */
        *used = 0;
    }
}

static void *zb_rx_thread(void *arg)
{
    uint8_t buf[ZB_RX_BUF_SIZE];
    size_t used = 0;
    (void)arg;

    GW_LOGI("ZigBee 接收线程启动");
    while (s.running)
    {
        int fd;
        pthread_mutex_lock(&s.lock);
        fd = s.fd;
        pthread_mutex_unlock(&s.lock);

        if (fd < 0)
        {
            uint64_t now = gw_now_ms();
            if (now - s.last_open_try_ms >= ZB_REOPEN_MS)
            {
                s.last_open_try_ms = now;
                int nfd = zb_serial_open(s.cfg);
                if (nfd >= 0)
                {
                    zb_module_configure(nfd);
                    pthread_mutex_lock(&s.lock);
                    s.fd = nfd;
                    s.io_err = 0;
                    pthread_mutex_unlock(&s.lock);
                }
            }
            gw_sleep_ms(200);
            continue;
        }

        struct pollfd pfd = { fd, POLLIN, 0 };
        int r = poll(&pfd, 1, 100);
        if (r < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            goto io_fail;
        }
        if (r == 0)
        {
            continue;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))
        {
            goto io_fail;
        }
        if (pfd.revents & POLLIN)
        {
            ssize_t n = read(fd, buf + used, sizeof(buf) - used);
            if (n > 0)
            {
                used += (size_t)n;
                zb_dispatch(buf, &used);
            }
            else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
            {
                continue;
            }
            else
            {
                goto io_fail;
            }
        }
        continue;

io_fail:
        GW_LOGW("ZigBee 串口异常（%s），2 s 后重连", strerror(errno));
        pthread_mutex_lock(&s.lock);
        if (s.fd >= 0)
        {
            close(s.fd);
            s.fd = -1;
        }
        s.io_err++;
        pthread_mutex_unlock(&s.lock);
        used = 0;
        s.last_open_try_ms = 0;
    }

    GW_LOGI("ZigBee 接收线程退出");
    return NULL;
}

/* ------------------------------------------------------------ 对外接口 */

int gw_zigbee_start(gw_model_t *m, const gw_config_t *cfg)
{
    if (!cfg->zb_enable)
    {
        GW_LOGW("ZigBee 未启用（[zigbee] enable=0），四阀不可用");
        return -1;
    }

    memset(&s, 0, sizeof(s));
    pthread_mutex_init(&s.lock, NULL);
    pthread_mutex_init(&s.tx_lock, NULL);
    s.fd = -1;
    s.cfg = cfg;
    s.model = m;
    s.enabled = true;
    s.inited = true;

    if (gw_simbus_active())
    {
        /* 虚拟总线：不打开串口、不配置模块；帧由 ZB_RX 行注入 */
        s.fd = -1;
        GW_LOGI("四阀 ZigBee 走虚拟总线（backend.mode=sim），未打开 %s", cfg->zb_device);
        return 0;
    }

    s.fd = zb_serial_open(cfg);
    if (s.fd >= 0)
    {
        zb_module_configure(s.fd);
    }
    else
    {
        GW_LOGW("ZigBee 串口暂不可用，接收线程将继续重试");
    }

    s.running = true;
    if (pthread_create(&s.tid, NULL, zb_rx_thread, NULL) != 0)
    {
        GW_LOGE("ZigBee 接收线程创建失败");
        s.running = false;
        if (s.fd >= 0)
        {
            close(s.fd);
            s.fd = -1;
        }
        return -1;
    }
    return 0;
}

void gw_zigbee_stop(void)
{
    if (!s.inited)
    {
        return;
    }
    s.running = false;
    if (s.tid)
    {
        pthread_join(s.tid, NULL);
        s.tid = 0;
    }
    pthread_mutex_lock(&s.lock);
    if (s.fd >= 0)
    {
        close(s.fd);
        s.fd = -1;
    }
    pthread_mutex_unlock(&s.lock);
    s.inited = false;
    GW_LOGI("ZigBee 已停止（rx=%u tx=%u crc_err=%u io_err=%u）",
            s.rx, s.tx, s.crc_err, s.io_err);
}

void gw_zigbee_register(gw_zb_rx_cb_t cb, void *user)
{
    pthread_mutex_lock(&s.lock);
    s.cb = cb;
    s.user = user;
    pthread_mutex_unlock(&s.lock);
}

int gw_zigbee_send(uint32_t id, uint16_t device, const uint8_t *data, uint8_t len)
{
    uint8_t frame[GW_ZB_MAX_FRAME];
    int n;

    if (!s.inited || !s.enabled)
    {
        return -1;
    }

    n = gw_zb_frame_build(frame, sizeof(frame), id, device, 0, data, len);
    if (n <= 0)
    {
        return -1;
    }

    if (gw_simbus_active())
    {
        /* 虚拟总线：帧已按真实格式编好（含 CRC），交给桥转发 */
        pthread_mutex_lock(&s.lock);
        s.tx++;
        pthread_mutex_unlock(&s.lock);
        return gw_simbus_emit_zb_frame(frame, n);
    }

    pthread_mutex_lock(&s.tx_lock);
    pthread_mutex_lock(&s.lock);
    int fd = s.fd;
    pthread_mutex_unlock(&s.lock);

    int ret = (fd >= 0) ? zb_raw_write(fd, frame, (size_t)n, ZB_TX_TIMEOUT_MS) : -1;
    if (ret == 0)
    {
        pthread_mutex_lock(&s.lock);
        s.tx++;
        pthread_mutex_unlock(&s.lock);
    }
    pthread_mutex_unlock(&s.tx_lock);
    return ret;
}

void gw_zigbee_service(gw_model_t *m, uint64_t now_ms)
{
    if (!s.inited)
    {
        return;
    }

    if (gw_simbus_active())
    {
        gw_simbus_stats_t st;
        bool link;
        gw_simbus_stats(&st);
        link = st.connected && st.last_rx_age_s >= 0.0
               && st.last_rx_age_s < (double)s.cfg->zb_status_timeout_ms / 1000.0;
        gw_model_lock(m);
        m->sys.zb_serial_ok  = st.connected;
        m->sys.zb_link_ok    = link;
        m->sys.zb_rx         = (uint32_t)st.zb_rx;
        m->sys.zb_tx         = (uint32_t)st.zb_tx;
        m->sys.zb_crc_err    = 0;
        m->sys.zb_parse_err  = (uint32_t)st.bad_lines;
        m->sys.zb_io_err     = 0;
        gw_model_unlock(m);
        (void)now_ms;
        return;
    }

    pthread_mutex_lock(&s.lock);
    bool serial_ok = (s.fd >= 0);
    bool link_ok = serial_ok && s.last_rx_ms != 0 &&
                   (now_ms - s.last_rx_ms) < (uint64_t)s.cfg->zb_status_timeout_ms;
    uint32_t rx = s.rx, tx = s.tx, crc = s.crc_err, perr = s.parse_err, ioe = s.io_err;
    pthread_mutex_unlock(&s.lock);

    gw_model_lock(m);
    m->sys.zb_serial_ok = serial_ok;
    m->sys.zb_link_ok = link_ok;
    m->sys.zb_rx = rx;
    m->sys.zb_tx = tx;
    m->sys.zb_crc_err = crc;
    m->sys.zb_parse_err = perr;
    m->sys.zb_io_err = ioe;
    gw_model_unlock(m);
}

bool gw_zigbee_serial_ok(void)
{
    if (!s.inited)
    {
        return false;
    }
    if (gw_simbus_active())
    {
        gw_simbus_stats_t st;
        gw_simbus_stats(&st);
        return st.connected;            /* sim：桥连通即视为“串口可用” */
    }
    bool ok;
    pthread_mutex_lock(&s.lock);
    ok = (s.fd >= 0);
    pthread_mutex_unlock(&s.lock);
    return ok;
}

bool gw_zigbee_link_ok(void)
{    if (!s.inited || !s.cfg)
    {
        return false;
    }
    if (gw_simbus_active())
    {
        gw_simbus_stats_t st;
        gw_simbus_stats(&st);
        return st.connected && st.last_rx_age_s >= 0.0
               && st.last_rx_age_s < (double)s.cfg->zb_status_timeout_ms / 1000.0;
    }
    bool ok;
    pthread_mutex_lock(&s.lock);
    ok = s.fd >= 0 && s.last_rx_ms != 0 &&
         (gw_now_ms() - s.last_rx_ms) < (uint64_t)s.cfg->zb_status_timeout_ms;
    pthread_mutex_unlock(&s.lock);
    return ok;
}

/* ------------------------------------------------- 虚拟总线注入 */

int gw_zigbee_deliver(const uint8_t *bytes, size_t n)
{
    uint8_t buf[GW_ZB_MAX_FRAME * 2];
    size_t used;

    if (!s.inited || !bytes || n == 0 || n > sizeof(buf))
    {
        return -1;
    }
    memcpy(buf, bytes, n);
    used = n;
    /* 走真实解析器：帧头搜索、长度校验、CRC-16/MODBUS 全部执行 */
    zb_dispatch(buf, &used);
    return 0;
}
