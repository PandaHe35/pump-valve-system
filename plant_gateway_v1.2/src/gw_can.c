/*************************************************************************************
 * gw_can.c —— 经典 CAN 通道：初始化、接收线程、发送、总线状态与恢复
 *
 * 说明：
 *   - CANMReceive() 是阻塞接口，因此每个通道一个接收线程；
 *   - 发送侧加锁，避免协议层多线程交叉写；
 *   - 退出时先置停止标志并向本通道补发一帧空帧唤醒阻塞的接收，再限时 join。
 *************************************************************************************/
#include "gw_can.h"
#include "gw_simbus.h"

#include <pthread.h>
#include <errno.h>

#define GW_RX_JOIN_TIMEOUT_MS 2000
#define GW_RX_MAX_ERRORS      20      /* 连续错误达到该值尝试复位通道 */

typedef struct
{
    bool           used;
    bool           opened;
    int            channel;
    pthread_t      tid;
    pthread_mutex_t tx_lock;
    volatile bool  running;
    gw_can_cb_t    cb;
    void          *user;
    uint32_t       rx;
    uint32_t       tx;
    uint32_t       err;
    uint64_t       last_rx_ms;
    uint32_t       consecutive_err;
} gw_can_bus_t;

static gw_can_bus_t s_bus[GW_CAN_CHANNELS];
static gw_model_t  *s_model = NULL;
static int          s_device_opened = 0;
static int          s_baud_kbps = 500;

/* ------------------------------------------------------------ 工具 */

static bool channel_used(const gw_config_t *cfg, int ch)
{
    if (ch < 0 || ch >= GW_CAN_CHANNELS)
    {
        return false;
    }
    /* v1.1：经典 CAN 只承载泵（变频器）；四阀已改走 ZigBee */
    return (ch == cfg->ch_pump);
}

static int channel_init(int ch)
{
    struct CanmParam param;
    memset(&param, 0, sizeof(param));
    param.baudRate = (uint32_t)s_baud_kbps * 1000U;

    int ret = CANMReset((uint8_t)ch);
    if (ret < 0)
    {
        GW_LOGW("CAN%d 复位返回 %d（继续尝试初始化）", ch, ret);
    }
    ret = CANMInit((uint8_t)ch, param);
    if (ret < 0)
    {
        GW_LOGE("CAN%d 初始化失败（%d），波特率 %d kbps", ch, ret, s_baud_kbps);
        return -1;
    }
    GW_LOGI("CAN%d 初始化完成，%d kbps，扩展数据帧", ch, s_baud_kbps);
    return 0;
}

/* 限时回收线程；超时则 detach，避免退出流程被阻塞接口卡死 */
static void join_with_timeout(pthread_t tid, int timeout_ms)
{
    int waited = 0;
    while (waited < timeout_ms)
    {
        if (pthread_tryjoin_np(tid, NULL) == 0)
        {
            return;
        }
        gw_sleep_ms(20);
        waited += 20;
    }
    GW_LOGW("接收线程回收超时，转为 detach");
    pthread_detach(tid);
}

/* ------------------------------------------------------------ 接收 */

static void *rx_thread(void *arg)
{
    gw_can_bus_t *bus = (gw_can_bus_t *)arg;
    struct CanmMsg msg;

    GW_LOGD("CAN%d 接收线程启动", bus->channel);

    while (bus->running)
    {
        memset(&msg, 0, sizeof(msg));
        int ret = CANMReceive((uint8_t)bus->channel, &msg);
        if (ret < 0)
        {
            if (!bus->running)
            {
                break;
            }
            bus->err++;
            bus->consecutive_err++;
            if ((bus->err % 50) == 1)
            {
                GW_LOGW("CAN%d 接收错误 %d（累计 %u）", bus->channel, ret, bus->err);
            }
            if (bus->consecutive_err >= GW_RX_MAX_ERRORS)
            {
                GW_LOGW("CAN%d 连续错误 %u 次，尝试复位通道", bus->channel, bus->consecutive_err);
                channel_init(bus->channel);
                bus->consecutive_err = 0;
            }
            gw_sleep_ms(20);
            continue;
        }

        bus->consecutive_err = 0;
        bus->rx++;
        bus->last_rx_ms = gw_now_ms();

        if (bus->cb)
        {
            bus->cb(bus->channel, &msg, bus->user);
        }
    }

    GW_LOGD("CAN%d 接收线程退出", bus->channel);
    return NULL;
}

/* ------------------------------------------------------------ 打开 */

int gw_can_open(const gw_config_t *cfg)
{
    int ch;

    s_baud_kbps = cfg->baud_kbps;

    /* 虚拟总线模式：不打开 /dev/pcie_can*，只把通道标记为“已启用” */
    if (gw_simbus_active())
    {
        for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
        {
            if (channel_used(cfg, ch))
            {
                s_bus[ch].used     = true;
                s_bus[ch].opened   = true;
                s_bus[ch].channel  = ch;
            }
        }
        GW_LOGI("泵 CAN 走虚拟总线（backend.mode=sim），未打开真实设备");
        return 0;
    }

    /* 经典 CAN 走 IET_ECU 设备组；与内部 CAN-FD 的 BladeDaemon 使用不同设备节点 */
    int ret = CANMOpen(IET_ECU);
    if (ret < 0)
    {
        GW_LOGE("CANMOpen 失败（%d）：检查 /dev/pcie_can* 与 libpcie_mcdev 是否就绪", ret);
        return -1;
    }
    s_device_opened = 1;
    GW_LOGI("CAN 设备已打开（模块类型 IET_ECU）");

    for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
    {
        gw_can_bus_t *b = &s_bus[ch];
        memset(b, 0, sizeof(*b));
        pthread_mutex_init(&b->tx_lock, NULL);

        if (!channel_used(cfg, ch))
        {
            continue;
        }
        if (channel_init(ch) == 0)
        {
            b->used = true;
            b->opened = true;
            b->channel = ch;
        }
    }
    return 0;
}

int gw_can_register(int ch, gw_can_cb_t cb, void *user)
{
    if (ch < 0 || ch >= GW_CAN_CHANNELS || !s_bus[ch].opened)
    {
        return -1;
    }
    s_bus[ch].cb = cb;
    s_bus[ch].user = user;
    return 0;
}

int gw_can_start(gw_model_t *m, const gw_config_t *cfg)
{
    int ch;
    s_model = m;

    for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
    {
        gw_can_bus_t *b = &s_bus[ch];
        if (!b->opened)
        {
            continue;
        }
        /* 虚拟总线：gw_can_open 只把通道标记为 opened，并没有真实设备可读。
         * rx_thread 直接调 CANMReceive，在 sim 模式下绝不能起，
         * 否则会对真实 CAN 控制器反复触发 CANMReceive/CANMReset/CANMInit。 */
        if (gw_simbus_active())
        {
            continue;
        }
        b->running = true;
        if (pthread_create(&b->tid, NULL, rx_thread, b) != 0)
        {
            GW_LOGE("CAN%d 接收线程创建失败", ch);
            b->running = false;
            continue;
        }
        GW_LOGI("CAN%d 接收线程已启动", ch);
    }

    gw_model_lock(m);
    for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
    {
        m->sys.bus[ch].online = s_bus[ch].opened;
    }
    gw_model_unlock(m);

    (void)cfg;
    return 0;
}

void gw_can_stop(void)
{
    int ch;
    for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
    {
        gw_can_bus_t *b = &s_bus[ch];
        if (!b->opened || !b->running)
        {
            continue;
        }
        b->running = false;
        /* 虚拟总线：没有接收线程在阻塞，也不得向真实总线补唤醒帧 */
        if (gw_simbus_active())
        {
            continue;
        }
        /* 补一帧唤醒阻塞中的 CANMReceive（与 BSPTest 的做法一致） */
        struct CanmMsg wake;
        memset(&wake, 0, sizeof(wake));
        wake.ID = 0x7FF;
        wake.IDE = 0;
        wake.RTR = 0;
        wake.len = 0;
        CANMSend((uint8_t)ch, wake);
    }

    for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
    {
        gw_can_bus_t *b = &s_bus[ch];
        if (b->opened && b->tid)
        {
            join_with_timeout(b->tid, GW_RX_JOIN_TIMEOUT_MS);
            b->tid = 0;
        }
    }

    if (s_device_opened)
    {
        CANMClose();
        s_device_opened = 0;
        GW_LOGI("CAN 设备已关闭");
    }
}

/* ------------------------------------------------------------ 发送 */

int gw_can_send(int ch, uint32_t id, const uint8_t *data, int len)
{
    if (ch < 0 || ch >= GW_CAN_CHANNELS)
    {
        return -1;
    }
    if (len < 0 || len > 8 || (len > 0 && !data))
    {
        return -1;
    }
    /* 虚拟总线：把真实组好的帧交给 simbus，由桥转发给仿真物理层 */
    if (gw_simbus_active())
    {
        s_bus[ch].tx++;
        return gw_simbus_emit_can(id, data, len);
    }
    if (!s_bus[ch].opened)
    {
        return -1;
    }

    struct CanmMsg msg;
    memset(&msg, 0, sizeof(msg));
    msg.ID = id;
    msg.IDE = 1;            /* 协议全部为 29 位扩展帧 */
    msg.RTR = 0;
    msg.len = (uint8_t)len;
    if (len > 0)
    {
        memcpy(msg.data, data, (size_t)len);
    }

    gw_can_bus_t *b = &s_bus[ch];
    pthread_mutex_lock(&b->tx_lock);
    int ret = CANMSend((uint8_t)ch, msg);
    pthread_mutex_unlock(&b->tx_lock);

    if (ret < 0)
    {
        b->err++;
        if ((b->err % 20) == 1)
        {
            GW_LOGW("CAN%d 发送失败（%d），ID=0x%08X", ch, ret, id);
        }
        return -1;
    }
    b->tx++;
    return 0;
}

/* ------------------------------------------------------------ 状态 */

void gw_can_service(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms)
{
    int ch;
    (void)cfg;

    /* 虚拟总线模式：不读真实 CAN 状态，用桥的连通性与计数 */
    if (gw_simbus_active())
    {
        gw_simbus_stats_t st;
        gw_simbus_stats(&st);
        for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
        {
            if (!s_bus[ch].used)
            {
                continue;
            }
            gw_model_lock(m);
            m->sys.bus[ch].online = st.connected;
            m->sys.bus[ch].rx = (uint32_t)st.can_rx;
            m->sys.bus[ch].tx = (uint32_t)st.can_tx;
            m->sys.bus[ch].err = 0;
            gw_model_unlock(m);
        }
        (void)now_ms;
        return;
    }

    for (ch = 0; ch < GW_CAN_CHANNELS; ch++)
    {
        gw_can_bus_t *b = &s_bus[ch];
        if (!b->opened)
        {
            continue;
        }

        struct CanmStatus st;
        memset(&st, 0, sizeof(st));
        int ret = CANMGetStatus((uint8_t)ch, &st);
        bool online = (ret >= 0) && (st.busOff == 0);

        if (ret >= 0 && st.busOff)
        {
            GW_LOGW("CAN%d 处于 bus-off，复位并重新初始化", ch);
            channel_init(ch);
            online = false;
        }

        gw_model_lock(m);
        m->sys.bus[ch].online = online;
        m->sys.bus[ch].rx = b->rx;
        m->sys.bus[ch].tx = b->tx;
        m->sys.bus[ch].err = b->err;
        gw_model_unlock(m);
    }
    (void)now_ms;
}

/* ------------------------------------------------- 虚拟总线注入 */

int gw_can_deliver(int ch, const struct CanmMsg *msg)
{
    gw_can_bus_t *bus;

    if (ch < 0 || ch >= GW_CAN_CHANNELS || !msg)
    {
        return -1;
    }
    bus = &s_bus[ch];
    if (!bus->cb)
    {
        return -2;                  /* 协议层还没注册回调（vfd 未初始化） */
    }
    bus->rx++;
    bus->last_rx_ms = gw_now_ms();
    bus->cb(ch, msg, bus->user);
    return 0;
}

bool gw_can_channel_is_open(int ch)
{    if (ch < 0 || ch >= GW_CAN_CHANNELS)
    {
        return false;
    }
    return s_bus[ch].opened;
}
