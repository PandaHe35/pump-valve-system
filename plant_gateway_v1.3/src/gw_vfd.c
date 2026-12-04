/*************************************************************************************
 * gw_vfd.c —— 变频器协议状态机
 *************************************************************************************/
#include "gw_vfd.h"
#include "gw_can.h"

#include <math.h>
#include <pthread.h>

#define VFD_SET_TIMEOUT_MS     2000      /* SET → SETREQ 等待 */
#define VFD_SET_RETRY          3         /* 快速重试次数 */
#define VFD_SET_SLOW_RETRY_MS  10000     /* 之后慢重试间隔 */
#define VFD_START_TIMEOUT_MS   15000     /* START 后等待转速建立 */
#define VFD_STOP_TIMEOUT_MS    20000     /* STOP 后等待停机 */
#define VFD_RUN_RPM_THRESHOLD  50.0      /* 判定“在转”的转速门限 */

static struct
{
    bool               inited;
    gw_model_t        *model;
    const gw_config_t *cfg;
    pthread_mutex_t    lock;

    int      state;
    int      ch;                /* 泵所在 CAN 通道 */

    double   target_rpm;
    double   last_cmd_rpm;
    uint64_t last_cmd_ms;

    uint64_t t_set_ms;
    uint64_t t_start_ms;
    uint64_t t_stop_ms;
    int      set_retry;
    bool     pending_start;

    /* 回读缓存 */
    int      rpm;
    int      freq_hz;
    double   volt;
    double   amp;
    double   kw;
    bool     data_valid;
    uint64_t t_data_ms;
    uint32_t fault_bits;
    int      igbt_c;
    int      bus_v;
    bool     fault_active;
    uint64_t t_fault_ms;

    uint64_t t_last_ramp;
    uint64_t t_last_warn;
} s;

/* ------------------------------------------------------------ 发帧 */

static void vfd_send_set(double rpm, int t_bp)
{
    uint8_t d[8] = { 0 };
    int t;

    /* SET 帧：转速 i16、启动时间 u8；先夹到字段范围内，杜绝截断成错误报文 */
    if (!isfinite(rpm) || rpm < 0.0)
    {
        rpm = 0.0;
    }
    if (rpm > 32767.0)
    {
        rpm = 32767.0;
    }
    t = (t_bp > 0) ? t_bp : 15;
    if (t > 255)
    {
        t = 255;
    }
    int16_t v = (int16_t)lround(rpm);
    gw_set_i16le(&d[0], v);
    d[2] = (uint8_t)t;

    if (gw_can_send(s.ch, GW_VFD_ID_SET, d, 8) == 0)
    {
        GW_LOGI("变频器 SET 转速=%d rpm 启动时间=%d s", v, d[2]);
    }
}

static void vfd_send_start(void)
{
    uint8_t d[8] = { 0 };
    if (gw_can_send(s.ch, GW_VFD_ID_START, d, 8) == 0)
    {
        GW_LOGI("变频器 START");
    }
}

static void vfd_send_stop(void)
{
    uint8_t d[8] = { 0 };
    if (gw_can_send(s.ch, GW_VFD_ID_STOP, d, 8) == 0)
    {
        GW_LOGI("变频器 STOP");
    }
}

static void vfd_send_step(bool up)
{
    uint8_t d[8] = { 0 };
    d[0] = 1;   /* 1 Hz */
    gw_can_send(s.ch, up ? GW_VFD_ID_ADD : GW_VFD_ID_DEC, d, 8);
}

/* ------------------------------------------------------------ 接收 */

static void vfd_parse_data(const struct CanmMsg *msg)
{
    if (msg->len < 8)
    {
        return;
    }
    pthread_mutex_lock(&s.lock);
    s.rpm    = gw_get_i16le(&msg->data[0]);
    s.volt   = gw_get_i16le(&msg->data[2]) / 10.0;
    s.amp    = gw_get_i16le(&msg->data[4]) / 10.0;
    s.kw     = gw_get_i16le(&msg->data[6]) / 1000.0;
    s.data_valid = true;
    s.t_data_ms  = gw_now_ms();
    pthread_mutex_unlock(&s.lock);
}

static void vfd_parse_fault(const struct CanmMsg *msg)
{
    if (msg->len < 8)
    {
        return;
    }
    pthread_mutex_lock(&s.lock);
    s.fault_bits  = msg->data[0];
    s.igbt_c      = (int)msg->data[1] - 50;
    s.freq_hz     = gw_get_i16le(&msg->data[2]);
    s.bus_v       = gw_get_i16le(&msg->data[4]);
    s.fault_active = (s.fault_bits != 0);
    s.t_fault_ms  = gw_now_ms();
    pthread_mutex_unlock(&s.lock);

    if (s.fault_active)
    {
        GW_LOGE("变频器故障：bits=0x%02X IGBT=%d℃ 频率=%dHz 母线=%dV",
                msg->data[0], (int)msg->data[1] - 50,
                gw_get_i16le(&msg->data[2]), gw_get_i16le(&msg->data[4]));
    }
}

static void vfd_parse_setreq(const struct CanmMsg *msg)
{
    if (msg->len < 4)
    {
        return;
    }
    int16_t echo_rpm = gw_get_i16le(&msg->data[0]);
    uint8_t status   = msg->data[3];

    if (status != 0x55)
    {
        GW_LOGW("变频器 SETREQ 失败：状态=0x%02X 回显=%d rpm", status, echo_rpm);
        return;
    }

    bool do_start = false;
    pthread_mutex_lock(&s.lock);
    if (s.state == GW_VFD_HANDSHAKE)
    {
        GW_LOGI("变频器握手成功（回显 %d rpm / %d s）", echo_rpm, msg->data[2]);
        if (s.pending_start)
        {
            s.pending_start = false;
            do_start = true;
            s.state = GW_VFD_STARTING;
            s.t_start_ms = gw_now_ms();
        }
        else
        {
            s.state = GW_VFD_READY;
        }
    }
    pthread_mutex_unlock(&s.lock);

    if (do_start)
    {
        vfd_send_start();
    }
}

void gw_vfd_on_frame(int ch, const struct CanmMsg *msg, void *user)
{
    (void)user;
    if (!s.inited || ch != s.ch)
    {
        return;
    }

    switch (msg->ID)
    {
    case GW_VFD_ID_DATA:   vfd_parse_data(msg);   break;
    case GW_VFD_ID_FAULT:  vfd_parse_fault(msg);  break;
    case GW_VFD_ID_SETREQ: vfd_parse_setreq(msg); break;
    default:
        GW_LOGD("变频器通道收到未定义 ID 0x%08X", msg->ID);
        break;
    }
}

/* ------------------------------------------------------------ 初始化 */

int gw_vfd_init(gw_model_t *m, const gw_config_t *cfg)
{
    memset(&s, 0, sizeof(s));
    pthread_mutex_init(&s.lock, NULL);
    s.model = m;
    s.cfg   = cfg;
    s.ch    = cfg->ch_pump;
    s.state = GW_VFD_IDLE;
    s.inited = true;

    if (!gw_can_channel_is_open(s.ch))
    {
        GW_LOGE("泵通道 can%d 未打开，变频器服务不可用", s.ch);
        s.state = GW_VFD_FAULT;
        return -1;
    }

    gw_can_register(s.ch, gw_vfd_on_frame, NULL);

    /* 上电先握手：SET(启动转速, 启动时间) */
    s.state = GW_VFD_HANDSHAKE;
    s.t_set_ms = gw_now_ms();
    s.set_retry = 0;
    vfd_send_set((double)cfg->start_speed_rpm, cfg->start_time_s);
    return 0;
}

/* ------------------------------------------------------------ 周期 */

void gw_vfd_tick(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms)
{
    if (!s.inited)
    {
        return;
    }

    /* 1) 取最新指令 */
    gw_model_lock(m);
    double sp = m->sp[GW_CMD_SPEED];
    uint64_t sp_ms = m->sp_ms[GW_CMD_SPEED];
    gw_model_unlock(m);

    pthread_mutex_lock(&s.lock);
    bool new_cmd = (sp_ms != 0 && sp_ms != s.last_cmd_ms);
    if (new_cmd)
    {
        s.last_cmd_ms = sp_ms;
        s.last_cmd_rpm = sp;
    }
    int state = s.state;
    double rpm = (double)s.rpm;
    uint32_t fault_bits = s.fault_bits;
    int igbt_c = s.igbt_c;
    int bus_v = s.bus_v;
    bool data_fresh = s.data_valid &&
                      (now_ms - s.t_data_ms) < (uint64_t)cfg->vfd_data_timeout_ms;
    pthread_mutex_unlock(&s.lock);

    /* 2) 新指令处理 */
    if (new_cmd)
    {
        if (cfg->zero_means_stop && sp <= 0.5)
        {
            if (state == GW_VFD_RUNNING || state == GW_VFD_STARTING)
            {
                vfd_send_stop();
                pthread_mutex_lock(&s.lock);
                s.state = GW_VFD_STOPPING;
                s.t_stop_ms = now_ms;
                pthread_mutex_unlock(&s.lock);
            }
        }
        else
        {
            pthread_mutex_lock(&s.lock);
            s.target_rpm = sp;
            pthread_mutex_unlock(&s.lock);

            if (state != GW_VFD_RUNNING && state != GW_VFD_STARTING && state != GW_VFD_STOPPING)
            {
                /* 停机状态下改转速：重新 SET 后再 START，保证变频器按目标转速启动 */
                vfd_send_set(sp, cfg->start_time_s);
                pthread_mutex_lock(&s.lock);
                s.state = GW_VFD_HANDSHAKE;
                s.pending_start = true;
                s.t_set_ms = now_ms;
                s.set_retry = 0;
                pthread_mutex_unlock(&s.lock);
                state = GW_VFD_HANDSHAKE;
            }
        }
    }

    /* 3) 状态机 */
    switch (state)
    {
    case GW_VFD_HANDSHAKE:
        if (now_ms - s.t_set_ms > VFD_SET_TIMEOUT_MS)
        {
            if (s.set_retry < VFD_SET_RETRY)
            {
                s.set_retry++;
                s.t_set_ms = now_ms;
                GW_LOGW("变频器未回应 SETREQ，第 %d 次重试", s.set_retry);
                vfd_send_set(s.target_rpm > 1.0 ? s.target_rpm : cfg->start_speed_rpm,
                             cfg->start_time_s);
            }
            else if (now_ms - s.t_set_ms > VFD_SET_SLOW_RETRY_MS)
            {
                s.t_set_ms = now_ms;
                if (now_ms - s.t_last_warn > 5000)
                {
                    s.t_last_warn = now_ms;
                    GW_LOGW("变频器通讯仍未建立（CAN%d，ID 0x%08X）", s.ch, GW_VFD_ID_SET);
                }
                vfd_send_set(s.target_rpm > 1.0 ? s.target_rpm : cfg->start_speed_rpm,
                             cfg->start_time_s);
            }
        }
        break;

    case GW_VFD_STARTING:
        if (rpm > VFD_RUN_RPM_THRESHOLD)
        {
            pthread_mutex_lock(&s.lock);
            s.state = GW_VFD_RUNNING;
            pthread_mutex_unlock(&s.lock);
            GW_LOGI("泵已启动，转速 %d rpm", (int)rpm);
        }
        else if (now_ms - s.t_start_ms > VFD_START_TIMEOUT_MS)
        {
            pthread_mutex_lock(&s.lock);
            s.state = GW_VFD_RUNNING;   /* 不再等待，按运行态处理 */
            pthread_mutex_unlock(&s.lock);
            GW_LOGW("START 后 %d ms 未建立转速，按运行态继续", VFD_START_TIMEOUT_MS);
        }
        break;

    case GW_VFD_RUNNING:
    {
        if (now_ms - s.t_last_ramp >= (uint64_t)cfg->ramp_step_ms)
        {
            s.t_last_ramp = now_ms;
            double err = s.target_rpm - rpm;
            if (data_fresh && fabs(err) > (double)cfg->speed_deadband_rpm)
            {
                vfd_send_step(err > 0);
            }
        }
        break;
    }

    case GW_VFD_STOPPING:
        if (rpm < 30.0)
        {
            pthread_mutex_lock(&s.lock);
            s.state = GW_VFD_READY;
            pthread_mutex_unlock(&s.lock);
            GW_LOGI("泵已停机");
        }
        else if (now_ms - s.t_stop_ms > VFD_STOP_TIMEOUT_MS)
        {
            GW_LOGE("停机超时（%d rpm），请检查变频器/负载", (int)rpm);
            pthread_mutex_lock(&s.lock);
            s.t_stop_ms = now_ms;
            pthread_mutex_unlock(&s.lock);
        }
        break;

    case GW_VFD_FAULT:
    default:
        break;
    }

    /* 4) 回写模型 */
    gw_model_lock(m);

    m->sys.vfd_state = s.state;
    m->sys.vfd_target_rpm = s.target_rpm;
    m->sys.vfd_fault_bits = fault_bits;
    m->sys.vfd_igbt_c = igbt_c;
    m->sys.vfd_bus_v = bus_v;

    if (data_fresh)
    {
        gw_model_mark(m, GW_PT_SPEED, rpm, GW_Q_GOOD, "");
        gw_model_mark(m, GW_PT_VOLT, s.volt, GW_Q_GOOD, "");
        gw_model_mark(m, GW_PT_CURR, s.amp, GW_Q_GOOD, "");
        gw_model_mark(m, GW_PT_POWER, s.kw, GW_Q_GOOD, "");
        gw_model_mark(m, GW_PT_FREQ, rpm / (double)cfg->rpm_per_hz, GW_Q_GOOD, "由转速换算");
        gw_model_mark_bool(m, GW_PT_RUN_FB, rpm > VFD_RUN_RPM_THRESHOLD, GW_Q_GOOD, "");
    }
    else
    {
        gw_model_mark_quality(m, GW_PT_SPEED, GW_Q_DISCONNECTED, "变频器数据超时");
        gw_model_mark_quality(m, GW_PT_VOLT, GW_Q_DISCONNECTED, "变频器数据超时");
        gw_model_mark_quality(m, GW_PT_CURR, GW_Q_DISCONNECTED, "变频器数据超时");
        gw_model_mark_quality(m, GW_PT_POWER, GW_Q_DISCONNECTED, "变频器数据超时");
        gw_model_mark_quality(m, GW_PT_FREQ, GW_Q_DISCONNECTED, "变频器数据超时");
        gw_model_mark_quality(m, GW_PT_RUN_FB, GW_Q_DISCONNECTED, "变频器数据超时");
    }

    gw_model_mark_bool(m, GW_PT_VFD_FAULT, s.fault_active, GW_Q_GOOD,
                      s.fault_active ? "变频器自报故障" : "");

    gw_model_unlock(m);

    if (!data_fresh && now_ms - s.t_last_warn > 5000 &&
        (state == GW_VFD_RUNNING || state == GW_VFD_STARTING))
    {
        s.t_last_warn = now_ms;
        GW_LOGW("变频器数据超时（> %d ms），转速反馈不可信", cfg->vfd_data_timeout_ms);
    }
}

void gw_vfd_shutdown(gw_model_t *m, const gw_config_t *cfg)
{
    (void)m;
    (void)cfg;
    if (!s.inited)
    {
        return;
    }
    /* 网关退出属于通讯中断，按“保持最后给定”策略不下发停机；
     * 若现场要求断连即停，把下面两行改为 vfd_send_stop()。
     */
    GW_LOGI("网关退出：变频器保持最后给定（策略见 README 安全约定）");
}
