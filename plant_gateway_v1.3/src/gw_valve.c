/*************************************************************************************
 * gw_valve.c —— 四阀 ZigBee 协议实现（替代 v1.0 的 CAN 阀门协议）
 *
 * 与 190905 LTQ_CommZB.c 的对应关系：
 *   LTQ_val_init()   → gw_valve_init()
 *   LTQ_CON_send()   → valve_send_connect()
 *   LTQ_CTL_send()   → valve_send_ctl()
 *   LTQ_CTLREQ_rec() → gw_valve_on_frame()
 *   LTQ_lun_ctl()    → gw_valve_tick()（改为固定节拍轮询，避免广播碰撞）
 *************************************************************************************/
#include "gw_valve.h"
#include "gw_zigbee.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>

#define VALVE_NUM 4

static const gw_pt_t  k_valve_pt[VALVE_NUM]  = { GW_PT_VIN, GW_PT_VOUT, GW_PT_VQ, GW_PT_VP };
static const gw_cmd_t k_valve_cmd[VALVE_NUM] = { GW_CMD_VIN, GW_CMD_VOUT, GW_CMD_VQ, GW_CMD_VP };
static const char *k_valve_name[VALVE_NUM]   = { "进口阀", "出口阀", "流量阀", "压力阀" };

typedef struct
{
    bool     enabled;
    int      addr;              /* ZigBee 短地址 */
    int      id;                /* 应用层设备 ID */
    bool     bound;             /* 已收到连接应答 */

    bool     sp_valid;          /* 有可下发的保持值 */
    double   sp;
    uint64_t last_sp_ms;        /* 处理过的指令时间戳，防止重复下发 */

    double   fb;
    uint16_t status;
    int      ai1;
    int      ai2;
    bool     have_status;
    bool     pos_invalid;       /* 状态帧阀位超出 0~100%（v1.3 修正 B1） */
    uint64_t t_rx;
    uint64_t t_tx;
    uint64_t t_bind_tx;
    uint32_t rx;
    uint32_t tx;
    uint32_t bind_tx;
    uint32_t timeout_cnt;
    bool     logged_first;
} valve_t;

static struct
{
    bool               inited;
    gw_model_t        *model;
    const gw_config_t *cfg;
    pthread_mutex_t    lock;
    valve_t            v[VALVE_NUM];
    uint64_t           t_last_slot;
    int                rr;
    uint64_t           t_last_save;
    bool               save_pending;
} s;

/* ------------------------------------------------------------ 保持值持久化 */

static void valve_state_load(const gw_config_t *cfg)
{
    if (!cfg->valve_state_file[0])
    {
        return;
    }

    FILE *fp = fopen(cfg->valve_state_file, "r");
    if (!fp)
    {
        GW_LOGI("阀门保持值文件 %s 不存在：首次上电，等待上位机下发后再轮询",
                cfg->valve_state_file);
        return;
    }

    char line[128];
    while (fgets(line, sizeof(line), fp))
    {
        if (line[0] == '#' || line[0] == '\n')
        {
            continue;
        }
        int idx = -1, id = 0;
        double pct = 0.0;
        if (sscanf(line, "%d %i %lf", &idx, &id, &pct) == 3 &&
            idx >= 0 && idx < VALVE_NUM &&
            id == s.v[idx].id && pct >= 0.0 && pct <= 100.0)
        {
            s.v[idx].sp = pct;
            s.v[idx].sp_valid = true;
            GW_LOGI("%s 恢复保持值 %.1f%%", k_valve_name[idx], pct);
        }
    }
    fclose(fp);
}

static void valve_state_save(const gw_config_t *cfg)
{
    if (!cfg->valve_state_file[0])
    {
        return;
    }

    char tmp[GW_CFG_STR + 8];
    snprintf(tmp, sizeof(tmp), "%s.tmp", cfg->valve_state_file);

    FILE *fp = fopen(tmp, "w");
    if (!fp)
    {
        GW_LOGW("阀门保持值写入 %s 失败：%s", tmp, strerror(errno));
        return;
    }
    fprintf(fp, "# plant_gateway v1.1 valve hold: index id position_pct\n");
    for (int i = 0; i < VALVE_NUM; i++)
    {
        if (s.v[i].enabled && s.v[i].sp_valid)
        {
            fprintf(fp, "%d 0x%02X %.1f\n", i, s.v[i].id, s.v[i].sp);
        }
    }
    fclose(fp);
    if (rename(tmp, cfg->valve_state_file) != 0)
    {
        GW_LOGW("阀门保持值 rename 失败：%s", strerror(errno));
        remove(tmp);
    }
}

/* ------------------------------------------------------------ 发帧 */

static void valve_send_connect(valve_t *v)
{
    uint8_t d[1];
    int idx = (int)(v - s.v);

    v->t_bind_tx = gw_now_ms();     /* 无论成败都限速，串口未就绪时不要每 50ms 重试 */
    gw_zb_build_connect(d, (uint8_t)v->id);
    if (gw_zigbee_send(GW_ZB_ID_CON, GW_ZB_UNIT_ID, d, sizeof(d)) == 0)
    {
        v->bind_tx++;
        if (v->bind_tx == 1 || (v->bind_tx % 15) == 0)
        {
            GW_LOGI("%s 发起 ZigBee 连接（addr=0x%04X id=0x%02X，第 %u 次）",
                    k_valve_name[idx], v->addr, v->id, v->bind_tx);
        }
    }
}

static bool valve_send_ctl(valve_t *v)
{
    uint8_t d[6];
    int32_t pos = (int32_t)lround(v->sp * 10.0);
    if (pos < 0)
    {
        pos = 0;
    }
    if (pos > 1000)
    {
        pos = 1000;
    }
    gw_zb_build_ctl(d, pos, (uint16_t)v->id);
    if (gw_zigbee_send(GW_ZB_ID_CTL, (uint16_t)v->id, d, sizeof(d)) == 0)
    {
        v->tx++;
        v->t_tx = gw_now_ms();
        return true;
    }
    return false;
}

/* ------------------------------------------------------------ 收帧 */

static int valve_index_by_id(uint16_t id)
{
    int i;
    for (i = 0; i < VALVE_NUM; i++)
    {
        if (s.v[i].enabled && s.v[i].id == (int)id)
        {
            return i;
        }
    }
    return -1;
}

static void valve_apply_status(int idx, const uint8_t *data, int len)
{
    gw_zb_status_t st;
    if (gw_zb_parse_status(data, len, &st) != 0)
    {
        GW_LOGW("%s 状态帧长度不足（%d）", k_valve_name[idx], len);
        return;
    }

    valve_t *v = &s.v[idx];
    bool pos_bad = (st.position_tenth < 0 || st.position_tenth > 1000);

    pthread_mutex_lock(&s.lock);
    v->status       = st.status;
    v->fb           = st.position_tenth / 10.0;
    v->ai1          = st.ai1;
    v->ai2          = st.ai2;
    v->pos_invalid  = pos_bad;
    v->have_status  = true;
    v->t_rx         = gw_now_ms();
    v->rx++;
    bool first = !v->logged_first;
    v->logged_first = true;
    pthread_mutex_unlock(&s.lock);

    if (pos_bad)
    {
        /* 阀位范围 0~1000（0.1%）；越界说明状态帧字段异常，不能当有效开度上报 */
        GW_LOGW("%s 阀位反馈超量程：%d（0.1%%），将标 out_of_range",
                k_valve_name[idx], st.position_tenth);
    }

    if (first)
    {
        GW_LOGI("%s 首次状态：开度=%.1f%% 状态位=0x%04X AI1=%d AI2=%d",
                k_valve_name[idx], st.position_tenth / 10.0, st.status, st.ai1, st.ai2);
    }
}

static void gw_valve_on_frame(const gw_zb_frame_t *f, void *user)
{
    (void)user;
    if (!s.inited || !f || !f->data)
    {
        return;
    }

    int idx = valve_index_by_id(f->device);
    if (idx < 0)
    {
        return;
    }
    valve_t *v = &s.v[idx];

    if (f->id == GW_ZB_ID_CTL_REQ)
    {
        valve_apply_status(idx, f->data, f->len);
        return;
    }

    if (f->id == GW_ZB_ID_CON_REQ)
    {
        pthread_mutex_lock(&s.lock);
        v->bound = true;
        pthread_mutex_unlock(&s.lock);
        GW_LOGI("%s ZigBee 连接成功（id=0x%02X）", k_valve_name[idx], v->id);

        /* 机会主义：若阀门固件在连接应答里也带了 8 字节状态，直接采纳，
         * 这样首次上电不必先下发控制帧就能看到开度。190905 未使用该字段，
         * 没有也不影响。 */
        if (f->len >= 8)
        {
            valve_apply_status(idx, f->data, f->len);
        }
    }
}

/* ------------------------------------------------------------ 初始化 */

int gw_valve_init(gw_model_t *m, const gw_config_t *cfg)
{
    memset(&s, 0, sizeof(s));
    pthread_mutex_init(&s.lock, NULL);
    s.model = m;
    s.cfg = cfg;
    s.inited = true;

    for (int i = 0; i < VALVE_NUM; i++)
    {
        valve_t *v = &s.v[i];
        v->enabled = cfg->valve_enable[i] != 0;
        v->addr = cfg->valve_addr[i];
        v->id = cfg->valve_id[i];
        if (!v->enabled)
        {
            continue;
        }
        GW_LOGI("%s 绑定 ZigBee addr=0x%04X 设备ID=0x%02X", k_valve_name[i], v->addr, v->id);
    }

    valve_state_load(cfg);
    gw_zigbee_register(gw_valve_on_frame, NULL);

    s.t_last_slot = 0;
    s.rr = 0;
    s.t_last_save = 0;
    return 0;
}

void gw_valve_shutdown(void)
{
    if (!s.inited || !s.cfg)
    {
        return;
    }
    pthread_mutex_lock(&s.lock);
    if (s.save_pending)
    {
        valve_state_save(s.cfg);
        s.save_pending = false;
    }
    pthread_mutex_unlock(&s.lock);
}

/* ------------------------------------------------------------ 周期 */

void gw_valve_tick(gw_model_t *m, const gw_config_t *cfg, uint64_t now_ms)
{
    if (!s.inited)
    {
        return;
    }

    /* 1) 取最新指令（模型锁只在这里短暂持有） */
    double   sp[VALVE_NUM];
    uint64_t sp_ms[VALVE_NUM];
    gw_model_lock(m);
    for (int i = 0; i < VALVE_NUM; i++)
    {
        sp[i] = m->sp[k_valve_cmd[i]];
        sp_ms[i] = m->sp_ms[k_valve_cmd[i]];
    }
    gw_model_unlock(m);

    int  send_now = -1;
    bool hold_changed = false;

    /* 相邻帧间隔：slot_ms 是防碰撞下限；poll_ms/4 是每阀目标周期。
     * 两者取大，默认 125 ms → 每阀约 500 ms 一轮。 */
    uint32_t slot_ms = (uint32_t)cfg->zb_slot_ms;
    uint32_t per_valve_ms = (uint32_t)cfg->zb_poll_ms / VALVE_NUM;
    if (per_valve_ms > slot_ms)
    {
        slot_ms = per_valve_ms;
    }

    pthread_mutex_lock(&s.lock);

    /* 2) 连接绑定 + 新指令识别 */
    for (int i = 0; i < VALVE_NUM; i++)
    {
        valve_t *v = &s.v[i];
        if (!v->enabled)
        {
            continue;
        }

        if (!v->bound &&
            (v->t_bind_tx == 0 || now_ms - v->t_bind_tx >= (uint64_t)cfg->zb_connect_retry_ms))
        {
            valve_send_connect(v);
        }

        if (sp_ms[i] != 0 && sp_ms[i] != v->last_sp_ms)
        {
            v->last_sp_ms = sp_ms[i];
            if (fabs(sp[i] - v->sp) > 1e-6 || !v->sp_valid)
            {
                v->sp = sp[i];
                v->sp_valid = true;
                hold_changed = true;
            }
            if (v->bound && send_now < 0)
            {
                send_now = i;
            }
        }
    }

    /* 3) 新指令优先立即下发；否则按 slot 轮询 */
    if (send_now >= 0)
    {
        if (valve_send_ctl(&s.v[send_now]))
        {
            s.t_last_slot = now_ms;
            s.rr = (send_now + 1) % VALVE_NUM;
        }
    }
    else if (now_ms - s.t_last_slot >= (uint64_t)slot_ms)
    {
        for (int k = 0; k < VALVE_NUM; k++)
        {
            int i = (s.rr + k) % VALVE_NUM;
            valve_t *v = &s.v[i];
            if (!v->enabled || !v->bound || !v->sp_valid)
            {
                continue;
            }
            if (valve_send_ctl(v))
            {
                s.rr = (i + 1) % VALVE_NUM;
                s.t_last_slot = now_ms;
            }
            break;
        }
    }

    if (hold_changed)
    {
        s.save_pending = true;
    }
    if (s.save_pending && now_ms - s.t_last_save >= 1000)
    {
        s.save_pending = false;
        s.t_last_save = now_ms;
        valve_state_save(cfg);
    }

    pthread_mutex_unlock(&s.lock);

    /* 4) 快照后回写模型（避免与接收线程并发读结构体） */
    bool     en[VALVE_NUM], bd[VALVE_NUM], hv[VALVE_NUM], pbad[VALVE_NUM];
    int      ad[VALVE_NUM], ai1[VALVE_NUM], ai2[VALVE_NUM];
    double   spv[VALVE_NUM], fbv[VALVE_NUM];
    uint16_t st[VALVE_NUM];
    uint32_t rx[VALVE_NUM], tx[VALVE_NUM], tocnt[VALVE_NUM];
    uint64_t trx[VALVE_NUM];

    pthread_mutex_lock(&s.lock);
    for (int i = 0; i < VALVE_NUM; i++)
    {
        valve_t *v = &s.v[i];
        en[i] = v->enabled;
        bd[i] = v->bound;
        hv[i] = v->have_status;
        pbad[i] = v->pos_invalid;
        ad[i] = v->addr;
        ai1[i] = v->ai1;
        ai2[i] = v->ai2;
        spv[i] = v->sp;
        fbv[i] = v->fb;
        st[i] = v->status;
        rx[i] = v->rx;
        tx[i] = v->tx;
        trx[i] = v->t_rx;
        tocnt[i] = v->timeout_cnt;
    }
    pthread_mutex_unlock(&s.lock);

    for (int i = 0; i < VALVE_NUM; i++)
    {
        bool fresh = hv[i] && (now_ms - trx[i]) < (uint64_t)cfg->zb_status_timeout_ms;
        bool fault = (st[i] & GW_ZB_ST_FAULT_MASK) != 0;
        int  state = !en[i] ? GW_VALVE_OFF
                    : fault ? GW_VALVE_FAULT
                    : fresh ? GW_VALVE_ONLINE : GW_VALVE_STALE;

        gw_model_lock(m);
        m->sys.valve[i].state       = state;
        m->sys.valve[i].addr        = ad[i];
        m->sys.valve[i].bound       = bd[i];
        m->sys.valve[i].sp_pct      = spv[i];
        m->sys.valve[i].fb_pct      = fbv[i];
        m->sys.valve[i].status_bits = st[i];
        m->sys.valve[i].rx          = rx[i];
        m->sys.valve[i].tx          = tx[i];

        if (fresh)
        {
            if (fault)
            {
                gw_model_mark(m, k_valve_pt[i], fbv[i], GW_Q_OUT_OF_RANGE,
                              "阀门自报故障");
            }
            else if (pbad[i])
            {
                gw_model_mark(m, k_valve_pt[i], fbv[i], GW_Q_OUT_OF_RANGE,
                              "阀位反馈超量程");
            }
            else
            {
                gw_model_mark(m, k_valve_pt[i], fbv[i], GW_Q_GOOD, "");
            }
        }
        else
        {
            gw_model_mark_quality(m, k_valve_pt[i], GW_Q_DISCONNECTED,
                                  en[i] ? "阀门状态帧超时" : "阀门未启用");
        }

        if (i == 2 || i == 3)
        {
            gw_pt_t dppt = (i == 2) ? GW_PT_DPQ : GW_PT_DPP;
            if (fresh)
            {
                double dp = (double)(ai1[i] - ai2[i]);
                double dpmax = gw_pts[dppt].maximum;
                if (dp < 0)
                {
                    dp = 0;
                }
                if (dp > dpmax)
                {
                    /* 状态帧 AI1-AI2 异常偏大：不能当有效压差上报（v1.3 修正 B2） */
                    gw_model_mark(m, dppt, dp, GW_Q_OUT_OF_RANGE, "压差超出量程");
                }
                else
                {
                    gw_model_mark(m, dppt, dp, GW_Q_GOOD, "");
                }
            }
            else
            {
                gw_model_mark_quality(m, dppt, GW_Q_DISCONNECTED, "阀门状态帧超时");
            }
        }
        gw_model_unlock(m);

        if (en[i] && hv[i] && !fresh)
        {
            pthread_mutex_lock(&s.lock);
            s.v[i].timeout_cnt++;
            tocnt[i] = s.v[i].timeout_cnt;
            pthread_mutex_unlock(&s.lock);
            if (tocnt[i] % 20 == 0)
            {
                GW_LOGW("%s 状态帧超时（%u 次，addr=0x%04X）",
                        k_valve_name[i], tocnt[i], ad[i]);
            }
        }
    }
}
