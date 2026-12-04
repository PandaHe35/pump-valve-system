/*************************************************************************************
 * main.c —— plant_gateway 入口：装配、线程编排、优雅退出
 *
 * 线程模型（全部为普通 pthread）：
 *   main        信号等待 / 周期状态日志
 *   http        监听线程 + 每连接一个 detach 线程
 *   io_thread   内部 CAN-FD 采集（默认 100 ms）
 *   svc_thread  变频器/阀门状态机（默认 50 ms），每秒做总线诊断
 *   rx_thread×N 每个 CAN 通道一个阻塞接收线程
 *************************************************************************************/
#include <getopt.h>
#include <signal.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "gw_common.h"
#include "gw_config.h"
#include "gw_model.h"
#include "gw_io.h"
#include "gw_can.h"
#include "gw_vfd.h"
#include "gw_valve.h"
#include "gw_zigbee.h"
#include "gw_simbus.h"
#include "gw_http.h"

#define GW_DEFAULT_CONF "/opt/plant_gateway/gateway.conf"

static volatile sig_atomic_t g_stop = 0;
static gw_config_t  g_cfg;
static gw_model_t   g_model;

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static void install_signals(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
}

/* ------------------------------------------------------- 采集线程 */

static void *io_thread(void *arg)
{
    const gw_config_t *cfg = (const gw_config_t *)arg;
    GW_LOGI("采集线程启动（周期 %d ms）", cfg->io_poll_ms);
    while (!g_stop)
    {
        gw_io_poll(&g_model, cfg);
        gw_sleep_ms((unsigned)cfg->io_poll_ms);
    }
    GW_LOGI("采集线程退出");
    return NULL;
}

/* ------------------------------------------------------- 服务线程 */

static void *svc_thread(void *arg)
{
    const gw_config_t *cfg = (const gw_config_t *)arg;
    uint64_t last_diag = 0;
    GW_LOGI("服务线程启动（周期 %d ms）", cfg->svc_cycle_ms);

    while (!g_stop)
    {
        uint64_t now = gw_now_ms();

        gw_vfd_tick(&g_model, cfg, now);
        gw_valve_tick(&g_model, cfg, now);
        gw_zigbee_service(&g_model, now);
        /* 派生流量（泵曲线反算）与趋势采样：与链路是否在线无关，始终推进 */
        gw_model_tick_derived(&g_model, cfg, now);

        if (now - last_diag >= 1000)
        {
            last_diag = now;
            gw_can_service(&g_model, cfg, now);
            gw_model_lock(&g_model);
            gw_model_apply_staleness(&g_model);
            gw_model_unlock(&g_model);
        }

        gw_sleep_ms((unsigned)cfg->svc_cycle_ms);
    }
    GW_LOGI("服务线程退出");
    return NULL;
}

/* ------------------------------------------------------- 状态日志 */

static void log_status(void)
{
    double rpm, pin, pout, oil, tw, vin, vout, vq, vp, flow;
    bool oil_present, oil_ok, flow_ok, blade_ready, shm_ok;
    int state;
    char oil_buf[24], flow_buf[24];

    gw_model_lock(&g_model);
    rpm = g_model.rd[GW_PT_SPEED].value;
    pin = g_model.rd[GW_PT_IN_P].value;
    pout = g_model.rd[GW_PT_OUT_P].value;
    oil = g_model.rd[GW_PT_OIL_P].value;
    oil_present = g_model.rd[GW_PT_OIL_P].present;
    oil_ok = g_model.rd[GW_PT_OIL_P].q == GW_Q_GOOD;
    flow = g_model.rd[GW_PT_FLOW].value;
    flow_ok = g_model.rd[GW_PT_FLOW].q == GW_Q_GOOD;
    tw = g_model.rd[GW_PT_WIND_T].value;
    vin = g_model.rd[GW_PT_VIN].value;
    vout = g_model.rd[GW_PT_VOUT].value;
    vq = g_model.rd[GW_PT_VQ].value;
    vp = g_model.rd[GW_PT_VP].value;
    state = g_model.sys.vfd_state;
    blade_ready = g_model.sys.blade_ready;
    shm_ok = g_model.sys.shm_ok;
    gw_model_unlock(&g_model);

    /* 油压本机未接线（aiw_oil_pressure=-1）时点不进 manifest，日志也不该装出读数 */
    if (!oil_present)
    {
        gw_strcpy(oil_buf, sizeof(oil_buf), "未接线");
    }
    else if (oil_ok)
    {
        snprintf(oil_buf, sizeof(oil_buf), "%.3f", oil);
    }
    else
    {
        gw_strcpy(oil_buf, sizeof(oil_buf), "--");
    }
    if (flow_ok)
    {
        snprintf(flow_buf, sizeof(flow_buf), "%.1f", flow);
    }
    else
    {
        gw_strcpy(flow_buf, sizeof(flow_buf), "--");
    }

    GW_LOGI("状态: %-9s 转速=%4.0frpm 进/出=%.3f/%.3fMPa 流量=%sm3/h 油压=%sMPa "
            "绕组=%.1f℃ 阀=%.1f/%.1f/%.1f/%.1f%% 内部=%s%s",
            gw_vfd_state_name(state), rpm, pin, pout, flow_buf, oil_buf, tw,
            vin, vout, vq, vp,
            shm_ok ? "shm-ok" : "shm-down",
            blade_ready ? "/blade-ready" : "/blade-wait");
}

/* ------------------------------------------------------------ main */

static void usage(const char *prog)
{
    printf("用法: %s [选项]\n", prog);
    printf("  -c <file>  配置文件，默认 %s\n", GW_DEFAULT_CONF);
    printf("  -m <mode>  南向后端，必须与配置文件一致：real | sim\n");
    printf("             （也可用环境变量 GW_BACKEND_MODE）\n");
    printf("  -p <port>  覆盖配置里的 http_port（同一主机并跑 sim/real 两套网关时用）\n");
    printf("  -d         调试模式（日志级别 DEBUG）\n");
    printf("  -t         只做配置检查后退出\n");
    printf("  -v         打印版本\n");
    printf("  -h         帮助\n");
}

/* 南向后端的双重确认。
 *
 * 为什么必须双源一致：
 *   配置文件写了 sim、命令行却跑 real（或反之），都会让操作员误判
 *   “现在驱动的是仿真还是真泵”。这里宁可拒绝启动，也不做任何默认推断。
 */
static int resolve_backend_mode(gw_config_t *cfg, const char *cli_mode)
{
    const char *env = getenv("GW_BACKEND_MODE");
    const char *arg = (cli_mode && cli_mode[0]) ? cli_mode
                    : (env && env[0] ? env : NULL);
    return gw_config_resolve_backend_mode(cfg, arg);
}

int main(int argc, char *argv[])
{
    const char *conf_path = GW_DEFAULT_CONF;
    const char *cli_mode = NULL;
    int cli_port = 0;
    int opt;
    bool debug = false;
    bool test_only = false;

    while ((opt = getopt(argc, argv, "c:m:p:dtvh")) != -1)
    {
        switch (opt)
        {
        case 'c': conf_path = optarg; break;
        case 'm': cli_mode = optarg; break;
        case 'p': cli_port = atoi(optarg); break;
        case 'd': debug = true; break;
        case 't': test_only = true; break;
        case 'v': printf("plant_gateway %s\n", GW_VERSION); return 0;
        case 'h': usage(argv[0]); return 0;
        default:  usage(argv[0]); return 1;
        }
    }
    if (cli_port != 0 && (cli_port < 1 || cli_port > 65535))
    {
        GW_LOGE("-p 端口非法：%d（1~65535）", cli_port);
        return 1;
    }

    printf("=========================================================\n");
    printf(" 海水泵阀系统 边缘终端通讯网关 plant_gateway %s\n", GW_VERSION);
    printf(" 内部总线: CAN-FD / BladeDaemon 共享内存（AI/PT100/DI）\n");
    printf(" 泵控制  : 经典 CAN 500 kbps（变频器 0x1804/0x1004）\n");
    printf(" 四阀控制: ZigBee 透传 115200（190905 协议 0x08010100）\n");
    printf("=========================================================\n");

    if (gw_config_load(&g_cfg, conf_path) != 0)
    {
        /* 文件缺失时用默认值继续，便于首次部署 */
        GW_LOGW("未读到配置文件，使用内置默认值");
    }
    if (debug)
    {
        g_cfg.log_level = GW_LOG_DEBUG;
    }
    /* -p 只覆盖监听端口；后端模式仍然只认 gateway.conf + -m（双重确认不受影响）。
     * 典型用途：本机同时起 -m sim 与 -m real 两套网关，供 HMI 切换对比。 */
    if (cli_port > 0 && cli_port != g_cfg.http_port)
    {
        printf(" HTTP 端口由命令行覆盖：%d -> %d\n", g_cfg.http_port, cli_port);
        g_cfg.http_port = cli_port;
    }
    gw_log_open(g_cfg.log_level, g_cfg.log_target, g_cfg.log_path);
    gw_config_dump(&g_cfg);

    if (gw_config_validate(&g_cfg) != 0)
    {
        GW_LOGE("配置校验失败，请修正后重试");
        return 1;
    }

    /* 南向后端双重确认：配置文件 + 命令行/环境变量，缺一或冲突都不启动。
     * -t 只做配置检查，不拦；但会明确提示。 */
    if (resolve_backend_mode(&g_cfg, cli_mode) != 0)
    {
        if (!test_only)
        {
            return 1;
        }
        GW_LOGW("（-t 模式）后端模式尚未双重确认，正式启动前必须指定 --mode");
    }

    if (test_only)
    {
        GW_LOGI("配置检查通过（-t 模式退出）");
        return 0;
    }

    install_signals();
    gw_model_init(&g_model, &g_cfg);

    printf("---------------------------------------------------------\n");
    if (strcmp(g_cfg.backend_mode, "sim") == 0)
    {
        printf(" 后端模式：sim —— 三条链路走虚拟总线，不驱动真实设备\n");
    }
    else
    {
        printf(" 后端模式：real —— 将驱动真实泵/阀，请确认现场允许远程控制\n");
    }
    printf("---------------------------------------------------------\n");

    /* 0) 南向后端：sim 模式启动虚拟总线（阶段1 仅初始化，阶段2 接管三条链路） */
    if (gw_simbus_init(&g_cfg) != 0)
    {
        GW_LOGE("虚拟总线初始化失败");
        return 1;
    }
    GW_LOGI("南向后端 mode=%s", g_cfg.backend_mode);
    if (gw_simbus_active() && gw_simbus_connect() != 0)
    {
        GW_LOGW("仿真桥连接线程启动失败，网关继续运行（会周期性重试）");
    }

    /* 1) 内部 CAN-FD：挂接共享内存（不阻塞等待模块就绪） */
    bool io_ok = false;
    if (gw_simbus_active())
    {
        io_ok = true;               /* 虚拟总线：不需要 BladeDaemon */
        GW_LOGI("内部 IO 走虚拟总线（AIW/DI 由仿真桥注入）");
    }
    else if (g_cfg.internal_enable)
    {
        io_ok = (gw_io_attach(&g_cfg) == 0);
        if (!io_ok)
        {
            GW_LOGW("内部总线不可用，IO 测点将报 disconnected，CAN 与 HTTP 照常运行");
        }
    }

    /* 2) 先起 HTTP：终端/上位机可以立刻看到健康状态 */
    if (gw_http_start(&g_model, g_cfg.http_bind, g_cfg.http_port) != 0)
    {
        GW_LOGE("HTTP 服务启动失败");
        return 1;
    }

    /* 3) 外部经典 CAN：只跑泵（变频器） */
    bool can_ok = false;
    if (g_cfg.can_enable)
    {
        if (gw_can_open(&g_cfg) == 0)
        {
            can_ok = true;
            gw_vfd_init(&g_model, &g_cfg);
            gw_can_start(&g_model, &g_cfg);
        }
        else
        {
            GW_LOGW("CAN 设备打开失败，泵侧将报 disconnected");
        }
    }

    /* 4) ZigBee 四阀主站（串口可能在启动后才插上，阀初始化不受影响） */
    bool zb_ok = (g_cfg.zb_enable && gw_zigbee_start(&g_model, &g_cfg) == 0);
    gw_valve_init(&g_model, &g_cfg);

    /* 5) 采集与服务线程：服务线程同时服务泵与阀，还要推进派生流量与趋势，
     *    因此无论链路是否在线都要启动。 */
    pthread_t tid_io = 0, tid_svc = 0;
    bool io_thread_ok = false, svc_thread_ok = false;
    if (io_ok)
    {
        io_thread_ok = (pthread_create(&tid_io, NULL, io_thread, &g_cfg) == 0);
    }
    svc_thread_ok = (pthread_create(&tid_svc, NULL, svc_thread, &g_cfg) == 0);

    GW_LOGI("网关就绪：HTTP=%s:%d 内部总线=%s 泵CAN=%s ZigBee=%s",
            g_cfg.http_bind, g_cfg.http_port, io_ok ? "on" : "off",
            can_ok ? "on" : "off", zb_ok ? "on" : "retry");

    /* 5) 主循环：每 5 秒打印一次运行状态 */
    uint64_t last_log = 0;
    while (!g_stop)
    {
        gw_sleep_ms(200);
        if (gw_now_ms() - last_log >= 5000)
        {
            last_log = gw_now_ms();
            log_status();
        }
    }

    /* 6) 有序退出 */
    GW_LOGI("收到退出信号，开始停止…");
    gw_http_stop();
    /* 先停服务线程，确保它不再访问 CAN/ZigBee，再关设备 */
    if (svc_thread_ok)
    {
        pthread_join(tid_svc, NULL);
    }
    gw_valve_shutdown();
    gw_zigbee_stop();
    gw_can_stop();
    if (io_thread_ok)
    {
        pthread_join(tid_io, NULL);
    }
    gw_vfd_shutdown(&g_model, &g_cfg);
    if (io_ok)
    {
        gw_io_detach();
    }
    gw_simbus_stop();
    GW_LOGI("网关已退出");
    gw_log_close();
    return 0;
}
