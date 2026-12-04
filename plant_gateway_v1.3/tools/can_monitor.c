/*************************************************************************************
 * can_monitor.c —— 只读 CAN 总线监视工具（现场点表核对用）
 *
 * v1.1：经典 CAN 只承载泵（变频器）；四阀已改走 ZigBee，不在 CAN 上。
 *
 * 不发送任何业务帧，只监听并打印，便于：
 *   1) 确认 can0 上变频器是否真的在回帧；
 *   2) 核对 ID 与字节序是否与 190905 的 CONVT_Comm.c 一致；
 *   3) 确认波特率与接线是否正确（收不到帧时先查这里）。
 *
 * 用法：
 *   ./can_monitor -c 0 -b 500 -t 30
 *     -c 通道列表   -b 波特率(kbps)   -t 运行秒数(0=一直跑)
 *************************************************************************************/
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "gw_common.h"
#include "ietCanLib.h"

#define MON_MAX_CH 8

static volatile sig_atomic_t g_stop = 0;
static int g_baud_kbps = 500;

static void on_sig(int s)
{
    (void)s;
    g_stop = 1;
}

static void *rx(void *arg)
{
    int ch = (int)(intptr_t)arg;
    struct CanmMsg msg;
    unsigned long n = 0;

    while (!g_stop)
    {
        memset(&msg, 0, sizeof(msg));
        if (CANMReceive((uint8_t)ch, &msg) < 0)
        {
            usleep(50000);
            continue;
        }
        n++;
        printf("[can%d] #%lu ID=0x%08X %s len=%d  data=", ch, n, msg.ID,
               msg.IDE ? "EXT" : "STD", msg.len);
        for (int i = 0; i < msg.len && i < 8; i++)
        {
            printf("%02X ", msg.data[i]);
        }
        /* v1.0 遗留解码：若现场还有 CAN 阀门可继续用；v1.1 正常不会出现 */
        if (msg.ID == 0x00350100u && msg.len >= 8)
        {
            printf(" | [v1.0 CAN 阀] 状态=0x%04X 开度=%.1f%% AI1=%d AI2=%d",
                   (unsigned)(msg.data[0] | (msg.data[1] << 8)),
                   (double)(int16_t)(msg.data[2] | (msg.data[3] << 8)) / 10.0,
                   (int)(int16_t)(msg.data[4] | (msg.data[5] << 8)),
                   (int)(int16_t)(msg.data[6] | (msg.data[7] << 8)));
        }
        else if (msg.ID == 0x10040100u && msg.len >= 8)
        {
            printf(" | 转速=%d rpm 电压=%.1fV 电流=%.1fA 功率=%.2fkW",
                   (int)(int16_t)(msg.data[0] | (msg.data[1] << 8)),
                   (double)(int16_t)(msg.data[2] | (msg.data[3] << 8)) / 10.0,
                   (double)(int16_t)(msg.data[4] | (msg.data[5] << 8)) / 10.0,
                   (double)(int16_t)(msg.data[6] | (msg.data[7] << 8)) / 1000.0);
        }
        printf("\n");
        fflush(stdout);
    }
    return NULL;
}

int main(int argc, char *argv[])
{
    int channels[MON_MAX_CH];
    int nch = 0;
    int seconds = 0;
    int opt;

    while ((opt = getopt(argc, argv, "c:b:t:h")) != -1)
    {
        switch (opt)
        {
        case 'c':
        {
            char *p = optarg;
            while (*p && nch < MON_MAX_CH)
            {
                char *end = NULL;
                long v = strtol(p, &end, 0);
                if (end == p)
                {
                    break;
                }
                channels[nch++] = (int)v;
                p = *end ? end + 1 : end;
            }
            break;
        }
        case 'b': g_baud_kbps = atoi(optarg); break;
        case 't': seconds = atoi(optarg); break;
        default:
            printf("用法: %s -c 0,1,2,3,4 [-b 500] [-t 秒]\n", argv[0]);
            return 1;
        }
    }
    if (nch == 0)
    {
        printf("至少指定一个通道，例如 -c 0,1,2,3,4\n");
        return 1;
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    if (CANMOpen(IET_ECU) < 0)
    {
        printf("CANMOpen 失败：检查 /dev/pcie_can* 与驱动\n");
        return 1;
    }

    struct CanmParam param;
    memset(&param, 0, sizeof(param));
    param.baudRate = (uint32_t)g_baud_kbps * 1000U;

    for (int i = 0; i < nch; i++)
    {
        CANMReset((uint8_t)channels[i]);
        if (CANMInit((uint8_t)channels[i], param) < 0)
        {
            printf("can%d 初始化失败\n", channels[i]);
            continue;
        }
        printf("can%d 已打开，%d kbps\n", channels[i], g_baud_kbps);
    }

    pthread_t tid[MON_MAX_CH];
    for (int i = 0; i < nch; i++)
    {
        pthread_create(&tid[i], NULL, rx, (void *)(intptr_t)channels[i]);
    }

    int waited = 0;
    while (!g_stop && (seconds == 0 || waited < seconds * 10))
    {
        usleep(100000);
        waited++;
    }

    g_stop = 1;
    for (int i = 0; i < nch; i++)
    {
        struct CanmMsg wake;
        memset(&wake, 0, sizeof(wake));
        CANMSend((uint8_t)channels[i], wake);
    }
    for (int i = 0; i < nch; i++)
    {
        pthread_join(tid[i], NULL);
    }
    CANMClose();
    printf("监视结束\n");
    return 0;
}
