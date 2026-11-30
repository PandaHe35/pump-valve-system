/*************************************************************************************
 * gw_common.h —— 公共基础：版本号、时间、日志、质量码
 *
 * 目标平台：RK3588（aarch64）/ Linux，BladeDaemon 提供内部 CAN-FD 总线服务。
 *************************************************************************************/
#ifndef GW_COMMON_H
#define GW_COMMON_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GW_VERSION          "1.2.0"
/* 北向契约版本：字段与 1.0 完全一致，终端 contracts.py 仍按 1.0 校验。
 * 四阀传输层从 CAN 改为 ZigBee，不影响北向协议版本。 */
#define GW_PROTO_VERSION    "1.0"

/* ------------------------------------------------------------------ 时间 */
/* 单调时钟毫秒，用于超时/看门狗；不受系统改时影响 */
uint64_t gw_now_ms(void);
/* 单调时钟秒（double），对外 time_s / sampled_at_s 使用 */
double   gw_now_s(void);
void     gw_sleep_ms(unsigned ms);

/* ------------------------------------------------------------ 质量码 */
typedef enum
{
    GW_Q_GOOD = 0,          /* 当前有效 */
    GW_Q_INVALID,           /* 传感器/信号无效（断线、超范围原始值） */
    GW_Q_OUT_OF_RANGE,      /* 超出仪表量程，保留原始值 */
    GW_Q_STALE,             /* 超过 stale_after，不参与控制 */
    GW_Q_DISCONNECTED       /* 通讯或设备断开 */
} gw_quality_t;

const char *gw_quality_name(gw_quality_t q);

/* 变频器服务状态（供 /plant/state 与日志使用） */
typedef enum
{
    GW_VFD_IDLE = 0,        /* 未握手 */
    GW_VFD_HANDSHAKE,       /* SET/SETREQ 握手中 */
    GW_VFD_READY,           /* 握手完成，可启停 */
    GW_VFD_STARTING,        /* 已发 START，等待转速建立 */
    GW_VFD_RUNNING,         /* 运行中 */
    GW_VFD_STOPPING,        /* 已发 STOP，等待停机 */
    GW_VFD_FAULT            /* 变频器故障或数据超时 */
} gw_vfd_state_t;

const char *gw_vfd_state_name(int st);

/* 阀门通道状态 */
typedef enum
{
    GW_VALVE_OFF = 0,       /* 未启用 */
    GW_VALVE_ONLINE,        /* 状态帧正常 */
    GW_VALVE_STALE,         /* 状态帧超时 */
    GW_VALVE_FAULT          /* 阀门自报故障位 */
} gw_valve_state_t;

const char *gw_valve_state_name(int st);

/* -------------------------------------------------------------- 日志 */
enum
{
    GW_LOG_OFF = 0,
    GW_LOG_DEBUG = 1,
    GW_LOG_INFO = 2,
    GW_LOG_WARN = 3,
    GW_LOG_ERROR = 4,
    GW_LOG_FATAL = 5
};

/* target: 1=console 2=file 3=both */
void gw_log_open(int level, int target, const char *path);
void gw_log_close(void);
void gw_log_write(int level, const char *file, int line, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));

#define GW_LOGD(...) gw_log_write(GW_LOG_DEBUG, __FILE__, __LINE__, __VA_ARGS__)
#define GW_LOGI(...) gw_log_write(GW_LOG_INFO,  __FILE__, __LINE__, __VA_ARGS__)
#define GW_LOGW(...) gw_log_write(GW_LOG_WARN,  __FILE__, __LINE__, __VA_ARGS__)
#define GW_LOGE(...) gw_log_write(GW_LOG_ERROR, __FILE__, __LINE__, __VA_ARGS__)

/* -------------------------------------------------------------- 杂项 */
/* 安全拷贝，保证 '\0' 结尾 */
void gw_strcpy(char *dst, size_t cap, const char *src);
/* 小端序读写 */
static inline int16_t gw_get_i16le(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline uint16_t gw_get_u16le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
static inline void gw_set_i16le(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFF);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFF);
}
static inline void gw_set_u16le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
}

#ifdef __cplusplus
}
#endif

#endif /* GW_COMMON_H */
