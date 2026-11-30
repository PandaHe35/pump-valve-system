/*************************************************************************************
 * gw_util.c —— 时间、日志、字符串工具
 *************************************************************************************/
#include "gw_common.h"

#include <stdarg.h>
#include <time.h>
#include <unistd.h>
#include <errno.h>
#include <pthread.h>

/* ------------------------------------------------------------------ 时间 */

uint64_t gw_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

double gw_now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

void gw_sleep_ms(unsigned ms)
{
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000U);
    ts.tv_nsec = (long)(ms % 1000U) * 1000000L;
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR)
    {
        /* 被信号打断则继续睡完剩余时间 */
    }
}

/* ------------------------------------------------------------ 质量码 */

const char *gw_quality_name(gw_quality_t q)
{
    switch (q)
    {
    case GW_Q_GOOD:         return "good";
    case GW_Q_INVALID:      return "invalid";
    case GW_Q_OUT_OF_RANGE: return "out_of_range";
    case GW_Q_STALE:        return "stale";
    case GW_Q_DISCONNECTED: return "disconnected";
    default:                return "invalid";
    }
}

/* ------------------------------------------------------------ 状态名 */

const char *gw_vfd_state_name(int st)
{
    switch (st)
    {
    case GW_VFD_IDLE:      return "idle";
    case GW_VFD_HANDSHAKE: return "handshake";
    case GW_VFD_READY:     return "ready";
    case GW_VFD_STARTING:  return "starting";
    case GW_VFD_RUNNING:   return "running";
    case GW_VFD_STOPPING:  return "stopping";
    case GW_VFD_FAULT:     return "fault";
    default:               return "unknown";
    }
}

const char *gw_valve_state_name(int st)
{
    switch (st)
    {
    case GW_VALVE_OFF:    return "off";
    case GW_VALVE_ONLINE: return "online";
    case GW_VALVE_STALE:  return "stale";
    case GW_VALVE_FAULT:  return "fault";
    default:              return "unknown";
    }
}

/* -------------------------------------------------------------- 日志 */

static int        s_log_level  = GW_LOG_INFO;
static int        s_log_target = 1;
static FILE      *s_log_fp     = NULL;
static pthread_mutex_t s_log_lock = PTHREAD_MUTEX_INITIALIZER;

static const char *level_name(int lv)
{
    switch (lv)
    {
    case GW_LOG_DEBUG: return "DEBUG";
    case GW_LOG_INFO:  return "INFO ";
    case GW_LOG_WARN:  return "WARN ";
    case GW_LOG_ERROR: return "ERROR";
    case GW_LOG_FATAL: return "FATAL";
    default:           return "?????";
    }
}

void gw_log_open(int level, int target, const char *path)
{
    pthread_mutex_lock(&s_log_lock);
    s_log_level  = level;
    s_log_target = target;
    if (s_log_fp)
    {
        fclose(s_log_fp);
        s_log_fp = NULL;
    }
    if ((target & 2) && path && path[0])
    {
        s_log_fp = fopen(path, "a");
        if (!s_log_fp)
        {
            fprintf(stderr, "日志文件打开失败: %s\n", path);
        }
    }
    pthread_mutex_unlock(&s_log_lock);
}

void gw_log_close(void)
{
    pthread_mutex_lock(&s_log_lock);
    if (s_log_fp)
    {
        fclose(s_log_fp);
        s_log_fp = NULL;
    }
    pthread_mutex_unlock(&s_log_lock);
}

void gw_log_write(int level, const char *file, int line, const char *fmt, ...)
{
    if (level < s_log_level || level == GW_LOG_OFF)
    {
        return;
    }

    char msg[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tmv;
    localtime_r(&ts.tv_sec, &tmv);

    char head[64];
    snprintf(head, sizeof(head), "[%04d-%02d-%02d %02d:%02d:%02d.%03ld]",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec, ts.tv_nsec / 1000000L);

    /* 只保留源文件名，日志更紧凑 */
    const char *base = file ? strrchr(file, '/') : NULL;
    base = base ? base + 1 : file;

    pthread_mutex_lock(&s_log_lock);
    if (s_log_target & 1)
    {
        fprintf(stdout, "%s [%s] %s (%s:%d)\n", head, level_name(level), msg, base, line);
        fflush(stdout);
    }
    if (s_log_fp)
    {
        fprintf(s_log_fp, "%s [%s] %s (%s:%d)\n", head, level_name(level), msg, base, line);
        fflush(s_log_fp);
    }
    pthread_mutex_unlock(&s_log_lock);
}

/* -------------------------------------------------------------- 杂项 */

void gw_strcpy(char *dst, size_t cap, const char *src)
{
    if (!dst || cap == 0)
    {
        return;
    }
    if (!src)
    {
        dst[0] = '\0';
        return;
    }
    size_t n = strlen(src);
    if (n >= cap)
    {
        n = cap - 1;
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}
