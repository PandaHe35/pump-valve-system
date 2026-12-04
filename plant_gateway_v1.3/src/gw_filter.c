/*************************************************************************************
 * gw_filter.c —— 流量滤波实现（中值 + EMA + 零死区）
 *************************************************************************************/
#include "gw_filter.h"

#include <math.h>
#include <string.h>

static double clampd(double v, double lo, double hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

void gw_filter_init(gw_filter_t *f, gw_filter_mode_t mode, int window,
                    double tau_ms, double deadband)
{
    if (!f)
    {
        return;
    }
    memset(f, 0, sizeof(*f));
    f->mode = mode;
    f->window = (window == 5) ? 5 : 3;
    f->tau_ms = (tau_ms > 0.0) ? clampd(tau_ms, 0.0, 60000.0) : 0.0;
    f->deadband = (deadband > 0.0) ? clampd(deadband, 0.0, 1.0e9) : 0.0;
    gw_filter_reset(f);
}

void gw_filter_reset(gw_filter_t *f)
{
    if (!f)
    {
        return;
    }
    f->ring_count = 0;
    f->ring_pos = 0;
    f->ema = 0.0;
    f->ema_valid = 0;
    memset(f->ring, 0, sizeof(f->ring));
}

/* 3/5 点中值：窗口内插入排序后取中间值（N<=5，成本可忽略） */
static double median_of(const gw_filter_t *f)
{
    double buf[GW_FILTER_MEDIAN_MAX];
    int n = f->ring_count;
    int i, j;

    for (i = 0; i < n; i++)
    {
        buf[i] = f->ring[i];
    }
    for (i = 1; i < n; i++)
    {
        double key = buf[i];
        j = i - 1;
        while (j >= 0 && buf[j] > key)
        {
            buf[j + 1] = buf[j];
            j--;
        }
        buf[j + 1] = key;
    }
    return buf[n / 2];
}

double gw_filter_apply(gw_filter_t *f, double x, double dt_ms)
{
    double y = x;

    if (!f)
    {
        return x;
    }

    /* 1) 中值：抑制单点尖峰 */
    if (f->mode == GW_FILTER_MEDIAN || f->mode == GW_FILTER_MEDIAN_EMA)
    {
        f->ring[f->ring_pos] = x;
        f->ring_pos = (f->ring_pos + 1) % f->window;
        if (f->ring_count < f->window)
        {
            f->ring_count++;
        }
        y = median_of(f);
    }

    /* 2) EMA：抑制残余白噪声；首个样本直接作为初值，避免从 0 慢慢爬 */
    if (f->mode == GW_FILTER_EMA || f->mode == GW_FILTER_MEDIAN_EMA)
    {
        if (f->tau_ms <= 0.0 || dt_ms <= 0.0)
        {
            /* τ 关闭或时间差无效：直通（中值结果或原始值） */
        }
        else if (!f->ema_valid)
        {
            f->ema = y;
            f->ema_valid = 1;
        }
        else
        {
            /* 一阶低通：α = 1 − exp(−dt/τ)，与采样周期无关，改 io_poll_ms 不影响 τ */
            double alpha = 1.0 - exp(-dt_ms / f->tau_ms);
            alpha = clampd(alpha, 0.0, 1.0);
            f->ema += alpha * (y - f->ema);
        }
        if (f->ema_valid)
        {
            y = f->ema;
        }
    }

    /* 3) 零死区：近零噪声归零，避免零流量时在 0 附近来回跳/偶发负值 */
    if (f->deadband > 0.0 && fabs(y) <= f->deadband)
    {
        y = 0.0;
    }

    return y;
}

const char *gw_filter_mode_name(gw_filter_mode_t m)
{
    switch (m)
    {
    case GW_FILTER_MEDIAN:     return "median";
    case GW_FILTER_EMA:        return "ema";
    case GW_FILTER_MEDIAN_EMA: return "median_ema";
    case GW_FILTER_NONE:
    default:                   return "none";
    }
}

int gw_filter_mode_parse(const char *s)
{
    if (!s || !s[0])
    {
        return GW_FILTER_NONE;
    }
    if (strcmp(s, "none") == 0)
    {
        return GW_FILTER_NONE;
    }
    if (strcmp(s, "median") == 0)
    {
        return GW_FILTER_MEDIAN;
    }
    if (strcmp(s, "ema") == 0)
    {
        return GW_FILTER_EMA;
    }
    if (strcmp(s, "median_ema") == 0)
    {
        return GW_FILTER_MEDIAN_EMA;
    }
    return -1;
}
