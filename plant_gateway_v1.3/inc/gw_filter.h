/*************************************************************************************
 * gw_filter.h —— 流量滤波：中值 + 一阶指数平均（EMA）+ 零死区
 *
 * 纯逻辑、无平台依赖，便于在开发机上用本机编译器直接跑单元测试。
 *
 * 处理顺序（推荐档 median_ema）：
 *   原始采样 → 中值(3/5 点，抑制单点尖峰) → EMA(τ，抑制白噪声) → 零死区归零
 *
 * 说明：
 *   - 断线/超量程判据仍由调用方用“瞬时值”判断，本模块只处理有效样本；
 *     调用方在判无效时应调用 gw_filter_reset()，避免断线恢复后把旧值平滑进来。
 *   - 死区与模式无关：deadband > 0 时始终生效（对 EMA/中值输出做近零归零）。
 *************************************************************************************/
#ifndef GW_FILTER_H
#define GW_FILTER_H

#ifdef __cplusplus
extern "C" {
#endif

#define GW_FILTER_MEDIAN_MAX 5

typedef enum
{
    GW_FILTER_NONE = 0,
    GW_FILTER_MEDIAN,
    GW_FILTER_EMA,
    GW_FILTER_MEDIAN_EMA
} gw_filter_mode_t;

typedef struct
{
    gw_filter_mode_t mode;
    int      window;        /* 中值窗口 3 或 5 */
    double   tau_ms;        /* EMA 时间常数；<=0 表示不做 EMA */
    double   deadband;      /* |y| <= deadband 归零；<=0 表示不启用 */

    /* 中值窗口状态 */
    double   ring[GW_FILTER_MEDIAN_MAX];
    int      ring_count;
    int      ring_pos;

    /* EMA 状态 */
    double   ema;
    int      ema_valid;
} gw_filter_t;

/* 按配置初始化；非法参数会被夹到安全值（window 3/5、tau>=0、deadband>=0） */
void gw_filter_init(gw_filter_t *f, gw_filter_mode_t mode, int window,
                    double tau_ms, double deadband);

/* 丢弃全部历史状态（断线/超量程/切换通道时调用） */
void gw_filter_reset(gw_filter_t *f);

/* 输入一个有效样本，dt_ms 为距上一次样本的毫秒数；返回滤波后的值（含死区归零） */
double gw_filter_apply(gw_filter_t *f, double x, double dt_ms);

const char      *gw_filter_mode_name(gw_filter_mode_t m);
/* 解析配置字符串；返回 -1 表示无法识别 */
int              gw_filter_mode_parse(const char *s);

#ifdef __cplusplus
}
#endif

#endif /* GW_FILTER_H */
