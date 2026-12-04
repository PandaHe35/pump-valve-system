/*************************************************************************************
 * gw_pipes.h —— 终端控制模型用的管段数据（[capabilities] pipes_file）
 *
 * 为什么需要：/plant/capabilities 里的 pipes 会被终端 ControlModel 直接用来
 * 反算「给定转速 ↔ 流量/压力」。内置的理想管段（无元件、无高差）在真机管路有
 * 摩擦损失时会把流量算高，进而造成稳态偏差与误报警。现场用 pipes_file 指向
 * 一份与物理层一致的管段 JSON（可直接用 /plant/capabilities 的导出）即可对齐。
 *
 * 文件格式（多余的键会被忽略）：
 *   { "pipes": [ { "id": "...", "label": "...", "from_node": "...",
 *                  "to_node": "...", "height_m": 0.0,
 *                  "components": [
 *                      {"type":"pipe","length_m":1.0,"diameter_m":0.207,
 *                       "roughness_m":4.5e-5,"height_m":0.0},
 *                      {"type":"elbow","count":1,"k":0.3,"diameter_m":0.125}
 *                  ] }, ... ] }
 *************************************************************************************/
#ifndef GW_PIPES_H
#define GW_PIPES_H

#include <stdbool.h>

#define GW_PIPES_MAX        16
#define GW_PIPE_COMPS_MAX   6

/* 元件类型 */
#define GW_PIPE_COMP_PIPE   0
#define GW_PIPE_COMP_ELBOW  1

typedef struct
{
    int    kind;            /* GW_PIPE_COMP_* */
    double length_m;        /* pipe */
    double diameter_m;
    double roughness_m;     /* pipe */
    double height_m;        /* pipe */
    int    count;           /* elbow */
    double k;               /* elbow 局部阻力系数 */
} gw_pipe_comp_t;

typedef struct
{
    char   id[32];
    char   label[96];
    char   from[32];
    char   to[32];
    double height_m;
    int    ncomp;
    gw_pipe_comp_t comp[GW_PIPE_COMPS_MAX];
} gw_pipe_t;

/* 读取并解析；path 为空表示“不用外部文件”并清空。返回 0 成功，-1 失败（已打日志）。 */
int  gw_pipes_load(const char *path);

/* 清空（回到内置管段） */
void gw_pipes_reset(void);

bool gw_pipes_loaded(void);
int  gw_pipes_count(void);
const gw_pipe_t *gw_pipes_at(int index);

#endif /* GW_PIPES_H */
