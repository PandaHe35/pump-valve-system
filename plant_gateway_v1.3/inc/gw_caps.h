/*************************************************************************************
 * gw_caps.h —— 整份 capabilities 标定文件（[capabilities] capabilities_file）
 *
 * 背景：终端的 ControlModel 完全依赖 /plant/capabilities 里的参数。网关若自己
 * 拼一份（哪怕只缺几项），终端就会拿默认值算，闭环出现静差、甚至误报警。
 *
 * 约定：capabilities_file 指向“物理层 /plant/capabilities 的导出”，网关**原样**
 * 回给终端，不做任何增删改。这样不论前面挂的是仿真层还是实机，终端拿到的参数
 * 都等于现场标定，网关只做搬运。
 *
 * 同时这份文件里的 pipes 也会喂给 gw_pipes（供 /plant/state.pipe_segments 使用）。
 *************************************************************************************/
#ifndef GW_CAPS_H
#define GW_CAPS_H

#include <stdbool.h>
#include <stddef.h>

/* 读取并校验；path 为空表示不用外部文件。返回 0 成功，-1 失败（已打日志）。 */
int  gw_caps_load(const char *path);
void gw_caps_reset(void);

bool gw_caps_loaded(void);

/* 返回文件原文（NUL 结尾）与长度；未加载时返回 NULL。 */
const char *gw_caps_raw(size_t *len);

#endif /* GW_CAPS_H */
