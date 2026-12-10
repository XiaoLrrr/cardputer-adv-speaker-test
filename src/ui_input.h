#pragma once
#include <stdint.h>
#include "config.h"

// ============================================================================
//  输入 (TCA8418 键盘 + G0 侧键 + 串口命令) 与 LCD 界面绘制
// ============================================================================

void ui_init();
bool ui_kbd_ok();

// 轮询键盘 (无按键返回 0)
char ui_kbd_poll();

// 轮询侧边 G0 按钮: 0=无事件, 1=短按, 2=长按(>=2s)
int  ui_btn_poll();

// 轮询串口命令: 支持单字符命令 ('T','G','R','B','S','W','1'..'8','P','M','D')
// 以及行协议 "@LABEL=<name>\n" 设置下一次测试的样品目录名
char ui_serial_poll();

// 通用 LCD 辅助绘制
void ui_head(const char* title, const char* right_tag = nullptr);
void ui_hints(const char* l1, const char* l2);
void ui_home(bool audio_ok, bool sd_ok, bool ref_loaded, BurnSignalMode burn_mode);

// 在指定矩形区域内绘制 16 点频响曲线 (支持绿线=原厂 REF, 黄/红线=替代料 DUT 叠加)
void ui_draw_fr_plot(int x, int y, int w, int h,
                     const float* dut_f0, const float* ref_f0, bool dut_ok);

const char* ui_burn_mode_name(BurnSignalMode m);
