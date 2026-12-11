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

// 轮询串口命令: 单字符 ('B','S','W') 或 "@PING\n"
char ui_serial_poll();

const char* ui_burn_mode_name(BurnSignalMode m);
const char* ui_burn_mode_desc(BurnSignalMode m);

// 界面绘制
void ui_home(bool audio_ok, BurnSignalMode burn_mode);
void ui_home_refresh_power();
void ui_burn_screen(BurnSignalMode burn_mode, uint64_t elapsed_ms, uint64_t total_ms, bool redraw_frame);
void ui_burn_done(BurnSignalMode burn_mode, uint64_t elapsed_ms, bool completed);
