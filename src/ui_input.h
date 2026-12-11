#pragma once
#include <stdint.h>
#include "config.h"

// ============================================================================
//  输入 (TCA8418 键盘 + G0 侧键 + 串口命令) 与 LCD 测试播放界面
// ============================================================================

void ui_init();
bool ui_kbd_ok();

// 轮询键盘 (无按键返回 0)
char ui_kbd_poll();

// 轮询侧边 G0 按钮: 0=无事件, 1=短按, 2=长按(>=2s)
int  ui_btn_poll();

// 轮询串口命令: 单字符 ('T','1'..'8','+','-','W','S') 或 "@PING\n"
char ui_serial_poll();

const char* ui_sig_name(QcSignalMode m);
const char* ui_sig_short(QcSignalMode m);
const char* ui_sig_desc(QcSignalMode m);
int16_t     ui_sig_amp(QcSignalMode m);

// 界面绘制
void ui_home(bool audio_ok, QcSignalMode sig);
void ui_home_refresh_power();
void ui_step_screen(bool is_auto, int step_idx, bool playing, QcSignalMode sig, uint8_t dac_reg);
void ui_ladder_done(QcSignalMode sig);
