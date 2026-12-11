#pragma once
#include <stdint.h>
#include "config.h"

// ============================================================================
//  纯放音音频抽象层: ES8311 DAC + TX-only I2S + 10 ms 平滑淡入淡出 (零软件咔嗒)
// ============================================================================

// 初始化 ES8311 DAC 与 I2S TX 播放任务
bool audio_begin();

// 计算音量 dB 对应的精确 ES8311 0x32 寄存器值
uint8_t audio_vol_db_to_reg(int8_t db);

// 设置 DAC 音量 (建议先 audio_stop_and_wait() 确保输入静音后再切音量, 零换档爆音)
uint8_t audio_set_volume_db(int8_t db);
int8_t  audio_get_volume_db();

// 平滑淡入播放 (线程安全)
void audio_play_tone(float hz, int16_t amp);
void audio_play_sweep(float f_start_hz, float f_end_hz, float period_sec, int16_t amp);

// 平滑淡出至静音 (异步) / 平滑淡出并等待输出彻底归零 (用于换档前消爆音)
void audio_play_silence();
void audio_stop_and_wait();
