#pragma once
#include <stdint.h>
#include "config.h"

// ============================================================================
//  音频播放硬件抽象层: ES8311 + 单向 TX I2S + 线程安全老化信号发生器
// ============================================================================

// 初始化 ES8311 DAC 与 I2S TX 播放任务
bool audio_begin();

// 设置 DAC 音量 (dB, 相对 0xBF = 0 dB, 0.5 dB 步进)
void audio_set_volume_db(float db);

// 生成无缝循环带限粉噪 (300 Hz ~ 6 kHz, 峰值因数压缩至 ~6 dB, 边缘交叉淡化零咔嗒)
// 返回实际数字 RMS (dBFS)
float audio_gen_bandlimited_pink(int16_t* buf, uint32_t n, int16_t target_peak);

// 获取公用粉噪缓冲区
int16_t* audio_pink_buf();

// 播放控制 (全部经临界区保护, 无双核数据竞争)
void audio_play_tone(float hz, int16_t amp);
void audio_play_sweep(float f_start_hz, float f_end_hz, float period_sec, int16_t amp);
void audio_play_buffer(const int16_t* buf, uint32_t len);
void audio_play_silence();
