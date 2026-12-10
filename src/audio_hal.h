#pragma once
#include <stdint.h>
#include "config.h"

// ============================================================================
//  音频硬件抽象层: ES8311 + 单主控全双工 I2S + 线程安全信号发生与回采
// ============================================================================

struct EsRegCheck {
  int     mismatch_count;
  uint8_t pga_reg;
  uint8_t adc_vol_reg;
  uint8_t dac_vol_reg;
};

// 初始化 ES8311 与 I2S 全双工任务
bool audio_begin();

// 校验 ES8311 静态配置寄存器 (自动排除动态 DAC 音量 0x32 与复位寄存器 0x00)
EsRegCheck audio_check_es8311();

// 设置 DAC 音量 (dB, 相对 0xBF = 0 dB, 0.5 dB 步进)
void audio_set_volume_db(float db);
float audio_get_volume_db();

// 生成无缝循环带限粉噪 (300 Hz ~ 6 kHz, 峰值因数压缩至 ~6 dB, 边缘交叉淡化零咔嗒)
// 返回实际数字 RMS (dBFS)
float audio_gen_bandlimited_pink(int16_t* buf, uint32_t n, int16_t target_peak);

// 获取公用粉噪缓冲与采集缓冲 (避免重复占用 SRAM)
int16_t* audio_pink_buf();
int16_t* audio_cap_buf();

// 播放控制 (全部经临界区保护, 无双核数据竞争)
void audio_play_tone(float hz, int16_t amp);
void audio_play_sweep(float f_start_hz, float f_end_hz, float period_sec, int16_t amp);
void audio_play_buffer(const int16_t* buf, uint32_t len);
void audio_play_silence();

// 同步回采指定样点数到 dst (带临界区同步与超时保护)
bool audio_capture(int16_t* dst, uint32_t samples, uint32_t timeout_ms);
