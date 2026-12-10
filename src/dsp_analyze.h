#pragma once
#include <stdint.h>
#include "config.h"

// ============================================================================
//  声学 DSP 分析模块:
//    - 去直流偏置 + RMS / Peak / Clip 检测
//    - 频率自适应瞬态 Pop 检测 (250 Hz ~ 8 kHz 全频适用, 零高频误报)
//    - Hann 窗 Goertzel 精确提取基波 f0 / 谐波 H2~H5 (THD%) / 高阶残差 H6~H15 (Rub & Buzz)
//    - 粉噪分块能量突跳检测
// ============================================================================

struct ToneAnalysis {
  float rms_dbfs  = -999.0f; // 宽带去直流 RMS (dBFS)
  float f0_dbfs   = -999.0f; // 基波精确电平 (dBFS, 抗环境低频噪声)
  float thd_pct   = 0.0f;    // 2~5 次谐波总失真 (%)
  float thdn_db   = 0.0f;    // 总失真+噪声 (dB rel. f0)
  float rb_db     = -99.0f;  // Rub & Buzz: 6~15 次高阶谐波合成相对基波 (dB)
  float dc_offset = 0.0f;    // 直流偏移 (LSB)
  int   peak      = 0;       // 去直流前绝对最大样点
  int   clip      = 0;       // 连续 >= CLIP_RUN 满量程削顶段数
  int   pop       = 0;       // 瞬态爆音/不连续跳变次数
  bool  valid     = false;   // 回采是否成功
};

struct NoiseAnalysis {
  float rms_dbfs  = -999.0f;
  float dc_offset = 0.0f;
  int   peak      = 0;
  int   clip      = 0;
  int   pop       = 0;       // 25 ms 块能量相对中位数超 POP_BLOCK_DB 的突发次数
  bool  valid     = false;
};

// 分析单频正弦回采信号 (freq_hz 为激励频率)
ToneAnalysis dsp_analyze_tone(const int16_t* x, uint32_t n, float freq_hz);

// 分析宽带/粉噪或静音底噪信号 (check_bursts=true 时检测 25 ms 分块突跳)
NoiseAnalysis dsp_analyze_noise(const int16_t* x, uint32_t n, bool check_bursts);

// 判定单频点是否满足绝对声学健康门限
bool dsp_tone_is_bad(const ToneAnalysis& a, float freq_hz, float noise_dbfs);
