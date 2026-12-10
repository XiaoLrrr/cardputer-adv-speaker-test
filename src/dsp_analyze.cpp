#include "dsp_analyze.h"
#include <math.h>

// Hann 窗单频 Goertzel: 返回对应正弦波的峰值幅度 (LSB)
// 当 N * freq / SR 为整数时零频谱泄漏, Hann 窗进一步抑制非整数倍环境噪声
static double goertzel_hann_amp(const int16_t* x, uint32_t n, double dc, double freq_hz)
{
  const double omega  = 2.0 * M_PI * freq_hz / (double)SR;
  const double coeff  = 2.0 * cos(omega);
  const double cos_o  = cos(omega);
  const double sin_o  = sin(omega);

  // Hann 窗递推: w[i] = 0.5 * (1 - cos(2*pi*i / (n-1)))
  const double dw     = 2.0 * M_PI / (double)(n - 1);
  const double c_step = cos(dw);
  const double s_step = sin(dw);
  double cw = 1.0, sw = 0.0;

  double s1 = 0.0, s2 = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    const double w = 0.5 * (1.0 - cw);
    const double sample = ((double)x[i] - dc) * w;
    const double s0 = sample + coeff * s1 - s2;
    s2 = s1;
    s1 = s0;

    // 递推下一采样点 cos/sin (每 256 点重归一化防浮点漂移)
    const double ncw = cw * c_step - sw * s_step;
    const double nsw = sw * c_step + cw * s_step;
    cw = ncw;
    sw = nsw;
    if ((i & 255u) == 255u) {
      const double inv = 1.0 / sqrt(cw * cw + sw * sw);
      cw *= inv;
      sw *= inv;
    }
  }

  const double re  = s1 - s2 * cos_o;
  const double im  = s2 * sin_o;
  const double mag = sqrt(re * re + im * im);
  // Hann 窗相干增益 CG = 0.5 -> 正弦峰值 A = 2*mag / (N*CG) = 4*mag / N
  return (4.0 * mag) / (double)n;
}

ToneAnalysis dsp_analyze_tone(const int16_t* x, uint32_t n, float freq_hz)
{
  ToneAnalysis a;
  if (!x || n < 64) return a;
  a.valid = true;

  // 第 1 遍: 直流偏置、绝对峰值、削顶段数
  double sum_dc = 0.0;
  int run = 0;
  for (uint32_t i = 0; i < n; i++) {
    const int v  = x[i];
    const int av = (v < 0) ? -v : v;
    sum_dc += (double)v;
    if (av > a.peak) a.peak = av;
    if (av >= CLIP_LEVEL) {
      if (++run == CLIP_RUN) a.clip++;
    } else {
      run = 0;
    }
  }
  const double dc = sum_dc / (double)n;
  a.dc_offset = (float)dc;

  // 频率自适应最大合法相邻跳变: 正弦理论最大差 = peak * 2*sin(pi*f/fs)
  const double max_sine_step = (double)a.peak * 2.0 * sin(M_PI * (double)freq_hz / (double)SR);
  const int pop_thr = (int)lrint(fmax(max_sine_step * (double)POP_STEP_MULT, (double)POP_STEP_FLOOR));

  // 第 2 遍: 去直流宽带 RMS + 自适应爆音跳变检测
  double sum_ac_sq = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    const double y = (double)x[i] - dc;
    sum_ac_sq += y * y;
    if (i > 0) {
      const int d = (int)x[i] - (int)x[i - 1];
      if (d > pop_thr || d < -pop_thr) a.pop++;
    }
  }
  const double rms_tot = sqrt(sum_ac_sq / (double)n);
  a.rms_dbfs = (rms_tot > 1e-6) ? (float)(20.0 * log10(rms_tot / 32768.0)) : -999.0f;

  // 第 3 遍: Goertzel 基波 + H2~H5 (THD) + H6~H15 (Rub & Buzz)
  const double nyq_safe = 0.45 * (double)SR; // 21.6 kHz 以内防混叠
  const double a1 = goertzel_hann_amp(x, n, dc, (double)freq_hz);
  const double v1_rms = a1 * 0.7071067811865475;
  a.f0_dbfs = (v1_rms > 1e-6) ? (float)(20.0 * log10(v1_rms / 32768.0)) : -999.0f;

  if (a1 > 1.0) {
    double h_low_sq = 0.0; // H2..H5
    double h_hi_sq  = 0.0; // H6..H15 (Rub & Buzz 高阶谐波带)
    for (int k = 2; k <= 15; k++) {
      const double fk = (double)freq_hz * (double)k;
      if (fk >= nyq_safe) break;
      const double ak = goertzel_hann_amp(x, n, dc, fk);
      if (k <= 5) h_low_sq += ak * ak;
      else        h_hi_sq  += ak * ak;
    }
    a.thd_pct = (float)(100.0 * sqrt(h_low_sq) / a1);
    a.rb_db   = (h_hi_sq > 1e-12) ? (float)(10.0 * log10(h_hi_sq / (a1 * a1))) : -99.0f;

    const double resid_sq = (sum_ac_sq / (double)n) - (v1_rms * v1_rms);
    const double ratio    = fmax(resid_sq, 1e-12) / (v1_rms * v1_rms);
    a.thdn_db = (float)(10.0 * log10(ratio));
  } else {
    a.thd_pct = 0.0f;
    a.rb_db   = -99.0f;
    a.thdn_db = 0.0f;
  }

  return a;
}

NoiseAnalysis dsp_analyze_noise(const int16_t* x, uint32_t n, bool check_bursts)
{
  NoiseAnalysis a;
  if (!x || n < 64) return a;
  a.valid = true;

  double sum_dc = 0.0;
  int run = 0;
  for (uint32_t i = 0; i < n; i++) {
    const int v  = x[i];
    const int av = (v < 0) ? -v : v;
    sum_dc += (double)v;
    if (av > a.peak) a.peak = av;
    if (av >= CLIP_LEVEL) {
      if (++run == CLIP_RUN) a.clip++;
    } else {
      run = 0;
    }
  }
  const double dc = sum_dc / (double)n;
  a.dc_offset = (float)dc;

  double sum_sq = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    const double y = (double)x[i] - dc;
    sum_sq += y * y;
  }
  const double rms = sqrt(sum_sq / (double)n);
  a.rms_dbfs = (rms > 1e-6) ? (float)(20.0 * log10(rms / 32768.0)) : -999.0f;

  if (check_bursts) {
    const uint32_t nb = n / BLK;
    if (nb >= 5) {
      const uint32_t m = (nb > 64) ? 64 : nb;
      double r[64], sorted[64];
      for (uint32_t b = 0; b < m; b++) {
        double s = 0.0;
        for (uint32_t i = 0; i < BLK; i++) {
          const double y = (double)x[b * BLK + i] - dc;
          s += y * y;
        }
        r[b] = sorted[b] = sqrt(s / (double)BLK);
      }
      for (uint32_t i = 1; i < m; i++) {
        const double key = sorted[i];
        uint32_t j = i;
        while (j > 0 && sorted[j - 1] > key) {
          sorted[j] = sorted[j - 1];
          j--;
        }
        sorted[j] = key;
      }
      const double med = sorted[m / 2];
      if (med > 1.0) {
        int bursts = 0;
        for (uint32_t b = 0; b < m; b++) {
          if (20.0 * log10(r[b] / med) > (double)POP_BLOCK_DB) bursts++;
        }
        a.pop = bursts;
      }
    }
  }

  return a;
}

bool dsp_tone_is_bad(const ToneAnalysis& a, float freq_hz, float noise_dbfs)
{
  if (!a.valid) return true;
  if (a.clip > 0 || a.pop > 0) return true;
  const float thd_lim = (freq_hz < 800.0f) ? (float)MAX_THD_LOW_PCT : (float)MAX_THD_MID_PCT;
  if (a.thd_pct > thd_lim) return true;
  // 高频 (>= 4 kHz) 时 6 次谐波已超过 Nyquist, 仅在存在有效高阶谐波带 (< 3.5 kHz) 判 R&B
  if (freq_hz <= 3500.0f && a.rb_db > (float)MAX_RB_DB) return true;
  // 1 kHz 主频点附带无声检查
  if (fabsf(freq_hz - 1000.0f) < 50.0f) {
    if (a.f0_dbfs < (float)MIN_TONE_DBFS) return true;
    if (noise_dbfs > -900.0f && (a.f0_dbfs - noise_dbfs) < (float)MIN_SNR_1K_DB) return true;
  }
  return false;
}
