#include "audio_hal.h"
#include <M5Unified.h>
#include <driver/i2s.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

// ============================================================================
//  ES8311 寄存器初始化序列
//  与 M5Unified 默认的差异:
//    · 0x01 = 0xBF: DAC+ADC 全时钟使能 (MCLK 取自 SCLK 引脚), 才能全双工同时放音回采
//    · 0x03~0x08  : 显式写全 ADC/DAC 分频与 OSR
//    · 0x14       : 模拟 PGA = MIC_PGA_STEP * 3 dB (默认 +24 dB, MIC1P-MIC1N 差分)
//    · 0x17       : 数字 ADC 音量 = ADC_VOL_REG (默认 0xBF = 0 dB, 杜绝数字放大假削顶)
// ============================================================================
struct EsReg { uint8_t reg, val; uint16_t dly; bool check_static; };

static constexpr uint8_t ES_REG_14_VAL = (uint8_t)(0x10u | ((MIC_PGA_STEP) & 0x0Fu));

static const EsReg ES_INIT[] = {
  { 0x00, 0x80, 25, false }, // CSM 上电复位控制位不强制严格回读匹配
  { 0x01, 0xBF,  5, true  },
  { 0x02, 0x18,  5, true  },
  { 0x03, 0x10,  5, true  },
  { 0x04, 0x10,  5, true  },
  { 0x05, 0x00,  5, true  },
  { 0x06, 0x03,  5, true  },
  { 0x07, 0x00,  5, true  },
  { 0x08, 0xFF,  5, true  },
  { 0x0D, 0x01, 10, true  },
  { 0x0E, 0x02,  5, true  },
  { 0x12, 0x00,  5, true  },
  { 0x13, 0x10,  5, true  },
  { 0x14, ES_REG_14_VAL, 5, true },
  { 0x17, (uint8_t)ADC_VOL_REG, 5, true },
  { 0x1C, 0x6A,  5, true  },
  { 0x31, 0x00,  5, true  },
  { 0x32, DAC_VOL_0DB, 5, false }, // 动态音量寄存器, 运行中会改变
  { 0x37, 0x08,  5, true  },
};

static float s_cur_vol_db = 0.0f;

static void es_wr(uint8_t reg, uint8_t val, uint16_t dly)
{
  M5.In_I2C.writeRegister8(ES8311_ADDR, reg, val, 400000);
  if (dly) delay(dly);
}

static uint8_t es_rd(uint8_t reg)
{
  return M5.In_I2C.readRegister8(ES8311_ADDR, reg, 400000);
}

static void es8311_init()
{
  for (const auto& r : ES_INIT) es_wr(r.reg, r.val, r.dly);
  s_cur_vol_db = 0.0f;
}

EsRegCheck audio_check_es8311()
{
  EsRegCheck res = {};
  for (const auto& r : ES_INIT) {
    if (!r.check_static) continue;
    if (es_rd(r.reg) != r.val) res.mismatch_count++;
  }
  res.pga_reg     = es_rd(0x14);
  res.adc_vol_reg = es_rd(0x17);
  res.dac_vol_reg = es_rd(0x32);
  return res;
}

void audio_set_volume_db(float db)
{
  int v = (int)DAC_VOL_0DB + (int)lrintf(db * 2.0f);
  if (v < 0x00) v = 0x00;
  if (v > 0xFF) v = 0xFF;
  es_wr(0x32, (uint8_t)v, 3);
  s_cur_vol_db = ((int)v - (int)DAC_VOL_0DB) * 0.5f;
}

float audio_get_volume_db()
{
  return s_cur_vol_db;
}

// ============================================================================
//  公用静态音频缓冲区 (110.4 KB + 65.5 KB = 175.9 KB)
// ============================================================================
static int16_t s_pink_buf[PINK_SAMPLES];
static int16_t s_cap_buf[CAP_SAMPLES];

int16_t* audio_pink_buf() { return s_pink_buf; }
int16_t* audio_cap_buf()  { return s_cap_buf; }

// ============================================================================
//  带限 + 6 dB 峰值因数 + 无缝循环粉噪生成器
//  - Paul Kellet 粉噪滤波器
//  - 300 Hz 一阶高通 + 6 kHz 一阶低通 (契合微型扬声器带宽, 避免无效超低频大冲程)
//  - 2 次遍历软限幅 (tanh) 将 Crest Factor 压至 ~6 dB (IEC 60268-1 / EIA-426-B 标准)
//  - 首尾 512 样点余弦交叉淡化, 消除循环接缝咔嗒声
// ============================================================================
float audio_gen_bandlimited_pink(int16_t* buf, uint32_t n, int16_t target_peak)
{
  if (!buf || n < 1024) return -999.0f;

  // 一阶高通 (300 Hz) 与低通 (6 kHz) 系数 @ 48 kHz
  const float dt    = 1.0f / (float)SR;
  const float rc_hp = 1.0f / (2.0f * (float)M_PI * 300.0f);
  const float a_hp  = rc_hp / (rc_hp + dt);
  const float rc_lp = 1.0f / (2.0f * (float)M_PI * 6000.0f);
  const float a_lp  = dt / (rc_lp + dt);

  float b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
  float hp_y = 0, hp_x_prev = 0, lp_y = 0;

  // 预热滤波器 512 样点, 避免起始瞬态
  auto next_sample = [&]() -> float {
    const float w = (float)random(-32768, 32767) / 32768.0f;
    b0 = 0.99886f * b0 + w * 0.0555179f;
    b1 = 0.99332f * b1 + w * 0.0750759f;
    b2 = 0.96900f * b2 + w * 0.1538520f;
    b3 = 0.86650f * b3 + w * 0.3104856f;
    b4 = 0.55000f * b4 + w * 0.5329522f;
    b5 = -0.7616f * b5 - w * 0.0168980f;
    const float pink = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362f) * 0.11f;
    b6 = w * 0.115926f;
    hp_y = a_hp * (hp_y + pink - hp_x_prev);
    hp_x_prev = pink;
    lp_y += a_lp * (hp_y - lp_y);
    return lp_y;
  };

  for (int i = 0; i < 512; i++) (void)next_sample();

  // 第 1 遍: 生成并统计原始 RMS (暂存在 int16_t 中做适度缩放)
  double sum_sq = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    float v = next_sample() * 40000.0f;
    if (v >  32000.0f) v =  32000.0f;
    if (v < -32000.0f) v = -32000.0f;
    buf[i] = (int16_t)v;
    sum_sq += (double)buf[i] * (double)buf[i];
  }
  const float raw_rms = (float)sqrt(sum_sq / (double)n);
  if (raw_rms < 1.0f) return -999.0f;

  // 第 2 遍: 通过 tanh 软压缩把峰值因数压至 ~6.0 dB (peak / rms ≈ 2.0)
  // 当输入标准差驱动系数为 0.63 时, tanh(x) 的峰均比精确落在 ~6.0 dB (IEC 60268-1 标准)
  const float drive = 0.63f / raw_rms;
  float max_abs = 0.0f;
  for (uint32_t i = 0; i < n; i++) {
    const float y = tanhf((float)buf[i] * drive);
    const float ay = fabsf(y);
    if (ay > max_abs) max_abs = ay;
  }
  const float scale = (max_abs > 1e-6f) ? ((float)target_peak / max_abs) : 0.0f;
  for (uint32_t i = 0; i < n; i++) {
    const float y = tanhf((float)buf[i] * drive) * scale;
    buf[i] = (int16_t)lrintf(y);
  }

  // 第 3 遍: 首尾 512 样点余弦交叉淡化, 消除循环回绕边界跳变
  static constexpr uint32_t XF = 512;
  int16_t tail_ext[XF];
  for (uint32_t i = 0; i < XF; i++) {
    const float v = next_sample() * 40000.0f;
    const float y = tanhf(v * drive) * scale;
    tail_ext[i] = (int16_t)lrintf(y);
  }
  for (uint32_t i = 0; i < XF; i++) {
    const float t = 0.5f * (1.0f - cosf((float)M_PI * (float)i / (float)XF)); // 0 -> 1
    // buf[0..XF-1] 从 tail_ext 平滑过渡到 buf[0..XF-1], 保证 buf[n-1] -> buf[0] 连续
    const float blended = (1.0f - t) * (float)tail_ext[i] + t * (float)buf[i];
    buf[i] = (int16_t)lrintf(blended);
  }

  // 统计最终 RMS
  double final_sq = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    final_sq += (double)buf[i] * (double)buf[i];
  }
  const double rms = sqrt(final_sq / (double)n);
  return (rms > 1e-6) ? (float)(20.0 * log10(rms / 32768.0)) : -999.0f;
}

// ============================================================================
//  I2S 全双工引擎 (双核临界区同步, 杜绝撕裂与野指针)
// ============================================================================
static constexpr i2s_port_t I2S_PORT = I2S_NUM_0;

enum TxMode : uint8_t { TX_SILENCE = 0, TX_TONE = 1, TX_SWEEP = 2, TX_BUFFER = 3 };

struct TxState {
  TxMode         mode        = TX_SILENCE;
  float          tone_hz     = 1000.0f;
  int16_t        amp         = 0;
  float          sweep_f0    = 300.0f;
  float          sweep_f1    = 4000.0f;
  float          sweep_per_s = 4.0f;
  const int16_t* buf         = nullptr;
  uint32_t       buf_len     = 0;
  uint32_t       generation  = 0; // 每次切换播放源递增, 用于重置相位/偏移
};

struct RxState {
  int16_t* dst  = nullptr;
  uint32_t left = 0;
  uint32_t got  = 0;
};

static portMUX_TYPE      s_tx_mux = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE      s_rx_mux = portMUX_INITIALIZER_UNLOCKED;
static TxState           s_tx;
static RxState           s_rx;
static SemaphoreHandle_t s_rx_sem = nullptr;

static int16_t s_zero_blk[256];
static int16_t s_gen_blk[256];
static int16_t s_rx_blk[512];

static void tx_task(void*)
{
  double   phase      = 0.0;
  uint32_t sweep_idx  = 0;
  uint32_t buf_pos    = 0;
  uint32_t last_gen   = 0;

  for (;;) {
    TxState st;
    portENTER_CRITICAL(&s_tx_mux);
    st = s_tx;
    portEXIT_CRITICAL(&s_tx_mux);

    if (st.generation != last_gen) {
      last_gen  = st.generation;
      sweep_idx = 0;
      buf_pos   = 0;
      if (st.mode == TX_SILENCE) phase = 0.0;
    }

    size_t written = 0;
    if (st.mode == TX_TONE) {
      const double step = 2.0 * M_PI * (double)st.tone_hz / (double)SR;
      const double a    = (double)st.amp;
      for (int i = 0; i < 256; i++) {
        s_gen_blk[i] = (int16_t)lrint(a * sin(phase));
        phase += step;
        if (phase >= 2.0 * M_PI) phase -= 2.0 * M_PI;
      }
      i2s_write(I2S_PORT, s_gen_blk, sizeof(s_gen_blk), &written, pdMS_TO_TICKS(200));
    } else if (st.mode == TX_SWEEP) {
      // 对数循环扫频 (上扫 + 下扫三角对数, 无跳变)
      const uint32_t half_samples = (uint32_t)(st.sweep_per_s * 0.5f * (float)SR);
      const double   log_ratio    = log((double)st.sweep_f1 / (double)st.sweep_f0);
      const double   a            = (double)st.amp;
      for (int i = 0; i < 256; i++) {
        const uint32_t cyc = half_samples * 2;
        const uint32_t pos = sweep_idx % cyc;
        const double   u   = (pos < half_samples)
                               ? ((double)pos / (double)half_samples)
                               : ((double)(cyc - pos) / (double)half_samples);
        const double   hz  = (double)st.sweep_f0 * exp(log_ratio * u);
        s_gen_blk[i] = (int16_t)lrint(a * sin(phase));
        phase += 2.0 * M_PI * hz / (double)SR;
        if (phase >= 2.0 * M_PI) phase -= 2.0 * M_PI;
        sweep_idx++;
      }
      i2s_write(I2S_PORT, s_gen_blk, sizeof(s_gen_blk), &written, pdMS_TO_TICKS(200));
    } else if (st.mode == TX_BUFFER && st.buf && st.buf_len > 0) {
      uint32_t chunk = st.buf_len - buf_pos;
      if (chunk > 512) chunk = 512;
      i2s_write(I2S_PORT, st.buf + buf_pos, chunk * sizeof(int16_t), &written, pdMS_TO_TICKS(200));
      buf_pos += (uint32_t)(written / sizeof(int16_t));
      if (buf_pos >= st.buf_len) buf_pos = 0;
    } else {
      i2s_write(I2S_PORT, s_zero_blk, sizeof(s_zero_blk), &written, pdMS_TO_TICKS(200));
    }
  }
}

static void rx_task(void*)
{
  for (;;) {
    size_t got_bytes = 0;
    if (i2s_read(I2S_PORT, s_rx_blk, sizeof(s_rx_blk), &got_bytes, pdMS_TO_TICKS(200)) != ESP_OK
        || got_bytes < sizeof(int16_t)) {
      continue;
    }
    const uint32_t n = (uint32_t)(got_bytes / sizeof(int16_t));

    int16_t* dst  = nullptr;
    uint32_t take = 0;
    portENTER_CRITICAL(&s_rx_mux);
    if (s_rx.dst && s_rx.left > 0) {
      take = (n < s_rx.left) ? n : s_rx.left;
      dst  = s_rx.dst;
      s_rx.dst  += take;
      s_rx.left -= take;
      s_rx.got  += take;
      if (s_rx.left == 0) s_rx.dst = nullptr;
    }
    portEXIT_CRITICAL(&s_rx_mux);

    if (dst && take > 0) {
      memcpy(dst, s_rx_blk, take * sizeof(int16_t));
      xSemaphoreGive(s_rx_sem);
    }
  }
}

bool audio_begin()
{
  s_rx_sem = xSemaphoreCreateCounting(256, 0);
  if (!s_rx_sem) return false;

  es8311_init();

  i2s_driver_uninstall(I2S_PORT);
  i2s_config_t cfg = {};
  cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX);
  cfg.sample_rate          = SR;
  cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT; // 实测 ES8311 DAC 取左时隙
  cfg.communication_format = (i2s_comm_format_t)I2S_COMM_FORMAT_I2S;
  cfg.tx_desc_auto_clear   = true;
  cfg.dma_buf_count        = 8;
  cfg.dma_buf_len          = 512;
  if (i2s_driver_install(I2S_PORT, &cfg, 0, nullptr) != ESP_OK) return false;

  i2s_pin_config_t pins;
  memset(&pins, ~0u, sizeof(pins));
  pins.mck_io_num   = I2S_PIN_NO_CHANGE;
  pins.bck_io_num   = PIN_I2S_BCK;
  pins.ws_io_num    = PIN_I2S_WS;
  pins.data_out_num = PIN_I2S_DOUT;
  pins.data_in_num  = PIN_I2S_DIN;
  if (i2s_set_pin(I2S_PORT, &pins) != ESP_OK) return false;

  xTaskCreatePinnedToCore(tx_task, "audio_tx", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(rx_task, "audio_rx", 4096, nullptr, 4, nullptr, 1);
  return true;
}

void audio_play_tone(float hz, int16_t amp)
{
  portENTER_CRITICAL(&s_tx_mux);
  const bool changed = (s_tx.mode != TX_TONE || fabsf(s_tx.tone_hz - hz) > 0.1f || s_tx.amp != amp);
  s_tx.mode    = TX_TONE;
  s_tx.tone_hz = hz;
  s_tx.amp     = amp;
  s_tx.buf     = nullptr;
  s_tx.buf_len = 0;
  if (changed) s_tx.generation++;
  portEXIT_CRITICAL(&s_tx_mux);
}

void audio_play_sweep(float f_start_hz, float f_end_hz, float period_sec, int16_t amp)
{
  portENTER_CRITICAL(&s_tx_mux);
  const bool changed = (s_tx.mode != TX_SWEEP || s_tx.amp != amp
                        || fabsf(s_tx.sweep_f0 - f_start_hz) > 0.5f
                        || fabsf(s_tx.sweep_f1 - f_end_hz) > 0.5f);
  s_tx.mode        = TX_SWEEP;
  s_tx.sweep_f0    = f_start_hz;
  s_tx.sweep_f1    = f_end_hz;
  s_tx.sweep_per_s = period_sec;
  s_tx.amp         = amp;
  s_tx.buf         = nullptr;
  s_tx.buf_len     = 0;
  if (changed) s_tx.generation++;
  portEXIT_CRITICAL(&s_tx_mux);
}

void audio_play_buffer(const int16_t* buf, uint32_t len)
{
  portENTER_CRITICAL(&s_tx_mux);
  const bool changed = (s_tx.mode != TX_BUFFER || s_tx.buf != buf || s_tx.buf_len != len);
  s_tx.mode    = TX_BUFFER;
  s_tx.buf     = buf;
  s_tx.buf_len = len;
  if (changed) s_tx.generation++;
  portEXIT_CRITICAL(&s_tx_mux);
}

void audio_play_silence()
{
  portENTER_CRITICAL(&s_tx_mux);
  if (s_tx.mode != TX_SILENCE) {
    s_tx.mode    = TX_SILENCE;
    s_tx.buf     = nullptr;
    s_tx.buf_len = 0;
    s_tx.generation++;
  }
  portEXIT_CRITICAL(&s_tx_mux);
}

bool audio_capture(int16_t* dst, uint32_t samples, uint32_t timeout_ms)
{
  if (!dst || samples == 0) return false;
  while (xSemaphoreTake(s_rx_sem, 0) == pdTRUE) {}

  portENTER_CRITICAL(&s_rx_mux);
  s_rx.dst  = dst;
  s_rx.left = samples;
  s_rx.got  = 0;
  portEXIT_CRITICAL(&s_rx_mux);

  const uint32_t t0 = millis();
  for (;;) {
    uint32_t got_now = 0;
    portENTER_CRITICAL(&s_rx_mux);
    got_now = s_rx.got;
    portEXIT_CRITICAL(&s_rx_mux);
    if (got_now >= samples) return true;

    if (xSemaphoreTake(s_rx_sem, pdMS_TO_TICKS(100)) != pdTRUE) {
      if (millis() - t0 > timeout_ms) {
        portENTER_CRITICAL(&s_rx_mux);
        s_rx.dst  = nullptr;
        s_rx.left = 0;
        portEXIT_CRITICAL(&s_rx_mux);
        return false;
      }
    }
  }
}
