#include "audio_hal.h"
#include <M5Unified.h>
#include <driver/i2s.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

// ============================================================================
//  ES8311 DAC 播放初始化序列 (基于 Cardputer-Adv 实测验证配置)
// ============================================================================
struct EsReg { uint8_t reg, val; uint16_t dly; };

static const EsReg ES_INIT[] = {
  { 0x00, 0x80, 25 }, // CSM 上电复位
  { 0x01, 0xBF,  5 }, // MCLK 取自 BCLK, 开启内部时钟
  { 0x02, 0x18,  5 },
  { 0x03, 0x10,  5 },
  { 0x04, 0x10,  5 },
  { 0x05, 0x00,  5 },
  { 0x06, 0x03,  5 },
  { 0x07, 0x00,  5 },
  { 0x08, 0xFF,  5 },
  { 0x0D, 0x01, 10 }, // 系统上电
  { 0x0E, 0x02,  5 },
  { 0x12, 0x00,  5 }, // DAC 上电
  { 0x13, 0x10,  5 }, // 使能 OUTP 驱动功放
  { 0x31, 0x00,  5 }, // DAC 解除静音
  { 0x32, DAC_VOL_0DB, 5 }, // DAC 音量 0 dB
  { 0x37, 0x08,  5 },
};

static void es_wr(uint8_t reg, uint8_t val, uint16_t dly)
{
  M5.In_I2C.writeRegister8(ES8311_ADDR, reg, val, 400000);
  if (dly) delay(dly);
}

static void es8311_init()
{
  for (const auto& r : ES_INIT) es_wr(r.reg, r.val, r.dly);
}

void audio_set_volume_db(float db)
{
  int v = (int)DAC_VOL_0DB + (int)lrintf(db * 2.0f);
  if (v < 0x00) v = 0x00;
  if (v > 0xFF) v = 0xFF;
  es_wr(0x32, (uint8_t)v, 3);
}

// ============================================================================
//  静态粉噪缓冲区 (65.5 KB)
// ============================================================================
static int16_t s_pink_buf[PINK_SAMPLES];

int16_t* audio_pink_buf() { return s_pink_buf; }

// ============================================================================
//  带限 + 6 dB 峰值因数 + 无缝循环粉噪生成器
//  - Paul Kellet 粉噪滤波器 + 300 Hz 高通 + 6 kHz 低通
//  - tanh 软压缩将 Crest Factor 压至 ~6 dB (IEC 60268-1)
//  - 首尾 512 样点余弦交叉淡化消除循环接缝咔嗒声
// ============================================================================
float audio_gen_bandlimited_pink(int16_t* buf, uint32_t n, int16_t target_peak)
{
  if (!buf || n < 1024) return -999.0f;

  const float dt    = 1.0f / (float)SR;
  const float rc_hp = 1.0f / (2.0f * (float)M_PI * 300.0f);
  const float a_hp  = rc_hp / (rc_hp + dt);
  const float rc_lp = 1.0f / (2.0f * (float)M_PI * 6000.0f);
  const float a_lp  = dt / (rc_lp + dt);

  float b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
  float hp_y = 0, hp_x_prev = 0, lp_y = 0;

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

  static constexpr uint32_t XF = 512;
  int16_t tail_ext[XF];
  for (uint32_t i = 0; i < XF; i++) {
    const float v = next_sample() * 40000.0f;
    const float y = tanhf(v * drive) * scale;
    tail_ext[i] = (int16_t)lrintf(y);
  }
  for (uint32_t i = 0; i < XF; i++) {
    const float t = 0.5f * (1.0f - cosf((float)M_PI * (float)i / (float)XF));
    const float blended = (1.0f - t) * (float)tail_ext[i] + t * (float)buf[i];
    buf[i] = (int16_t)lrintf(blended);
  }

  double final_sq = 0.0;
  for (uint32_t i = 0; i < n; i++) {
    final_sq += (double)buf[i] * (double)buf[i];
  }
  const double rms = sqrt(final_sq / (double)n);
  return (rms > 1e-6) ? (float)(20.0 * log10(rms / 32768.0)) : -999.0f;
}

// ============================================================================
//  I2S TX 播放引擎 (临界区保护, 仅保留放音路径)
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
  uint32_t       generation  = 0;
};

static portMUX_TYPE s_tx_mux = portMUX_INITIALIZER_UNLOCKED;
static TxState      s_tx;

static int16_t s_zero_blk[256];
static int16_t s_gen_blk[256];

static void tx_task(void*)
{
  double   phase     = 0.0;
  uint32_t sweep_idx = 0;
  uint32_t buf_pos   = 0;
  uint32_t last_gen  = 0;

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

bool audio_begin()
{
  es8311_init();

  i2s_driver_uninstall(I2S_PORT);
  i2s_config_t cfg = {};
  cfg.mode                 = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate          = SR;
  cfg.bits_per_sample      = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format       = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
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
  pins.data_in_num  = I2S_PIN_NO_CHANGE;
  if (i2s_set_pin(I2S_PORT, &pins) != ESP_OK) return false;

  xTaskCreatePinnedToCore(tx_task, "audio_tx", 4096, nullptr, 3, nullptr, 1);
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
