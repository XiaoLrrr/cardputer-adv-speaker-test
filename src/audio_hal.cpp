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

static int8_t s_cur_vol_db = 0;

static void es_wr(uint8_t reg, uint8_t val, uint16_t dly)
{
  M5.In_I2C.writeRegister8(ES8311_ADDR, reg, val, 400000);
  if (dly) delay(dly);
}

static void es8311_init()
{
  for (const auto& r : ES_INIT) es_wr(r.reg, r.val, r.dly);
  s_cur_vol_db = 0;
}

uint8_t audio_vol_db_to_reg(int8_t db)
{
  int v = (int)DAC_VOL_0DB + (int)db * 2;
  if (v < 0x00) v = 0x00;
  if (v > 0xFF) v = 0xFF;
  return (uint8_t)v;
}

uint8_t audio_set_volume_db(int8_t db)
{
  const uint8_t reg = audio_vol_db_to_reg(db);
  es_wr(0x32, reg, 3);
  s_cur_vol_db = db;
  return reg;
}

int8_t audio_get_volume_db()
{
  return s_cur_vol_db;
}

// ============================================================================
//  I2S TX 播放引擎 (内置 10 ms 余弦斜坡淡入/淡出, 杜绝启停与换档咔嗒声)
// ============================================================================
static constexpr i2s_port_t I2S_PORT     = I2S_NUM_0;
static constexpr uint32_t   RAMP_SAMPLES = (SR * (uint32_t)RAMP_MS) / 1000U;

enum TxMode : uint8_t { TX_SILENCE = 0, TX_TONE = 1, TX_SWEEP = 2 };

struct TxCmd {
  TxMode   mode        = TX_SILENCE;
  float    tone_hz     = QC_TONE_HZ;
  int16_t  amp         = 0;
  float    sweep_f0    = 300.0f;
  float    sweep_f1    = 4000.0f;
  float    sweep_per_s = 4.0f;
  uint32_t generation  = 0;
};

static portMUX_TYPE  s_tx_mux    = portMUX_INITIALIZER_UNLOCKED;
static TxCmd         s_cmd;
static volatile bool s_is_silent = true;

static int16_t s_zero_blk[256];
static int16_t s_gen_blk[256];

static void tx_task(void*)
{
  TxCmd    active;
  double   phase     = 0.0;
  uint32_t sweep_idx = 0;
  float    env       = 0.0f;  // 当前线性包络 0.0 -> 1.0
  const float env_step = (RAMP_SAMPLES > 0) ? (1.0f / (float)RAMP_SAMPLES) : 1.0f;

  for (;;) {
    TxCmd want;
    portENTER_CRITICAL(&s_tx_mux);
    want = s_cmd;
    portEXIT_CRITICAL(&s_tx_mux);

    // 判断是否需要淡出旧信号再切换
    const bool need_switch = (want.generation != active.generation);
    const bool want_play   = (want.mode != TX_SILENCE);

    if (need_switch && env <= 0.0f) {
      // 当前已彻底静音, 安全切换到新激励并从零相位起播
      active    = want;
      phase     = 0.0;
      sweep_idx = 0;
    }

    const bool ramping_down = need_switch || !want_play;
    const bool should_synth = (active.mode != TX_SILENCE) && (!ramping_down || env > 0.0f);

    size_t written = 0;
    if (!should_synth) {
      env = 0.0f;
      s_is_silent = true;
      i2s_write(I2S_PORT, s_zero_blk, sizeof(s_zero_blk), &written, pdMS_TO_TICKS(200));
      continue;
    }

    s_is_silent = false;
    const double a = (double)active.amp;

    if (active.mode == TX_TONE) {
      const double step = 2.0 * M_PI * (double)active.tone_hz / (double)SR;
      for (int i = 0; i < 256; i++) {
        if (ramping_down) {
          env -= env_step;
          if (env < 0.0f) env = 0.0f;
        } else if (env < 1.0f) {
          env += env_step;
          if (env > 1.0f) env = 1.0f;
        }
        // 半余弦平滑包络 (S-curve), 频谱旁瓣极低, 零咔嗒
        const double gain = 0.5 * (1.0 - cos(M_PI * (double)env));
        s_gen_blk[i] = (int16_t)lrint(a * gain * sin(phase));
        phase += step;
        if (phase >= 2.0 * M_PI) phase -= 2.0 * M_PI;
      }
    } else { // TX_SWEEP
      const uint32_t half_samples = (uint32_t)(active.sweep_per_s * 0.5f * (float)SR);
      const double   log_ratio    = log((double)active.sweep_f1 / (double)active.sweep_f0);
      const uint32_t cyc          = half_samples * 2;
      for (int i = 0; i < 256; i++) {
        if (ramping_down) {
          env -= env_step;
          if (env < 0.0f) env = 0.0f;
        } else if (env < 1.0f) {
          env += env_step;
          if (env > 1.0f) env = 1.0f;
        }
        const double   gain = 0.5 * (1.0 - cos(M_PI * (double)env));
        const uint32_t pos  = sweep_idx % cyc;
        const double   u    = (pos < half_samples)
                                ? ((double)pos / (double)half_samples)
                                : ((double)(cyc - pos) / (double)half_samples);
        const double   hz   = (double)active.sweep_f0 * exp(log_ratio * u);
        s_gen_blk[i] = (int16_t)lrint(a * gain * sin(phase));
        phase += 2.0 * M_PI * hz / (double)SR;
        if (phase >= 2.0 * M_PI) phase -= 2.0 * M_PI;
        sweep_idx++;
      }
    }

    i2s_write(I2S_PORT, s_gen_blk, sizeof(s_gen_blk), &written, pdMS_TO_TICKS(200));

    if (ramping_down && env <= 0.0f) {
      if (need_switch) {
        active    = want;
        phase     = 0.0;
        sweep_idx = 0;
      }
      if (active.mode == TX_SILENCE) {
        s_is_silent = true;
      }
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
  cfg.dma_buf_count        = 6;
  cfg.dma_buf_len          = 256; // 5.3 ms/块 -> DMA 队列总延迟 ~32 ms, 响应快且无断音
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
  s_cmd.mode    = TX_TONE;
  s_cmd.tone_hz = hz;
  s_cmd.amp     = amp;
  s_cmd.generation++;
  portEXIT_CRITICAL(&s_tx_mux);
}

void audio_play_sweep(float f_start_hz, float f_end_hz, float period_sec, int16_t amp)
{
  portENTER_CRITICAL(&s_tx_mux);
  s_cmd.mode        = TX_SWEEP;
  s_cmd.sweep_f0    = f_start_hz;
  s_cmd.sweep_f1    = f_end_hz;
  s_cmd.sweep_per_s = period_sec;
  s_cmd.amp         = amp;
  s_cmd.generation++;
  portEXIT_CRITICAL(&s_tx_mux);
}

void audio_play_silence()
{
  portENTER_CRITICAL(&s_tx_mux);
  if (s_cmd.mode != TX_SILENCE) {
    s_cmd.mode = TX_SILENCE;
    s_cmd.generation++;
  }
  portEXIT_CRITICAL(&s_tx_mux);
}

void audio_stop_and_wait()
{
  audio_play_silence();
  const uint32_t t0 = millis();
  while (!s_is_silent && (millis() - t0 < 150)) {
    delay(2);
  }
  // 等待 I2S DMA 缓冲彻底排空 (6 * 256 / 48000 ≈ 32 ms), 确保切换 DAC 音量时绝对零音频
  delay(40);
}
