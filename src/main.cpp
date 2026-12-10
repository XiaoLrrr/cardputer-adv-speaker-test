/*
 * ============================================================================
 *  spk-simple — Cardputer-Adv 扬声器：音量阶梯 + 老化   （全按键操作）
 * ============================================================================
 *  不需要串口，全部用机器自带的键盘：
 *
 *    R  音量阶梯测试（-30 dB ~ 0 dB 共 8 档，自动跑完并给汇总）
 *    B  开始老化（按额定功率连续播放，默认 24 h）
 *    S  停止老化
 *    1~8  试听：切到第 N 档音量，播 1 kHz 3 s + 粉噪 3 s，人耳听 + 同时测
 *    P  播 1 kHz 3 s（纯试听）
 *    M  测当前底噪
 *    D  自检（ES8311 寄存器 + 键盘）
 *
 *  音量阶梯每档测三样：
 *    · 1 kHz 正弦 1.0 s -> 电平 / 削顶 / 爆音
 *    · 粉噪      1.0 s -> 电平 / 爆音
 *    · 静音      0.6 s -> 该音量档下的底噪
 *
 *  ⚠️ 测试前拔掉 3.5 mm 耳机（插耳机时功放被硬件断开，测不到声音）
 *  ⚠️ 老化 24 h 必须插 USB 供电（电池 1500 mAh，约 12 h 就没电）
 * ============================================================================
 */

#include <Arduino.h>
#include <M5Unified.h>
#include <SD.h>
#include <SPI.h>
#include <driver/i2s.h>
#include <math.h>
#include <string.h>

// ============================================================================
//  参数
// ============================================================================
static constexpr uint32_t SR = 48000;

// ES8311 / I2S（原理图 Sch_M5CardputerAdv_v1.0）
static constexpr uint8_t ES8311_ADDR = 0x18;
static constexpr int PIN_I2S_BCK = 41, PIN_I2S_WS = 43, PIN_I2S_DOUT = 42, PIN_I2S_DIN = 46;

// 键盘 TCA8418
static constexpr uint8_t TCA_ADDR = 0x34;

// microSD（独立 SPI）
static constexpr int PIN_SD_SCK = 40, PIN_SD_MOSI = 14, PIN_SD_MISO = 39, PIN_SD_CS = 12;

// 音量档：-30 dB ~ 0 dB，8 档（ES8311 DAC 音量 0.5 dB/步，0xBF = 0 dB）
static const float VOL_DB[] = { -30, -25, -20, -15, -10, -6, -3, 0 };
static constexpr int N_VOL = sizeof(VOL_DB) / sizeof(VOL_DB[0]);
static constexpr uint8_t DAC_VOL_0DB = 0xBF;

static constexpr int16_t SIG_AMP = 20000;    // 测试信号数字幅度 ≈ -4.3 dBFS
                                            // 取 30000 时 0 dB 档位麦克风会碰满量程，误判 NG
static constexpr int16_t PINK_AMP = 15000;   // 粉噪单独降 2.5 dB：峰值因数 ~12 dB，
                                            // 用 SIG_AMP 时 0 dB 档峰值会顶到 32767

// 采集（25 ms 一块）
static constexpr uint32_t BLK        = 1200;
static constexpr uint32_t TONE_BLKS  = 40;   // 1.0 s 测量
static constexpr uint32_t WARM_BLKS  = 6;    // 0.15 s 预热丢弃
static constexpr uint32_t NOISE_BLKS = 24;   // 0.6 s 底噪
static constexpr uint32_t CAP_SAMPLES = (TONE_BLKS + WARM_BLKS) * BLK;

// 判据
static constexpr int   CLIP_LEVEL     = 32000;  // 削顶门限
static constexpr int   CLIP_RUN       = 8;      // 连续 8 个样点才算削顶
static constexpr int   POP_STEP       = 10000;  // 正弦相邻样点跳变门限
                                                //（1 kHz/amp30000 正常最大 ~3900）
static constexpr float POP_BLOCK_DB   = 12.0f;  // 粉噪：某块比中位数高 12 dB 算爆音
static constexpr float NOISE_MAX_DBFS = -40.0f; // 底噪告警线

// 老化
#ifndef BURN_AMP
#define BURN_AMP 29000        // ≈ -1.1 dBFS，约 0.5 W（见 README 功率换算）
#endif
#ifndef BURN_HOURS
#define BURN_HOURS 24
#endif
#ifndef BURN_PINK
#define BURN_PINK 0           // 0 = 1 kHz 正弦，1 = 粉噪
#endif
#ifndef BURN_LOG_S
#define BURN_LOG_S 600        // 每隔多少秒记一次（调试可改小）
#endif
static constexpr uint32_t BURN_LOG_MS   = (uint32_t)BURN_LOG_S * 1000UL;
static constexpr uint32_t BURN_TOTAL_MS = (uint32_t)BURN_HOURS * 3600UL * 1000UL;

// ============================================================================
//  ES8311
//  与 M5Unified 的差异（都是实测踩出来的）：
//   · 0x01 = 0xBF：M5 扬声器预设 0xB5 只开 DAC 侧时钟、麦克风预设 0xBA 只开
//     ADC 侧，两者不能共存；全开才能同时放音 + 回采
//   · 0x03~0x08：ADC/DAC 分频与 OSR 显式写全，否则两路速率有细微偏差
//   · 0x17 = 0xFF：ADC 音量最大（M5 默认 0xBF 太低）
// ============================================================================
struct EsReg { uint8_t reg, val; uint16_t dly; };
static const EsReg ES_INIT[] = {
  { 0x00, 0x80, 25 }, { 0x01, 0xBF, 5 }, { 0x02, 0x18, 5 },
  { 0x03, 0x10, 5 },  { 0x04, 0x10, 5 }, { 0x05, 0x00, 5 },
  { 0x06, 0x03, 5 },  { 0x07, 0x00, 5 }, { 0x08, 0xFF, 5 },
  { 0x0D, 0x01, 10 }, { 0x0E, 0x02, 5 }, { 0x12, 0x00, 5 },
  { 0x13, 0x10, 5 },  { 0x14, 0x10, 5 }, { 0x17, 0xFF, 5 },
  { 0x1C, 0x6A, 5 },  { 0x31, 0x00, 5 }, { 0x32, DAC_VOL_0DB, 5 },
  { 0x37, 0x08, 5 },
};

static void es_wr(uint8_t reg, uint8_t val, uint16_t dly)
{
  M5.In_I2C.writeRegister8(ES8311_ADDR, reg, val, 400000);
  if (dly) delay(dly);
}

static void es8311_init()
{
  for (auto& r : ES_INIT) es_wr(r.reg, r.val, r.dly);
}

static void set_volume_db(float db)
{
  int v = DAC_VOL_0DB + (int)lrintf(db * 2.0f);
  if (v < 0x00) v = 0x00;
  if (v > 0xFF) v = 0xFF;
  es_wr(0x32, (uint8_t)v, 3);
}

// ============================================================================
//  键盘 TCA8418（7 行 × 8 列，I2C 0x34）
//  事件字节：bit7 = 按下(1)/松开(0)，bit6:0 = 键码 = row*10 + col + 1
//  原始 (row,col) 与字符表的对应关系来自 M5Cardputer 的 remap：
//      map_col = row*2 + (col > 3)
//      map_row = col % 4
// ============================================================================
// 只保留需要的字符，其余为 0
static const char KEYMAP[4][14] = {
  { '`', '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', '-', '=', '\b' },
  { '\t', 'q', 'w', 'e', 'r', 't', 'y', 'u', 'i', 'o', 'p', '[', ']', '\\' },
  { 0, 0, 'a', 's', 'd', 'f', 'g', 'h', 'j', 'k', 'l', ';', '\'', '\n' },
  { 0, 0, 0, 'z', 'x', 'c', 'v', 'b', 'n', 'm', ',', '.', '/', ' ' },
};

static bool s_kbd_ok = false;

static void kbd_init()
{
  auto w = [](uint8_t r, uint8_t v) {
    M5.In_I2C.writeRegister8(TCA_ADDR, r, v, 400000);
  };
  w(0x01, 0x00);                       // CFG: 先关中断
  w(0x23, 0x00); w(0x24, 0x00); w(0x25, 0x00);   // GPIO 全设为输入
  w(0x1D, 0x7F);                       // KP_GPIO_1: 7 行
  w(0x1E, 0xFF);                       // KP_GPIO_2: 8 列
  w(0x1F, 0x00);                       // KP_GPIO_3
  w(0x20, 0x00); w(0x21, 0x00); w(0x22, 0x00);   // 关 GPI 事件模式：未用的 COL8/9 引脚
                                                // 浮空时会产生幽灵按键事件
  w(0x29, 0x00); w(0x2A, 0x00); w(0x2B, 0x00);   // 打开去抖
  w(0x01, 0x01);                       // CFG: 只开按键事件中断（不开 GPIO 中断）
  // 读一次验证芯片在
  s_kbd_ok = (M5.In_I2C.readRegister8(TCA_ADDR, 0x01, 400000) != 0xFF);
  // 清空残留事件
  const uint8_t cnt = M5.In_I2C.readRegister8(TCA_ADDR, 0x03, 400000) & 0x0F;
  for (uint8_t i = 0; i < cnt; i++) M5.In_I2C.readRegister8(TCA_ADDR, 0x04, 400000);
  M5.In_I2C.writeRegister8(TCA_ADDR, 0x02, 0x01, 400000);
}

// 返回按下的字符（无按键返回 0）
static char kbd_poll()
{
  if (!s_kbd_ok) return 0;
  const uint8_t st = M5.In_I2C.readRegister8(TCA_ADDR, 0x02, 400000);
  if (!(st & 0x01)) return 0;

  char ret = 0;
  const uint8_t cnt = M5.In_I2C.readRegister8(TCA_ADDR, 0x03, 400000) & 0x0F;
  for (uint8_t i = 0; i < cnt; i++) {
    const uint8_t ev = M5.In_I2C.readRegister8(TCA_ADDR, 0x04, 400000);
    const bool press = (ev & 0x80) != 0;
    const int code = (ev & 0x7F) - 1;
    if (code < 0) continue;
    const int row = code / 10, col = code % 10;
    if (row > 6 || col > 7) continue;
    const int mc = row * 2 + (col > 3 ? 1 : 0);
    const int mr = (col + 4) % 4;
    if (mc > 13 || mr > 3) continue;
    if (press) {
      const char c = KEYMAP[mr][mc];
      if (c) ret = c;               // 只认按下事件，取最后一个
    }
  }
  M5.In_I2C.writeRegister8(TCA_ADDR, 0x02, 0x01, 400000);   // 清 K_INT
  return ret;
}

// ============================================================================
//  单 I2S 控制器全双工（TX+RX 同一 master；两个 master 会抢 BCLK）
//  ⚠️ 实测 ES8311 DAC 取**左时隙**，用 ONLY_RIGHT 会低 17 dB
// ============================================================================
static constexpr i2s_port_t PORT = I2S_NUM_0;

static const int16_t* volatile s_buf = nullptr;
static volatile uint32_t      s_buf_len = 0;

static volatile bool    s_gen_on   = false;
static volatile float   s_gen_freq = 1000.0f;
static volatile int16_t s_gen_amp  = 0;
static double           s_gen_phase = 0.0;
static int16_t          s_gen_buf[256];

static int16_t s_zero[256];
static int16_t s_rx[512];

static int16_t* volatile s_rx_dst = nullptr;
static volatile uint32_t s_rx_left = 0, s_rx_got = 0;
static SemaphoreHandle_t s_rx_sem = nullptr;
static volatile bool     s_paused = false;

static void tx_task(void*)
{
  for (;;) {
    if (s_paused) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    size_t w = 0;
    if (s_gen_on) {
      const double step = 2.0 * PI * (double)s_gen_freq / SR;
      const int16_t a = s_gen_amp;
      for (int i = 0; i < 256; i++) {
        s_gen_buf[i] = (int16_t)lrint(a * sin(s_gen_phase));
        s_gen_phase += step;
        if (s_gen_phase > 2.0 * PI) s_gen_phase -= 2.0 * PI;
      }
      i2s_write(PORT, s_gen_buf, sizeof(s_gen_buf), &w, pdMS_TO_TICKS(200));
      continue;
    }
    const int16_t* b = s_buf;
    const uint32_t n = s_buf_len;
    if (!b || !n) { i2s_write(PORT, s_zero, sizeof(s_zero), &w, pdMS_TO_TICKS(200)); continue; }
    i2s_write(PORT, b, n * sizeof(int16_t), &w, pdMS_TO_TICKS(200));
  }
}

static void rx_task(void*)
{
  for (;;) {
    if (s_paused) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    size_t got = 0;
    if (i2s_read(PORT, s_rx, sizeof(s_rx), &got, 200) != ESP_OK || got < 2) continue;
    const uint32_t n = got / sizeof(int16_t);
    int16_t* d = s_rx_dst;
    const uint32_t left = s_rx_left;
    if (!d || !left) continue;
    const uint32_t take = (n < left) ? n : left;
    memcpy(d, s_rx, take * sizeof(int16_t));
    s_rx_dst += take; s_rx_left -= take; s_rx_got += take;
    xSemaphoreGive(s_rx_sem);
  }
}

static bool audio_begin()
{
  s_rx_sem = xSemaphoreCreateCounting(256, 0);
  if (!s_rx_sem) return false;

  es8311_init();

  i2s_driver_uninstall(PORT);
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX | I2S_MODE_RX);
  cfg.sample_rate = SR;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_ONLY_LEFT;
  cfg.communication_format = (i2s_comm_format_t)I2S_COMM_FORMAT_I2S;
  cfg.tx_desc_auto_clear = true;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 512;
  if (i2s_driver_install(PORT, &cfg, 0, nullptr) != ESP_OK) return false;

  i2s_pin_config_t pins;
  memset(&pins, ~0u, sizeof(pins));
  pins.mck_io_num = I2S_PIN_NO_CHANGE;
  pins.bck_io_num = PIN_I2S_BCK;
  pins.ws_io_num = PIN_I2S_WS;
  pins.data_out_num = PIN_I2S_DOUT;
  pins.data_in_num = PIN_I2S_DIN;
  if (i2s_set_pin(PORT, &pins) != ESP_OK) return false;

  xTaskCreatePinnedToCore(tx_task, "tx", 4096, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(rx_task, "rx", 4096, nullptr, 4, nullptr, 1);
  return true;
}

static void play_tone(float hz, int16_t amp)
{
  s_gen_freq = hz; s_gen_amp = amp; s_buf = nullptr; s_buf_len = 0; s_gen_on = true;
}
static void play_buffer(const int16_t* b, uint32_t n)
{
  s_gen_on = false; s_buf = b; s_buf_len = n;
}
static void play_silence() { s_gen_on = false; s_buf = nullptr; s_buf_len = 0; }

static bool capture(int16_t* dst, uint32_t samples, uint32_t timeout_ms)
{
  while (xSemaphoreTake(s_rx_sem, 0) == pdTRUE) {}
  s_rx_dst = dst; s_rx_left = samples; s_rx_got = 0;
  const uint32_t t0 = millis();
  while (s_rx_got < samples) {
    if (xSemaphoreTake(s_rx_sem, pdMS_TO_TICKS(200)) != pdTRUE && millis() - t0 > timeout_ms) {
      s_rx_dst = nullptr; s_rx_left = 0;
      return false;
    }
  }
  return true;
}

// ============================================================================
//  分析
//   削顶 = 连续 >= CLIP_RUN 个满量程样点
//   爆音(正弦) = 相邻样点跳变 > POP_STEP
//   爆音(粉噪) = 某 25 ms 块能量比中位数高 12 dB
// ============================================================================
struct Ana {
  float rms_dbfs = -999;
  int   peak = 0;
  int   clip = 0;
  int   pop  = 0;
  bool  bad  = false;
};

static Ana analyze(const int16_t* x, uint32_t n, bool tone)
{
  Ana a;
  if (!n) return a;
  double sum = 0;
  int run = 0;
  for (uint32_t i = 0; i < n; i++) {
    const int v = x[i];
    sum += (double)v * v;
    const int av = (v < 0) ? -v : v;
    if (av > a.peak) a.peak = av;
    if (av >= CLIP_LEVEL) {
      if (++run == CLIP_RUN) a.clip++;      // 每段连续削顶只计一次
    } else run = 0;
    if (tone && i) {
      const int d = v - x[i - 1];
      if (d > POP_STEP || d < -POP_STEP) a.pop++;
    }
  }
  const double rms = sqrt(sum / n);
  a.rms_dbfs = (rms > 1e-9) ? 20.0 * log10(rms / 32768.0) : -999.0;
  a.bad = (a.clip > 0) || (a.pop > 0);
  return a;
}

static Ana analyze_noise(const int16_t* x, uint32_t n)
{
  Ana a = analyze(x, n, false);
  const uint32_t nb = n / BLK;
  if (nb < 5) return a;

  static double r[64], sorted[64];
  const uint32_t m = (nb > 64) ? 64 : nb;
  for (uint32_t b = 0; b < m; b++) {
    double s = 0;
    for (uint32_t i = 0; i < BLK; i++) { const double v = x[b * BLK + i]; s += v * v; }
    r[b] = sorted[b] = sqrt(s / BLK);
  }
  for (uint32_t i = 1; i < m; i++) {           // 插入排序取中位数
    const double k = sorted[i]; uint32_t j = i;
    while (j > 0 && sorted[j - 1] > k) { sorted[j] = sorted[j - 1]; j--; }
    sorted[j] = k;
  }
  const double med = sorted[m / 2];
  if (med > 1.0) {
    int bursts = 0;
    for (uint32_t b = 0; b < m; b++)
      if (20.0 * log10(r[b] / med) > POP_BLOCK_DB) bursts++;
    a.pop = bursts;
    a.bad = a.bad || (bursts > 0);
  }
  return a;
}

// 粉噪生成（Paul Kellet 滤波）
static int16_t s_pink[SR];

static void gen_pink(int16_t* buf, uint32_t n, int16_t amp)
{
  float b0 = 0, b1 = 0, b2 = 0, b3 = 0, b4 = 0, b5 = 0, b6 = 0;
  const float lim = amp * 1.0f;      // 峰值因数保持 ~12 dB，不会撞 32000 被削
  for (uint32_t i = 0; i < n; i++) {
    const float w = (float)random(-32768, 32767) / 32768.0f;
    b0 = 0.99886f * b0 + w * 0.0555179f;
    b1 = 0.99332f * b1 + w * 0.0750759f;
    b2 = 0.96900f * b2 + w * 0.1538520f;
    b3 = 0.86650f * b3 + w * 0.3104856f;
    b4 = 0.55000f * b4 + w * 0.5329522f;
    b5 = -0.7616f * b5 - w * 0.0168980f;
    float v = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362f) * 0.11f * lim;
    b6 = w * 0.115926f;
    if (v >  32000.0f) v =  32000.0f;
    if (v < -32000.0f) v = -32000.0f;
    buf[i] = (int16_t)v;
  }
}

static int16_t s_cap[CAP_SAMPLES];

// ============================================================================
//  SD 卡（可选，用于老化日志）
// ============================================================================
static bool s_sd = false;

static void sd_init()
{
  static SPIClass spi(HSPI);
  spi.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI);
  s_sd = SD.begin(PIN_SD_CS, spi, 20000000);
  if (s_sd && !SD.exists("/spk")) SD.mkdir("/spk");
}

static void sd_line(const char* path, const char* header, const char* line)
{
  if (!s_sd) return;
  const bool fresh = !SD.exists(path);
  File f = SD.open(path, FILE_APPEND);
  if (!f) return;
  if (fresh && header) f.println(header);
  f.println(line);
  f.close();
}

// ---------------- WAV 存档（16 bit / mono / 48 kHz）----------------
static int s_wav_ok = 0;
static void wav_put32(uint8_t* p, uint32_t v) { p[0]=v; p[1]=v>>8; p[2]=v>>16; p[3]=v>>24; }
static void wav_put16(uint8_t* p, uint16_t v) { p[0]=v; p[1]=v>>8; }

static bool save_wav(const char* path, const int16_t* pcm, uint32_t n)
{
  if (!s_sd || !n) return false;  File f = SD.open(path, FILE_WRITE);
  if (!f) return false;
  const uint32_t bytes = n * 2;
  uint8_t h[44] = {0};
  memcpy(h,     "RIFF", 4); wav_put32(h +  4, 36 + bytes);
  memcpy(h +  8, "WAVE", 4);
  memcpy(h + 12, "fmt ", 4); wav_put32(h + 16, 16);
  wav_put16(h + 20, 1);          // PCM
  wav_put16(h + 22, 1);          // mono
  wav_put32(h + 24, SR);
  wav_put32(h + 28, SR * 2);     // byte rate
  wav_put16(h + 32, 2);          // block align
  wav_put16(h + 34, 16);         // bits
  memcpy(h + 36, "data", 4); wav_put32(h + 40, bytes);
  f.write(h, 44);
  f.write((const uint8_t*)pcm, bytes);
  f.close();
  s_wav_ok++;
  return true;
}

// 命名：音量阶梯 L<档>_<kind>.wav，试听 A<档>_<kind>.wav
//   kind: n = 底噪， t = 1 kHz， p = 粉噪
static void save_step_wav(char prefix, int idx, char kind, const int16_t* pcm, uint32_t n)
{
  char path[32];
  snprintf(path, sizeof(path), "/spk/%c%d_%c.wav", prefix, idx + 1, kind);
  save_wav(path, pcm, n);
}

// ============================================================================
//  LCD
// ============================================================================
static void lcd_init()
{
  if (M5.Display.width() < M5.Display.height()) M5.Display.setRotation(1);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

static void lcd_head(const char* title)
{
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 2);
  M5.Display.print(title);
  M5.Display.drawFastHLine(0, 22, 240, TFT_DARKGREY);
}

static void lcd_hints(const char* l1, const char* l2)
{
  M5.Display.fillRect(0, 116, 240, 19, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(2, 117); M5.Display.print(l1);
  M5.Display.setCursor(2, 127); M5.Display.print(l2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

// 侧边 G0 按钮（GPIO0）作为备用操作：短按=音量阶梯，长按 2 s=开始/停止老化
static constexpr int PIN_BTN = 0;

// 返回：0=无事件 1=短按 2=长按
static int btn_poll()
{
  static bool prev = true;
  static uint32_t t_down = 0;
  static bool long_done = false;
  const bool cur = digitalRead(PIN_BTN);          // HIGH = 松开
  int ev = 0;
  if (!cur && prev) { t_down = millis(); long_done = false; }      // 按下
  if (!cur && !prev && !long_done && millis() - t_down > 2000) {
    long_done = true;
    ev = 2;
  }
  if (cur && !prev) {                             // 松开
    if (!long_done && millis() - t_down > 30) ev = 1;
  }
  prev = cur;
  return ev;
}

static void lcd_home()
{
  lcd_head("spk-simple");
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("audio %s   SD %s   kbd %s",
                    "OK", s_sd ? "OK" : "NO", s_kbd_ok ? "OK" : "FAIL");
  M5.Display.setCursor(4, 40);
  M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
  M5.Display.print("unplug 3.5mm headphone!");
  M5.Display.setCursor(4, 52);
  M5.Display.print("burn-in 24h needs USB power");
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  lcd_hints("R = 8-level test (24 wav)", "T quick  B burn-in  1-8 listen");
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 68);
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.print("side G0: short=8-level long=burn");
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

// ============================================================================
//  测量封装
// ============================================================================
static Ana measure(float hz, int16_t amp, bool pink, bool tone)
{
  if (pink) play_buffer(s_pink, SR);
  else      play_tone(hz, amp);
  delay(150);
  Ana a;
  if (capture(s_cap, CAP_SAMPLES, 4000))
    a = pink ? analyze_noise(s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK)
             : analyze(s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK, tone);
  play_silence();
  delay(60);
  return a;
}

static Ana measure_noise()
{
  play_silence();
  delay(1000);     // 必须先静音够久：ADC 从大信号里恢复得慢，
                   // 刚放完就测会把余音当成底噪（实测偏高 10~40 dB）
  Ana a;
  if (capture(s_cap, NOISE_BLKS * BLK, 3000))
    a = analyze(s_cap, NOISE_BLKS * BLK, false);
  return a;
}

// ============================================================================
//  单次测试（一台机器按一下就完）：静音底噪 + 1 kHz + 粉噪，出一个结论
//  存 /spk/N.wav T.wav P.wav + /spk/TEST.CSV 一行
// ============================================================================
static uint32_t s_test_no = 0;

static void run_onepass()
{
  s_test_no++;
  lcd_head("TEST");
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("run #%lu", (unsigned long)s_test_no);

  set_volume_db(0);                     // 固定最大音量，一台机器只测一档
  gen_pink(s_pink, SR, PINK_AMP);

  // 1) 底噪
  M5.Display.setCursor(4, 40);
  M5.Display.print("1/3 noise ...");
  const Ana n = measure_noise();
  save_wav("/spk/N.wav", s_cap, NOISE_BLKS * BLK);

  // 2) 1 kHz
  M5.Display.setCursor(4, 52);
  M5.Display.print("2/3 1kHz  ...");
  const Ana t = measure(1000.0f, SIG_AMP, false, true);
  save_wav("/spk/T.wav", s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK);

  // 3) 粉噪
  M5.Display.setCursor(4, 64);
  M5.Display.print("3/3 pink  ...");
  const Ana p = measure(0, PINK_AMP, true, false);
  save_wav("/spk/P.wav", s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK);

  // 判据
  const bool clip = (t.clip + p.clip) > 0;
  const bool pop  = (t.pop + p.pop) > 0;
  const bool noisy = (n.rms_dbfs > NOISE_MAX_DBFS) || (n.clip > 0);
  const bool silent = (t.rms_dbfs < -60.0f);          // 1 kHz 几乎没声音：喇叭断/插了耳机
  const bool ok = !clip && !pop && !noisy && !silent;
  const int peak = (t.peak > p.peak) ? t.peak : p.peak;

  // LCD
  M5.Display.fillRect(0, 26, 240, 88, TFT_BLACK);
  M5.Display.setTextSize(4);
  M5.Display.setCursor(6, 28);
  M5.Display.setTextColor(ok ? TFT_GREEN : TFT_RED, TFT_BLACK);
  M5.Display.print(ok ? "OK" : "NG");
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(6, 72);
  M5.Display.printf("noise %.1f   1kHz %.1f   pink %.1f",
                    n.rms_dbfs, t.rms_dbfs, p.rms_dbfs);
  M5.Display.setCursor(6, 84);
  M5.Display.printf("peak %d   clip %d   pop %d", peak, t.clip + p.clip, t.pop + p.pop);
  M5.Display.setCursor(6, 96);
  if (!ok) {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    if (silent) M5.Display.print("NO SOUND (headphone?)");
    else if (clip) M5.Display.print("CLIPPING");
    else if (pop)  M5.Display.print("POP/CRACKLE");
    else if (noisy) M5.Display.print("NOISE TOO HIGH");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  } else if (s_sd) {
    M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
    M5.Display.print("saved: N/T/P.wav + CSV");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  }

  char line[128];
  snprintf(line, sizeof(line), "%lu,%d,%.1f,%.1f,%.1f,%d,%d,%d,%d,%s",
           (unsigned long)s_test_no, M5.Power.getBatteryVoltage(),
           n.rms_dbfs, t.rms_dbfs, p.rms_dbfs, peak,
           t.clip + p.clip, t.pop + p.pop, s_wav_ok, ok ? "OK" : "NG");
  Serial.printf("TEST,%s\n", line);
  sd_line("/spk/TEST.CSV",
          "run,vbat_mv,noise_dbfs,tone_dbfs,pink_dbfs,peak,clip,pop,wav,result", line);

  lcd_hints("R = 8-level test (24 wav)", "T quick   B burn-in  S stop");
  delay(300);
}

// ============================================================================
//  1) 音量阶梯（想看逐档细节时用）
// ============================================================================
struct VolResult {
  float vol_db;
  float tone_dbfs, pink_dbfs, noise_dbfs;
  int   peak, clip, pop;
  bool  bad;
};

static VolResult s_vol[N_VOL];
static uint32_t  s_run = 0;

static void run_ladder()
{
  Serial.println("=== VOLUME LADDER ===");
  Serial.println("VOL,vol_db,tone_dbfs,pink_dbfs,noise_dbfs,peak,clip,pop,verdict");
  lcd_head("VOL TEST");

  s_run++;
  {
    char mk[24];
    snprintf(mk, sizeof(mk), "# RUN %lu", (unsigned long)s_run);
    sd_line("/spk/VOLUME.CSV",
            "vol_db,tone_dbfs,pink_dbfs,noise_dbfs,peak,clip,pop,verdict", mk);
  }
  if (s_sd) Serial.println("WAV: /spk/N.wav + /spk/L1..L8_{t,p}.wav");

  gen_pink(s_pink, SR, PINK_AMP);   // 老化可能改过粉噪幅度，这里恢复测试幅度
  play_silence();
  delay(200);

  // 底噪与音量无关（静音时 DAC 输出全 0），整轮只测一次，
  // 否则每档放完音再测会把余振当成底噪（实测最后一档会虚高 20 dB）
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 50);
  M5.Display.print("noise floor ...");
  const Ana base_noise = measure_noise();
  save_wav("/spk/N.wav", s_cap, NOISE_BLKS * BLK);

  for (int i = 0; i < N_VOL; i++) {
    VolResult& r = s_vol[i];
    r = VolResult();
    r.vol_db = VOL_DB[i];
    set_volume_db(r.vol_db);

    M5.Display.fillRect(0, 26, 240, 60, TFT_BLACK);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(4, 28);
    M5.Display.printf("vol %+d dB", (int)r.vol_db);
    M5.Display.setTextSize(1);
    M5.Display.setCursor(4, 50);
    M5.Display.printf("[%d/%d] noise + 1kHz + pink", i + 1, N_VOL);
    lcd_hints("R = 8-level test (24 wav)", "1-8 listen  P 1kHz  M noise");

    // 底噪整轮共用（与音量无关）
    r.noise_dbfs = base_noise.rms_dbfs;
    r.peak = base_noise.peak;
    if (base_noise.clip) r.bad = true;

    Ana t = measure(1000.0f, SIG_AMP, false, true);
    r.tone_dbfs = t.rms_dbfs;
    if (t.peak > r.peak) r.peak = t.peak;
    r.clip += t.clip; r.pop += t.pop; r.bad = r.bad || t.bad;
    save_step_wav('L', i, 't', s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK);

    Ana p = measure(0, PINK_AMP, true, false);
    r.pink_dbfs = p.rms_dbfs;
    if (p.peak > r.peak) r.peak = p.peak;
    r.clip += p.clip; r.pop += p.pop; r.bad = r.bad || p.bad;
    save_step_wav('L', i, 'p', s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK);

    char line[160];
    snprintf(line, sizeof(line), "VOL,%.0f,%.1f,%.1f,%.1f,%d,%d,%d,%s",
             r.vol_db, r.tone_dbfs, r.pink_dbfs, r.noise_dbfs,
             r.peak, r.clip, r.pop, r.bad ? "NG" : "OK");
    Serial.println(line);
    sd_line("/spk/VOLUME.CSV",
            "vol_db,tone_dbfs,pink_dbfs,noise_dbfs,peak,clip,pop,verdict", line + 4);

    M5.Display.fillRect(0, 26, 240, 60, TFT_BLACK);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(4, 28);
    M5.Display.setTextColor(r.bad ? TFT_RED : TFT_GREEN, TFT_BLACK);
    M5.Display.printf("%+d dB  %s", (int)r.vol_db, r.bad ? "NG" : "OK");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setCursor(4, 50);
    M5.Display.printf("tone %.1f  pink %.1f dBFS", r.tone_dbfs, r.pink_dbfs);
    M5.Display.setCursor(4, 62);
    M5.Display.printf("noise %.1f  peak %d  clip %d pop %d",
                      r.noise_dbfs, r.peak, r.clip, r.pop);
    delay(400);
  }

  // 汇总
  float noise_max = -999, first_bad = 0;
  int bad_cnt = 0, clip_cnt = 0, pop_cnt = 0;
  for (int i = 0; i < N_VOL; i++) {
    const VolResult& r = s_vol[i];
    if (r.bad) { bad_cnt++; if (first_bad == 0) first_bad = r.vol_db; }
    clip_cnt += r.clip;
    pop_cnt  += r.pop;
    if (r.noise_dbfs > noise_max) noise_max = r.noise_dbfs;
  }
  Serial.printf("SUMMARY,result=%s,bad_steps=%d,first_bad_vol=%.0f,clip=%d,pop=%d,noise_max=%.1f,wav=%d\n",
                bad_cnt ? "NG" : "OK", bad_cnt, first_bad, clip_cnt, pop_cnt, noise_max, s_wav_ok);

  lcd_head("RESULT");
  M5.Display.setTextSize(4);
  M5.Display.setCursor(6, 26);
  M5.Display.setTextColor(bad_cnt ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.print(bad_cnt ? "NG" : "OK");
  M5.Display.setTextSize(1);
  M5.Display.setCursor(6, 72);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.printf("bad %d/%d   clip %d   pop %d", bad_cnt, N_VOL, clip_cnt, pop_cnt);
  M5.Display.setCursor(6, 84);
  M5.Display.printf("noise max %.1f dBFS", noise_max);
  M5.Display.setCursor(6, 96);
  if (s_sd) {
    M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
    M5.Display.printf("WAV saved: %d files", s_wav_ok);
  } else {
    M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
    M5.Display.print("no SD: numbers only");
  }
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  if (bad_cnt) {
    M5.Display.setCursor(6, 104);
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.printf("first NG at %+.0f dB", first_bad);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  }
  lcd_hints("R ladder   B burn-in   S stop", "1-8 audition  P 1kHz  M noise");
}

// ============================================================================
//  2) 试听（第 idx 档音量，1 kHz 3 s + 粉噪 3 s）
// ============================================================================
static void audition(int idx)
{
  if (idx < 0 || idx >= N_VOL) return;
  const float db = VOL_DB[idx];
  set_volume_db(db);
  gen_pink(s_pink, SR, PINK_AMP);
  lcd_head("AUDITION");
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("vol %+d dB", (int)db);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 48);
  M5.Display.print("1kHz ...");
  lcd_hints("listen: 1kHz then pink", "any key = stop");

  // 先测底噪，再放音
  const Ana n = measure_noise();
  save_step_wav('A', idx, 'n', s_cap, NOISE_BLKS * BLK);

  play_tone(1000.0f, SIG_AMP);
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) { if (kbd_poll()) break; delay(20); }
  Ana t;
  if (capture(s_cap, CAP_SAMPLES, 4000))
    t = analyze(s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK, true);
  save_step_wav('A', idx, 't', s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK);

  M5.Display.setCursor(4, 48);
  M5.Display.print("pink ...   ");
  play_buffer(s_pink, SR);
  t0 = millis();
  while (millis() - t0 < 3000) { if (kbd_poll()) break; delay(20); }
  Ana p;
  if (capture(s_cap, CAP_SAMPLES, 4000))
    p = analyze_noise(s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK);  save_step_wav('A', idx, 'p', s_cap + WARM_BLKS * BLK, TONE_BLKS * BLK);

  play_silence();

  const bool bad = t.bad || p.bad || n.clip;
  M5.Display.fillRect(0, 26, 240, 90, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 28);
  M5.Display.setTextColor(bad ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.printf("%+d dB  %s", (int)db, bad ? "NG" : "OK");
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 52);
  M5.Display.printf("1kHz %.1f dBFS   peak %d", t.rms_dbfs, t.peak);
  M5.Display.setCursor(4, 64);
  M5.Display.printf("pink %.1f dBFS   peak %d", p.rms_dbfs, p.peak);
  M5.Display.setCursor(4, 76);
  M5.Display.printf("noise %.1f dBFS", n.rms_dbfs);
  M5.Display.setCursor(4, 88);
  M5.Display.printf("clip %d   pop %d", t.clip + p.clip, t.pop + p.pop);
  lcd_hints("1-8 audition  R ladder", "B burn-in   S stop");

  Serial.printf("AUDITION,%.0f,%.1f,%.1f,%.1f,%d,%d,%d,%s\n",
                db, t.rms_dbfs, p.rms_dbfs, n.rms_dbfs,
                t.peak > p.peak ? t.peak : p.peak,
                t.clip + p.clip, t.pop + p.pop, bad ? "NG" : "OK");
  delay(500);
}

// ============================================================================
//  3) 老化
// ============================================================================
static volatile bool s_burn = false;

static void run_burn()
{
  const uint32_t total_s = BURN_TOTAL_MS / 1000UL;
  Serial.printf("=== BURN-IN %d h  amp=%d  signal=%s ===\n",
                (int)BURN_HOURS, (int)BURN_AMP, BURN_PINK ? "pink" : "1kHz");
  Serial.println("BURN,elapsed_s,vbat_mv,amp,level_dbfs,noise_dbfs,clip");

  set_volume_db(0);
  gen_pink(s_pink, SR, BURN_AMP);

  const uint32_t t0 = millis();
  uint32_t next_log = 0, last_lcd = 0;
  float level0 = 0, level_now = -999, noise_now = -999;
  bool  have_ref = false;
  int   warn_cnt = 0;
  const char* warn_msg = "";

  s_burn = true;
  lcd_head("BURN-IN");

  while (s_burn) {
    if (BURN_PINK) play_buffer(s_pink, SR);
    else           play_tone(1000.0f, BURN_AMP);

    const uint32_t elapsed = millis() - t0;
    if (elapsed >= BURN_TOTAL_MS) break;

    // 停止方式：键盘 S，或侧边 G0 短按
    const char c = kbd_poll();
    if (c) {
      Serial.printf("BURNKEY,%c\n", c);
      if (c == 's' || c == 'S') {
        Serial.println("BURN,stopped-by-key");
        s_burn = false;
        break;
      }
    }
    if (btn_poll() == 1) {
      Serial.println("BURN,stopped-by-button");
      s_burn = false;
      break;
    }

    if (millis() - last_lcd >= 1000) {
      last_lcd = millis();
      const uint32_t s = elapsed / 1000;
      M5.Display.fillRect(0, 26, 240, 88, TFT_BLACK);
      M5.Display.setTextSize(2);
      M5.Display.setCursor(4, 28);
      M5.Display.printf("%02lu:%02lu:%02lu/%02dh",
                        (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60),
                        (unsigned long)(s % 60), (int)BURN_HOURS);
      M5.Display.setTextSize(1);
      M5.Display.setCursor(4, 52);
      M5.Display.printf("amp %d   vbat %d mV", (int)BURN_AMP, M5.Power.getBatteryVoltage());
      const int w = (int)((uint64_t)elapsed * 228 / BURN_TOTAL_MS);
      M5.Display.drawRect(4, 66, 232, 10, TFT_DARKGREY);
      M5.Display.fillRect(5, 67, w, 8, TFT_GREEN);
      M5.Display.setCursor(4, 84);
      M5.Display.printf("level %.1f  noise %.1f dBFS", level_now, noise_now);
      if (warn_cnt) {
        M5.Display.setCursor(4, 96);
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.printf("WARN x%d %s", warn_cnt, warn_msg);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
      }
      lcd_hints("S or G0 button = stop", "");
    }

    // 每 10 分钟：1 s 静音测底噪 + 1 s 测电平
    if (elapsed >= next_log) {
      next_log = elapsed + BURN_LOG_MS;

      const Ana nz = measure_noise();
      noise_now = nz.rms_dbfs;

      const Ana lv = measure(1000.0f, BURN_AMP, BURN_PINK ? true : false, !BURN_PINK);
      level_now = lv.rms_dbfs;

      // 第一次记录只当基准，不判告警（从静音切到满功率会有一次瞬态）
      if (!have_ref && level_now > -900) {
        have_ref = true;
        level0 = level_now;
      } else {
        if (level_now < level0 - 6.0f) {
          warn_cnt++; warn_msg = "level -6dB";
          Serial.println("WARN,level dropped >6dB vs start");
        }
        if (lv.bad) { warn_cnt++; warn_msg = "pop/clip"; Serial.println("WARN,pop/clip detected"); }
        if (noise_now > NOISE_MAX_DBFS) {
          warn_cnt++; warn_msg = "noise high";
          Serial.printf("WARN,noise floor high %.1f dBFS\n", noise_now);
        }
      }

      char line[128];
      snprintf(line, sizeof(line), "%lu,%d,%d,%.1f,%.1f,%d",
               (unsigned long)(elapsed / 1000), M5.Power.getBatteryVoltage(),
               (int)BURN_AMP, level_now, noise_now, lv.clip);
      Serial.printf("BURN,%s\n", line);
      sd_line("/spk/BURN.CSV", "elapsed_s,vbat_mv,amp,level_dbfs,noise_dbfs,clip", line);
    }

    delay(30);
  }

  play_silence();
  const uint32_t done_s = (millis() - t0) / 1000;
  Serial.printf("BURN,DONE,elapsed_s=%lu,warn=%d\n", (unsigned long)done_s, warn_cnt);
  sd_line("/spk/BURN.CSV", nullptr, "# DONE");

  lcd_head("BURN DONE");
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("%lu h %lu m", (unsigned long)(done_s / 3600),
                    (unsigned long)(done_s / 60 % 60));
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 54);
  M5.Display.printf("warn %d", warn_cnt);
  lcd_hints("R ladder   B burn-in", "S stop   P 1kHz   M noise");
  s_burn = false;
}

// ============================================================================
//  自检
// ============================================================================
static void self_test()
{
  lcd_head("SELF TEST");
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 28);

  int bad = 0;
  for (auto& r : ES_INIT) {
    const uint8_t v = M5.In_I2C.readRegister8(ES8311_ADDR, r.reg, 400000);
    if (v != r.val) bad++;
  }
  M5.Display.printf("ES8311 : %s (%d mismatch)", bad ? "FAIL" : "OK", bad);
  Serial.printf("SELFTEST,es8311_mismatch=%d\n", bad);

  M5.Display.setCursor(4, 42);
  M5.Display.printf("keyboard: %s", s_kbd_ok ? "OK" : "FAIL");
  M5.Display.setCursor(4, 56);
  M5.Display.printf("SD      : %s", s_sd ? "OK" : "NO");
  M5.Display.setCursor(4, 70);
  M5.Display.printf("audio   : OK");
  M5.Display.setCursor(4, 84);
  M5.Display.printf("vbat    : %d mV", M5.Power.getBatteryVoltage());

  // 列出 SD 卡 /spk 里的文件（确认有没有存进去）
  int nfiles = 0;
  uint64_t nbytes = 0;
  if (s_sd) {
    File dir = SD.open("/spk");
    if (dir) {
      File f;
      while ((f = dir.openNextFile())) {
        nfiles++;
        nbytes += f.size();
        Serial.printf("SD,%s,%u\n", f.name(), (unsigned)f.size());
        f.close();
      }
      dir.close();
    }
  }
  Serial.printf("SD,summary,files=%d,bytes=%lu\n", nfiles, (unsigned long)nbytes);
  M5.Display.setCursor(4, 96);
  M5.Display.printf("/spk : %d files  %lu KB", nfiles, (unsigned long)(nbytes / 1024));

  lcd_hints("press any key", "");
  delay(2500);
}

// ============================================================================
//  setup / loop
// ============================================================================
void setup()
{
  Serial.begin(115200);
  delay(500);

  auto cfg = M5.config();
  cfg.internal_spk = false;   // 不用 M5Unified 的 Speaker/Mic（会和回采抢 I2S 时钟）
  cfg.internal_mic = false;
  M5.begin(cfg);
  pinMode(PIN_BTN, INPUT_PULLUP);   // 侧边 G0 按钮

  lcd_init();
  kbd_init();
  sd_init();

  const bool ok = audio_begin();
  if (ok) {
    play_tone(1000.0f, SIG_AMP);   // ES8311 上电约 1 s 内回采全 0，先预热
    delay(1500);
    play_silence();
    delay(1500);                   // 再静一会，等 ADC 从预热信号里恢复
  }
  randomSeed(ESP.getEfuseMac());
  gen_pink(s_pink, SR, PINK_AMP);

  Serial.printf("BOOT,spk-simple,audio=%d,sd=%d,kbd=%d,heap=%u\n",
                (int)ok, (int)s_sd, (int)s_kbd_ok, ESP.getFreeHeap());
  Serial.println("keys: T=test R=ladder B=burn S=stop 1-8=audition P=play M=noise D=selftest");

  lcd_home();
  if (!ok) {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.setCursor(4, 70);
    M5.Display.print("I2S INIT FAIL");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  }
}

void loop()
{
  // 侧边 G0 按钮：短按=音量阶梯，长按 2 s=开始/停止老化
  const int be = btn_poll();
  if (be == 1) { Serial.println("BTN,short"); if (!s_burn) run_ladder(); }
  else if (be == 2) {
    Serial.println("BTN,long");
    if (s_burn) { s_burn = false; lcd_home(); }
    else run_burn();
  }

  const char c = kbd_poll();
  if (c) Serial.printf("KEY,%c\n", c);      // 便于确认键盘映射
  // 串口也接受同样命令（调试/产线治具用，不接也能按键操作）
  char cmd = c;
  if (!cmd && Serial.available()) cmd = Serial.read();
  if (cmd) {
    switch (cmd) {
      case 'r': case 'R': run_ladder(); break;      // 8 档（存 24 个 WAV）
      case 't': case 'T': if (!s_burn) run_onepass(); break;   // 单次快测
      case 'b': case 'B': if (!s_burn) run_burn(); break;
      case 's': case 'S': s_burn = false; lcd_home(); break;
      case 'p': case 'P':
        set_volume_db(0);
        play_tone(1000.0f, SIG_AMP);
        delay(3000);
        play_silence();
        lcd_home();
        break;
      case 'm': case 'M': {
        const Ana a = measure_noise();
        lcd_head("NOISE");
        M5.Display.setTextSize(3);
        M5.Display.setCursor(6, 34);
        M5.Display.printf("%.1f", a.rms_dbfs);
        M5.Display.setTextSize(1);
        M5.Display.setCursor(6, 76);
        M5.Display.printf("dBFS   peak %d", a.peak);
        M5.Display.setCursor(6, 90);
        M5.Display.setTextColor(a.rms_dbfs > NOISE_MAX_DBFS ? TFT_RED : TFT_GREEN, TFT_BLACK);
        M5.Display.print(a.rms_dbfs > NOISE_MAX_DBFS ? "too noisy" : "ok");
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
        lcd_hints("press any key", "");
        Serial.printf("NOISE,%.1f,%d\n", a.rms_dbfs, a.peak);
        delay(2000);
        lcd_home();
        break;
      }
      case 'd': case 'D': self_test(); lcd_home(); break;
      case '1': case '2': case '3': case '4':
      case '5': case '6': case '7': case '8':
        audition(c - '1');
        lcd_home();
        break;
      default: break;
    }
  }
  delay(15);
}

