#include "ui_input.h"
#include <Arduino.h>
#include <M5Unified.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
//  TCA8418 键盘 (I2C 0x34, 7x8 矩阵)
// ============================================================================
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
  w(0x01, 0x00);
  w(0x23, 0x00); w(0x24, 0x00); w(0x25, 0x00);
  w(0x1D, 0x7F);                               // 7 行
  w(0x1E, 0xFF);                               // 8 列
  w(0x1F, 0x00);
  w(0x20, 0x00); w(0x21, 0x00); w(0x22, 0x00); // 关未用 COL8/9 GPI 事件, 防幽灵键
  w(0x29, 0x00); w(0x2A, 0x00); w(0x2B, 0x00); // 开硬件去抖
  w(0x01, 0x01);                               // 仅开按键 FIFO 中断
  s_kbd_ok = (M5.In_I2C.readRegister8(TCA_ADDR, 0x01, 400000) != 0xFF);

  const uint8_t cnt = M5.In_I2C.readRegister8(TCA_ADDR, 0x03, 400000) & 0x0F;
  for (uint8_t i = 0; i < cnt; i++) {
    (void)M5.In_I2C.readRegister8(TCA_ADDR, 0x04, 400000);
  }
  M5.In_I2C.writeRegister8(TCA_ADDR, 0x02, 0x01, 400000);
}

void ui_init()
{
  if (M5.Display.width() < M5.Display.height()) M5.Display.setRotation(1);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  pinMode(PIN_BTN, INPUT_PULLUP);
  kbd_init();
}

bool ui_kbd_ok() { return s_kbd_ok; }

char ui_kbd_poll()
{
  if (!s_kbd_ok) return 0;
  const uint8_t st = M5.In_I2C.readRegister8(TCA_ADDR, 0x02, 400000);
  if (!(st & 0x01)) return 0;

  char ret = 0;
  const uint8_t cnt = M5.In_I2C.readRegister8(TCA_ADDR, 0x03, 400000) & 0x0F;
  for (uint8_t i = 0; i < cnt; i++) {
    const uint8_t ev = M5.In_I2C.readRegister8(TCA_ADDR, 0x04, 400000);
    const bool press = (ev & 0x80) != 0;
    const int  code  = (ev & 0x7F) - 1;
    if (code < 0) continue;
    const int row = code / 10;
    const int col = code % 10;
    if (row > 6 || col > 7) continue;
    const int mc = row * 2 + (col > 3 ? 1 : 0);
    const int mr = (col + 4) % 4;
    if (mc > 13 || mr > 3) continue;
    if (press) {
      const char c = KEYMAP[mr][mc];
      if (c) ret = c;
    }
  }
  M5.In_I2C.writeRegister8(TCA_ADDR, 0x02, 0x01, 400000);
  return ret;
}

int ui_btn_poll()
{
  static bool     prev      = true;
  static uint32_t t_down    = 0;
  static bool     long_done = false;
  const bool cur = digitalRead(PIN_BTN); // HIGH = 松开
  int ev = 0;
  if (!cur && prev) { t_down = millis(); long_done = false; }
  if (!cur && !prev && !long_done && (millis() - t_down >= 2000)) {
    long_done = true;
    ev = 2;
  }
  if (cur && !prev) {
    if (!long_done && (millis() - t_down >= 30)) ev = 1;
  }
  prev = cur;
  return ev;
}

char ui_serial_poll()
{
  static bool   in_at = false;
  static char   at_buf[32];
  static size_t at_len = 0;

  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (in_at) {
      if (ch == '\r' || ch == '\n') {
        at_buf[at_len] = '\0';
        in_at  = false;
        at_len = 0;
        if (strcmp(at_buf, "PING") == 0) {
          Serial.printf("PONG,fw=%s,vbat=%ld\n", FW_VERSION, (long)M5.Power.getBatteryVoltage());
        }
      } else if (at_len + 1 < sizeof(at_buf)) {
        at_buf[at_len++] = ch;
      }
      continue;
    }
    if (ch == '@') {
      in_at  = true;
      at_len = 0;
      continue;
    }
    if (ch == '\r' || ch == '\n' || ch == ' ' || ch == '\t') continue;
    return ch;
  }
  return 0;
}

const char* ui_sig_name(QcSignalMode m)
{
  switch (m) {
    case QC_SIG_1KHZ_STD: return "1kHz STD";
    case QC_SIG_1KHZ_MAX: return "1kHz MAX";
    case QC_SIG_SWEEP:    return "SWEEP";
    default:              return "1kHz STD";
  }
}

const char* ui_sig_short(QcSignalMode m)
{
  switch (m) {
    case QC_SIG_1KHZ_STD: return "1kHz_STD";
    case QC_SIG_1KHZ_MAX: return "1kHz_MAX";
    case QC_SIG_SWEEP:    return "SWEEP";
    default:              return "1kHz_STD";
  }
}

const char* ui_sig_desc(QcSignalMode m)
{
  switch (m) {
    case QC_SIG_1KHZ_STD: return "1kHz amp=20000 (-4.3dBFS ~0.22W)";
    case QC_SIG_1KHZ_MAX: return "1kHz amp=30000 (-0.8dBFS ~0.49W)";
    case QC_SIG_SWEEP:    return "300Hz-4kHz sweep (amp=20000)";
    default:              return "1kHz amp=20000 (-4.3dBFS ~0.22W)";
  }
}

int16_t ui_sig_amp(QcSignalMode m)
{
  switch (m) {
    case QC_SIG_1KHZ_MAX: return (int16_t)QC_AMP_MAX;
    case QC_SIG_1KHZ_STD:
    case QC_SIG_SWEEP:
    default:              return (int16_t)QC_AMP_STD;
  }
}

static void draw_head(const char* title, const char* right_tag)
{
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 2);
  M5.Display.print(title);
  if (right_tag && right_tag[0]) {
    M5.Display.setTextSize(1);
    M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
    const int tw = (int)strlen(right_tag) * 6;
    M5.Display.setCursor(236 - tw, 6);
    M5.Display.print(right_tag);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  }
  M5.Display.drawFastHLine(0, 21, 240, TFT_DARKGREY);
}

static void draw_hints(const char* l1, const char* l2)
{
  M5.Display.fillRect(0, 116, 240, 19, TFT_BLACK);
  M5.Display.drawFastHLine(0, 115, 240, TFT_DARKGREY);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(4, 117); M5.Display.print(l1);
  M5.Display.setCursor(4, 127); M5.Display.print(l2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

static void draw_power_line(int y)
{
  const int32_t mv  = M5.Power.getBatteryVoltage();
  const int32_t pct = M5.Power.getBatteryLevel();
  M5.Display.fillRect(4, y, 232, 10, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(mv < 3500 ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.setCursor(4, y);
  M5.Display.printf("BAT: %ld mV (%ld%%)  Ramp:%dms", (long)mv, (long)pct, (int)RAMP_MS);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

void ui_home(bool audio_ok, QcSignalMode sig)
{
  draw_head("SPK QC PLAY", FW_VERSION);

  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("AUD:%s  KBD:%s  8-STEP PLAYBACK",
                    audio_ok ? "OK" : "NG", s_kbd_ok ? "OK" : "NG");

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
  M5.Display.setCursor(4, 41);
  M5.Display.printf("SIG: %s", ui_sig_name(sig));

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(4, 62);
  M5.Display.print(ui_sig_desc(sig));

  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.setCursor(4, 75);
  M5.Display.print("Steps: -30 -25 -20 -15 -10 -6 -3 0dB");

  draw_power_line(88);

  M5.Display.setCursor(4, 101);
  if (!audio_ok) {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.print("ERROR: I2S / ES8311 INIT FAIL");
  } else {
    M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
    M5.Display.print("Ext MIC/SPL mode | Unplug 3.5mm HP");
  }
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);

  draw_hints("T / G0 = Auto 8-Step (~10s)", "1-8 = Hold Step   W = Signal");
}

void ui_home_refresh_power()
{
  draw_power_line(88);
}

static void draw_step_blocks(int y, int active_idx, bool is_auto, bool playing)
{
  const int gap = 3;
  const int bw  = (232 - gap * (N_VOL - 1)) / N_VOL;
  for (int i = 0; i < N_VOL; i++) {
    const int x = 4 + i * (bw + gap);
    uint16_t col = TFT_DARKGREY;
    if (i == active_idx) {
      col = playing ? TFT_GREEN : TFT_YELLOW;
    } else if (is_auto && i < active_idx) {
      col = 0x03E0; // 深绿: 已完成档位
    }
    M5.Display.fillRect(x, y, bw, 10, col);
  }
}

void ui_step_screen(bool is_auto, int step_idx, bool playing, QcSignalMode sig, uint8_t dac_reg)
{
  char tag[16];
  snprintf(tag, sizeof(tag), "STEP %d/%d", step_idx + 1, N_VOL);
  draw_head(is_auto ? "AUTO 8-STEP" : "HOLD STEP", tag);

  // 大号当前分贝档位, 方便看外接声级计同时扫一眼屏幕
  M5.Display.setTextSize(4);
  M5.Display.setTextColor(playing ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
  M5.Display.setCursor(6, 28);
  M5.Display.printf("%+3d dB", (int)VOL_DB[step_idx]);

  // 右上状态标识
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(playing ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
  M5.Display.setCursor(184, 34);
  M5.Display.print(playing ? (is_auto ? "PLAY" : "HOLD") : "GAP");

  // 8 格档位指示条
  draw_step_blocks(68, step_idx, is_auto, playing);

  // 寄存器与信号信息 (用于核对多台机驱动完全一致)
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.setCursor(4, 84);
  M5.Display.printf("SIG:%s  DAC:0x%02X  amp:%d",
                    ui_sig_name(sig), (unsigned)dac_reg, (int)ui_sig_amp(sig));

  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(4, 98);
  M5.Display.print(ui_sig_desc(sig));
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);

  if (is_auto) {
    draw_hints("S / Space / G0 = Stop", "Auto stepping -30dB -> 0dB");
  } else {
    draw_hints("1-8 / +/- = Step   W = Signal", "S / Space / G0 = Stop   T = Auto");
  }
}

void ui_ladder_done(QcSignalMode sig)
{
  draw_head("8-STEP DONE", ui_sig_name(sig));

  M5.Display.setTextSize(3);
  M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
  M5.Display.setCursor(6, 28);
  M5.Display.print("8/8 DONE");

  draw_step_blocks(64, N_VOL, true, true);

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.setCursor(4, 82);
  M5.Display.print(ui_sig_desc(sig));

  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(4, 96);
  M5.Display.printf("Play:%dms  Gap:%dms  Ramp:%dms",
                    (int)STEP_PLAY_MS, (int)STEP_GAP_MS, (int)RAMP_MS);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);

  draw_hints("T / G0 = Repeat 8-Step   1-8 = Hold", "W = Signal   Any key = Home");
}
