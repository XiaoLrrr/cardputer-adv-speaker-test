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

const char* ui_burn_mode_name(BurnSignalMode m)
{
  switch (m) {
    case BURN_SIG_PINK:  return "PINK6dB";
    case BURN_SIG_SWEEP: return "SWEEP";
    case BURN_SIG_1KHZ:  return "1kHz";
    default:             return "PINK6dB";
  }
}

const char* ui_burn_mode_desc(BurnSignalMode m)
{
  switch (m) {
    case BURN_SIG_PINK:  return "300Hz-6kHz 6dB CF (~0.26W)";
    case BURN_SIG_SWEEP: return "300Hz-4kHz sweep  (~0.45W)";
    case BURN_SIG_1KHZ:  return "1kHz sine wave    (~0.45W)";
    default:             return "300Hz-6kHz 6dB CF (~0.26W)";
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
  M5.Display.printf("BAT: %ld mV (%ld%%)   USB >= 1A", (long)mv, (long)pct);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

void ui_home(bool audio_ok, BurnSignalMode burn_mode)
{
  draw_head("SPK BURN-IN", FW_VERSION);

  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("AUD:%s  KBD:%s  TARGET:",
                    audio_ok ? "OK" : "NG", s_kbd_ok ? "OK" : "NG");
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  if (BURN_HOURS > 0) M5.Display.printf(" %dh", (int)BURN_HOURS);
  else                M5.Display.print(" INF");

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
  M5.Display.setCursor(4, 42);
  M5.Display.printf("MODE: %s", ui_burn_mode_name(burn_mode));

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(4, 64);
  M5.Display.print(ui_burn_mode_desc(burn_mode));

  draw_power_line(80);

  M5.Display.setCursor(4, 96);
  if (!audio_ok) {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.print("ERROR: I2S / ES8311 INIT FAIL");
  } else {
    M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
    M5.Display.print("Unplug 3.5mm headphone before start");
  }
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);

  draw_hints("B / G0(short) = Start burn-in", "W = Switch signal (PINK/SWEEP/1kHz)");
}

void ui_home_refresh_power()
{
  draw_power_line(80);
}

void ui_burn_screen(BurnSignalMode burn_mode, uint64_t elapsed_ms, uint64_t total_ms, bool redraw_frame)
{
  if (redraw_frame) {
    draw_head("BURNING", ui_burn_mode_name(burn_mode));
    draw_hints("S or G0(hold 2s) = Stop burn-in", "Keep USB power >= 1A connected");
  }

  const uint64_t s = elapsed_ms / 1000ULL;
  const unsigned long hh = (unsigned long)(s / 3600ULL);
  const unsigned long mm = (unsigned long)((s / 60ULL) % 60ULL);
  const unsigned long ss = (unsigned long)(s % 60ULL);

  M5.Display.fillRect(0, 24, 240, 88, TFT_BLACK);

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
  M5.Display.setCursor(4, 28);
  if (total_ms > 0) {
    M5.Display.printf("%02lu:%02lu:%02lu/%02dh", hh, mm, ss, (int)BURN_HOURS);
  } else {
    M5.Display.printf("%02lu:%02lu:%02lu/INF", hh, mm, ss);
  }

  // 进度条
  M5.Display.drawRect(4, 54, 232, 12, TFT_DARKGREY);
  int bar_w = 0;
  int pct_done = 0;
  if (total_ms > 0) {
    bar_w = (int)((elapsed_ms * 228ULL) / total_ms);
    if (bar_w > 228) bar_w = 228;
    pct_done = (int)((elapsed_ms * 100ULL) / total_ms);
    if (pct_done > 100) pct_done = 100;
  } else {
    // 无限模式: 流动指示条
    bar_w = (int)(((s % 60ULL) + 1ULL) * 228ULL / 60ULL);
  }
  M5.Display.fillRect(6, 56, bar_w, 8, TFT_GREEN);

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.setCursor(4, 72);
  if (total_ms > 0) {
    M5.Display.printf("Progress: %d%%   %s", pct_done, ui_burn_mode_name(burn_mode));
  } else {
    M5.Display.printf("Continuous   %s", ui_burn_mode_name(burn_mode));
  }

  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(4, 85);
  M5.Display.print(ui_burn_mode_desc(burn_mode));

  draw_power_line(98);
}

void ui_burn_done(BurnSignalMode burn_mode, uint64_t elapsed_ms, bool completed)
{
  const uint64_t s = elapsed_ms / 1000ULL;
  const unsigned long hh = (unsigned long)(s / 3600ULL);
  const unsigned long mm = (unsigned long)((s / 60ULL) % 60ULL);
  const unsigned long ss = (unsigned long)(s % 60ULL);

  draw_head(completed ? "BURN DONE" : "BURN STOP", ui_burn_mode_name(burn_mode));

  M5.Display.setTextSize(3);
  M5.Display.setTextColor(completed ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
  M5.Display.setCursor(4, 28);
  M5.Display.print(completed ? "COMPLETE" : "STOPPED");

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 60);
  M5.Display.printf("%02lu:%02lu:%02lu", hh, mm, ss);

  draw_power_line(86);

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(4, 100);
  M5.Display.print(ui_burn_mode_desc(burn_mode));
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);

  draw_hints("B / G0(short) = Restart burn-in", "W = Mode   Any key = Home");
}
