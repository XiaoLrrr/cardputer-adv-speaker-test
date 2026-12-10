#include "ui_input.h"
#include "storage.h"
#include <Arduino.h>
#include <M5Unified.h>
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

// 串口命令解析: 以 '@' 开头的一行解析扩展指令 (如 "@LABEL=ALT_A1\n"), 其余单字符即按键指令
char ui_serial_poll()
{
  static bool   in_at   = false;
  static char   at_buf[48];
  static size_t at_len  = 0;

  while (Serial.available()) {
    const char ch = (char)Serial.read();
    if (in_at) {
      if (ch == '\r' || ch == '\n') {
        at_buf[at_len] = '\0';
        in_at  = false;
        at_len = 0;
        if (strncmp(at_buf, "LABEL=", 6) == 0) {
          storage_set_next_label(at_buf + 6);
          Serial.printf("ACK,LABEL=%s\n", at_buf + 6);
        } else if (strncmp(at_buf, "UNIT=", 5) == 0) {
          storage_set_unit_tag(at_buf + 5);
          Serial.printf("ACK,UNIT=%s\n", storage_unit_profile().tag);
        } else if (strcmp(at_buf, "PING") == 0) {
          Serial.printf("PONG,fw=%s,mac=%s,unit=%s\n",
                        FW_VERSION, storage_mac_id(), storage_unit_profile().tag);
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

void ui_head(const char* title, const char* right_tag)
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

void ui_hints(const char* l1, const char* l2)
{
  M5.Display.fillRect(0, 116, 240, 19, TFT_BLACK);
  M5.Display.drawFastHLine(0, 115, 240, TFT_DARKGREY);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.setCursor(2, 117); M5.Display.print(l1);
  M5.Display.setCursor(2, 127); M5.Display.print(l2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
}

void ui_home(bool audio_ok, bool sd_ok, bool ref_loaded, BurnSignalMode burn_mode)
{
  const UnitProfile& up = storage_unit_profile();
  char tag[24];
  snprintf(tag, sizeof(tag), "%s %s", up.tag, storage_mac_id());
  ui_head("SPK QUAL", tag);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 25);
  M5.Display.printf("AUD:%s SD:%s KBD:%s V:%dmV",
                    audio_ok ? "OK" : "NG", sd_ok ? "OK" : "NO",
                    s_kbd_ok ? "OK" : "NG", M5.Power.getBatteryVoltage());

  M5.Display.setCursor(4, 38);
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.printf("UNIT:%s  MIC_CAL:", up.tag);
  if (up.mic_cal_ok) {
    M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
    M5.Display.printf("%.1fdB", up.mic_cal_1k_dbfs);
  } else {
    M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
    M5.Display.print("NONE(C)");
  }

  M5.Display.setCursor(4, 51);
  M5.Display.setTextColor(ref_loaded ? TFT_GREEN : TFT_LIGHTGREY, TFT_BLACK);
  M5.Display.printf("REF:%s  BURN:%s",
                    ref_loaded ? "OK" : "NO(G)",
                    ui_burn_mode_name(burn_mode));

  M5.Display.setCursor(4, 67);
  M5.Display.setTextColor(TFT_YELLOW, TFT_BLACK);
  M5.Display.print("1) Unplug 3.5mm headphone!");
  M5.Display.setCursor(4, 79);
  M5.Display.print("2) U=OEM/GOERTEK/AAC  C=MicCal");

  M5.Display.setCursor(4, 95);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.print("G0: short=T(Test)  long2s=Burn");

  ui_hints("T=Test G=REF U=Unit C=MicCal", "R=8vol B=Burn W=Sig M=Nz D=Chk");
}

void ui_draw_fr_plot(int x, int y, int w, int h,
                     const float* dut_f0, const float* ref_f0, bool dut_ok)
{
  M5.Display.fillRect(x, y, w, h, TFT_BLACK);
  M5.Display.drawRect(x, y, w, h, TFT_DARKGREY);

  // 自动计算纵轴范围 (跨度至少 30 dB)
  float vmax = -120.0f, vmin = 0.0f;
  for (int i = 0; i < N_SWEEP; i++) {
    if (dut_f0 && dut_f0[i] > -200.0f) {
      if (dut_f0[i] > vmax) vmax = dut_f0[i];
      if (dut_f0[i] < vmin) vmin = dut_f0[i];
    }
    if (ref_f0 && ref_f0[i] > -200.0f) {
      if (ref_f0[i] > vmax) vmax = ref_f0[i];
      if (ref_f0[i] < vmin) vmin = ref_f0[i];
    }
  }
  if (vmax < -100.0f) return;
  vmax = ceilf((vmax + 3.0f) / 5.0f) * 5.0f;
  vmin = floorf((vmin - 3.0f) / 5.0f) * 5.0f;
  if (vmax - vmin < 30.0f) vmin = vmax - 30.0f;

  auto map_x = [&](int idx) -> int {
    return x + 2 + (idx * (w - 5)) / (N_SWEEP - 1);
  };
  auto map_y = [&](float db) -> int {
    float t = (db - vmin) / (vmax - vmin);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return y + h - 2 - (int)lrintf(t * (float)(h - 5));
  };

  // 中线网格
  M5.Display.drawFastHLine(x + 1, y + h / 2, w - 2, 0x2104);

  // 绿线 = 原厂基准 REF
  if (ref_f0) {
    for (int i = 1; i < N_SWEEP; i++) {
      if (ref_f0[i - 1] > -200.0f && ref_f0[i] > -200.0f) {
        M5.Display.drawLine(map_x(i - 1), map_y(ref_f0[i - 1]),
                            map_x(i),     map_y(ref_f0[i]), TFT_GREEN);
      }
    }
  }

  // 蓝青/红线 = 待测替代料 DUT
  if (dut_f0) {
    const uint16_t col = dut_ok ? TFT_CYAN : TFT_RED;
    for (int i = 1; i < N_SWEEP; i++) {
      if (dut_f0[i - 1] > -200.0f && dut_f0[i] > -200.0f) {
        M5.Display.drawLine(map_x(i - 1), map_y(dut_f0[i - 1]),
                            map_x(i),     map_y(dut_f0[i]), col);
      }
    }
  }
}
