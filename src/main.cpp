/*
 * ============================================================================
 *  Cardputer-Adv 扬声器纯老化固件 (spk-burn)
 * ============================================================================
 *  按键与串口指令:
 *    B / G0短按   待机/结束页开始老化
 *    S / G0长按2s 老化中停止老化 (防短按误触打断)
 *    W            待机时切换老化激励信号 (PINK6dB / SWEEP / 1kHz)
 * ============================================================================
 */

#include <Arduino.h>
#include <M5Unified.h>
#include <esp_timer.h>
#include "audio_hal.h"
#include "config.h"
#include "ui_input.h"

enum AppState : uint8_t {
  APP_IDLE    = 0,
  APP_BURNING = 1,
  APP_DONE    = 2,
};

static bool           s_audio_ok   = false;
static BurnSignalMode s_burn_mode  = (BurnSignalMode)BURN_MODE_DEFAULT;
static AppState       s_state      = APP_IDLE;
static uint64_t       s_burn_t0_ms = 0;
static uint64_t       s_last_lcd   = 0;
static uint64_t       s_last_log   = 0;
static uint64_t       s_last_pwr   = 0;

static constexpr uint64_t BURN_TOTAL_MS =
    (BURN_HOURS > 0) ? ((uint64_t)BURN_HOURS * 3600ULL * 1000ULL) : 0ULL;

static uint64_t now_ms()
{
  return (uint64_t)(esp_timer_get_time() / 1000ULL);
}

static void start_burn_signal(BurnSignalMode mode)
{
  if (mode == BURN_SIG_PINK) {
    audio_play_buffer(audio_pink_buf(), PINK_SAMPLES);
  } else if (mode == BURN_SIG_SWEEP) {
    audio_play_sweep(300.0f, 4000.0f, 4.0f, (int16_t)BURN_SINE_AMP);
  } else {
    audio_play_tone(1000.0f, (int16_t)BURN_SINE_AMP);
  }
}

static void cycle_burn_mode()
{
  s_burn_mode = (BurnSignalMode)(((uint8_t)s_burn_mode + 1u) % 3u);
  Serial.printf("MODE,%s\n", ui_burn_mode_name(s_burn_mode));
}

static void enter_idle()
{
  audio_play_silence();
  s_state    = APP_IDLE;
  s_last_pwr = now_ms();
  ui_home(s_audio_ok, s_burn_mode);
}

static void start_burn()
{
  if (!s_audio_ok) return;
  audio_set_volume_db(0.0f);
  start_burn_signal(s_burn_mode);

  const uint64_t t = now_ms();
  s_burn_t0_ms = t;
  s_last_lcd   = t;
  s_last_log   = t;
  s_state      = APP_BURNING;

  Serial.printf("BURN,START,mode=%s,hours=%d,vbat=%ld,bat_pct=%ld\n",
                ui_burn_mode_name(s_burn_mode), (int)BURN_HOURS,
                (long)M5.Power.getBatteryVoltage(), (long)M5.Power.getBatteryLevel());
  ui_burn_screen(s_burn_mode, 0, BURN_TOTAL_MS, true);
}

static void stop_burn(bool completed, const char* reason)
{
  audio_play_silence();
  const uint64_t elapsed = now_ms() - s_burn_t0_ms;
  s_state = APP_DONE;

  Serial.printf("BURN,%s,reason=%s,mode=%s,elapsed_s=%llu,vbat=%ld,bat_pct=%ld\n",
                completed ? "DONE" : "STOP", reason,
                ui_burn_mode_name(s_burn_mode),
                (unsigned long long)(elapsed / 1000ULL),
                (long)M5.Power.getBatteryVoltage(), (long)M5.Power.getBatteryLevel());
  ui_burn_done(s_burn_mode, elapsed, completed);
}

void setup()
{
  Serial.begin(115200);
  delay(300);

  auto cfg = M5.config();
  cfg.internal_spk = false; // 禁用 M5Unified 内部音频, 避免与 I2S 冲突
  cfg.internal_mic = false;
  M5.begin(cfg);

  ui_init();
  s_audio_ok = audio_begin();
  if (s_audio_ok) {
    audio_play_silence();
  }

  randomSeed((uint32_t)ESP.getEfuseMac());
  const float pink_rms = audio_gen_bandlimited_pink(audio_pink_buf(), PINK_SAMPLES,
                                                    (int16_t)BURN_PINK_PEAK);

  Serial.printf("BOOT,spk-burn,fw=%s,audio=%d,kbd=%d,mode=%s,hours=%d,pink_rms=%.1f,heap=%u\n",
                FW_VERSION, (int)s_audio_ok, (int)ui_kbd_ok(),
                ui_burn_mode_name(s_burn_mode), (int)BURN_HOURS,
                pink_rms, ESP.getFreeHeap());
  Serial.println("KEYS: B=start  S=stop  W=mode | G0: short=start, long(2s)=stop");

  enter_idle();
}

void loop()
{
  const int  be  = ui_btn_poll();
  char       cmd = ui_kbd_poll();
  if (cmd) {
    Serial.printf("KEY,%c\n", cmd);
  } else {
    cmd = ui_serial_poll();
  }

  const uint64_t t = now_ms();

  if (s_state == APP_IDLE) {
    if (cmd == 'b' || cmd == 'B' || be == 1) {
      start_burn();
    } else if (cmd == 'w' || cmd == 'W') {
      cycle_burn_mode();
      ui_home(s_audio_ok, s_burn_mode);
      s_last_pwr = t;
    } else if (t - s_last_pwr >= 5000ULL) {
      s_last_pwr = t;
      ui_home_refresh_power();
    }
  } else if (s_state == APP_BURNING) {
    const uint64_t elapsed = t - s_burn_t0_ms;

    if (BURN_TOTAL_MS > 0 && elapsed >= BURN_TOTAL_MS) {
      stop_burn(true, "timeout");
    } else if (cmd == 's' || cmd == 'S') {
      stop_burn(false, "key");
    } else if (be == 2) {
      stop_burn(false, "G0_long");
    } else {
      if (t - s_last_lcd >= 1000ULL) {
        s_last_lcd = t;
        ui_burn_screen(s_burn_mode, elapsed, BURN_TOTAL_MS, false);
      }
      if (BURN_SERIAL_LOG_S > 0 && (t - s_last_log >= (uint64_t)BURN_SERIAL_LOG_S * 1000ULL)) {
        s_last_log = t;
        Serial.printf("BURN,TICK,elapsed_s=%llu,mode=%s,vbat=%ld,bat_pct=%ld\n",
                      (unsigned long long)(elapsed / 1000ULL),
                      ui_burn_mode_name(s_burn_mode),
                      (long)M5.Power.getBatteryVoltage(), (long)M5.Power.getBatteryLevel());
      }
    }
  } else { // APP_DONE
    if (cmd == 'b' || cmd == 'B' || be == 1) {
      start_burn();
    } else if (cmd == 'w' || cmd == 'W') {
      cycle_burn_mode();
      enter_idle();
    } else if (cmd != 0 || be == 2) {
      enter_idle();
    }
  }

  delay(20);
}
