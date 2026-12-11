/*
 * ============================================================================
 *  Cardputer-Adv 扬声器测试播放固件 (spk-qc)
 *  纯放音激励源 — 收音与声学判定由外部声级计 / 录音机 / 音频分析仪完成
 * ============================================================================
 *  按键与串口指令:
 *    T / G0短按    自动跑一轮 8 档阶梯 (-30 -> 0 dB, 默认每档 1s 1kHz + 0.25s 间隔)
 *    1 ~ 8         手动定档持续播放 (-30 / -25 / -20 / -15 / -10 / -6 / -3 / 0 dB)
 *    + / - (=/,)   定档模式下递增 / 递减档位
 *    W             切换测试信号: 1kHz STD (-4.3dBFS) / 1kHz MAX (-0.8dBFS) / SWEEP
 *    S / 空格 / G0 播放中平滑淡出停止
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
  APP_LADDER  = 1,
  APP_HOLD    = 2,
  APP_DONE    = 3,
};

static bool         s_audio_ok   = false;
static QcSignalMode s_sig_mode   = (QcSignalMode)QC_SIG_DEFAULT;
static AppState     s_state      = APP_IDLE;
static int          s_step_idx   = 0;
static bool         s_in_gap     = false;
static uint64_t     s_phase_t0   = 0;
static uint64_t     s_last_pwr   = 0;
static uint32_t     s_gap_wait   = 0;

static uint64_t now_ms()
{
  return (uint64_t)(esp_timer_get_time() / 1000ULL);
}

static void play_current_signal()
{
  if (s_sig_mode == QC_SIG_SWEEP) {
    audio_play_sweep(300.0f, 4000.0f, 4.0f, (int16_t)QC_AMP_STD);
  } else {
    audio_play_tone((float)QC_TONE_HZ, ui_sig_amp(s_sig_mode));
  }
}

static void cycle_sig_mode()
{
  s_sig_mode = (QcSignalMode)(((uint8_t)s_sig_mode + 1u) % 3u);
  Serial.printf("SIG,%s,amp=%d\n", ui_sig_short(s_sig_mode), (int)ui_sig_amp(s_sig_mode));
}

static void enter_idle()
{
  audio_stop_and_wait();
  s_state    = APP_IDLE;
  s_last_pwr = now_ms();
  ui_home(s_audio_ok, s_sig_mode);
}

static void start_ladder_step(int idx)
{
  s_step_idx = idx;
  s_in_gap   = false;
  const int8_t  db  = VOL_DB[idx];
  const uint8_t reg = audio_set_volume_db(db);

  play_current_signal();
  s_phase_t0 = now_ms();

  Serial.printf("STEP,PLAY,idx=%d/%d,vol_db=%d,reg=0x%02X,sig=%s,amp=%d,t_ms=%llu\n",
                idx + 1, N_VOL, (int)db, (unsigned)reg,
                ui_sig_short(s_sig_mode), (int)ui_sig_amp(s_sig_mode),
                (unsigned long long)s_phase_t0);
  ui_step_screen(true, idx, true, s_sig_mode, reg);
}

static void start_ladder()
{
  if (!s_audio_ok) return;
  audio_stop_and_wait();
  s_state = APP_LADDER;
  Serial.printf("LADDER,START,sig=%s,amp=%d,play_ms=%d,gap_ms=%d\n",
                ui_sig_short(s_sig_mode), (int)ui_sig_amp(s_sig_mode),
                (int)STEP_PLAY_MS, (int)STEP_GAP_MS);
  start_ladder_step(0);
}

static void start_hold(int idx)
{
  if (!s_audio_ok) return;
  if (idx < 0) idx = 0;
  if (idx >= N_VOL) idx = N_VOL - 1;

  audio_stop_and_wait(); // 彻底静音后再改 DAC 音量, 零换档爆音
  s_state    = APP_HOLD;
  s_step_idx = idx;
  const int8_t  db  = VOL_DB[idx];
  const uint8_t reg = audio_set_volume_db(db);
  play_current_signal();

  Serial.printf("HOLD,idx=%d/%d,vol_db=%d,reg=0x%02X,sig=%s,amp=%d,t_ms=%llu\n",
                idx + 1, N_VOL, (int)db, (unsigned)reg,
                ui_sig_short(s_sig_mode), (int)ui_sig_amp(s_sig_mode),
                (unsigned long long)now_ms());
  ui_step_screen(false, idx, true, s_sig_mode, reg);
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
    audio_stop_and_wait();
  }

  Serial.printf("BOOT,spk-qc,fw=%s,audio=%d,kbd=%d,sig=%s,amp=%d,steps=%d,play_ms=%d,gap_ms=%d,ramp_ms=%d,heap=%u\n",
                FW_VERSION, (int)s_audio_ok, (int)ui_kbd_ok(),
                ui_sig_short(s_sig_mode), (int)ui_sig_amp(s_sig_mode),
                N_VOL, (int)STEP_PLAY_MS, (int)STEP_GAP_MS, (int)RAMP_MS,
                ESP.getFreeHeap());
  Serial.println("KEYS: T/G0=auto_8step  1-8=hold_step  +/-=step  W=signal  S/Space=stop");

  enter_idle();
}

void loop()
{
  const int be  = ui_btn_poll();
  char      cmd = ui_kbd_poll();
  if (cmd) {
    if (cmd == ' ') Serial.println("KEY,SPACE");
    else            Serial.printf("KEY,%c\n", cmd);
  } else {
    cmd = ui_serial_poll();
  }

  const uint64_t t = now_ms();

  if (s_state == APP_IDLE) {
    if (cmd == 't' || cmd == 'T' || be == 1) {
      start_ladder();
    } else if (cmd >= '1' && cmd <= '8') {
      start_hold(cmd - '1');
    } else if (cmd == 'w' || cmd == 'W') {
      cycle_sig_mode();
      ui_home(s_audio_ok, s_sig_mode);
      s_last_pwr = t;
    } else if (t - s_last_pwr >= 5000ULL) {
      s_last_pwr = t;
      ui_home_refresh_power();
    }
  } else if (s_state == APP_LADDER) {
    if (cmd == 's' || cmd == 'S' || cmd == ' ' || be == 1 || be == 2) {
      Serial.printf("LADDER,STOP,idx=%d/%d,t_ms=%llu\n",
                    s_step_idx + 1, N_VOL, (unsigned long long)t);
      enter_idle();
    } else if (!s_in_gap) {
      if (t - s_phase_t0 >= (uint64_t)STEP_PLAY_MS) {
        const uint64_t stop_begin = now_ms();
        audio_stop_and_wait();
        const uint64_t stop_cost = now_ms() - stop_begin;

        Serial.printf("STEP,GAP,idx=%d/%d,vol_db=%d,t_ms=%llu\n",
                      s_step_idx + 1, N_VOL, (int)VOL_DB[s_step_idx],
                      (unsigned long long)now_ms());

        if (s_step_idx + 1 >= N_VOL) {
          s_state = APP_DONE;
          Serial.printf("LADDER,DONE,sig=%s,steps=%d,t_ms=%llu\n",
                        ui_sig_short(s_sig_mode), N_VOL, (unsigned long long)now_ms());
          ui_ladder_done(s_sig_mode);
        } else {
          s_in_gap   = true;
          s_phase_t0 = now_ms();
          s_gap_wait = ((uint64_t)STEP_GAP_MS > stop_cost)
                         ? (uint32_t)((uint64_t)STEP_GAP_MS - stop_cost)
                         : 0U;
          ui_step_screen(true, s_step_idx, false, s_sig_mode,
                         audio_vol_db_to_reg(VOL_DB[s_step_idx]));
        }
      }
    } else { // s_in_gap
      if (t - s_phase_t0 >= (uint64_t)s_gap_wait) {
        start_ladder_step(s_step_idx + 1);
      }
    }
  } else if (s_state == APP_HOLD) {
    if (cmd == 's' || cmd == 'S' || cmd == ' ' || be == 1 || be == 2) {
      Serial.printf("HOLD,STOP,t_ms=%llu\n", (unsigned long long)t);
      enter_idle();
    } else if (cmd == 't' || cmd == 'T') {
      start_ladder();
    } else if (cmd >= '1' && cmd <= '8') {
      start_hold(cmd - '1');
    } else if (cmd == '+' || cmd == '=' || cmd == '.') {
      if (s_step_idx + 1 < N_VOL) start_hold(s_step_idx + 1);
    } else if (cmd == '-' || cmd == ',') {
      if (s_step_idx > 0) start_hold(s_step_idx - 1);
    } else if (cmd == 'w' || cmd == 'W') {
      cycle_sig_mode();
      start_hold(s_step_idx);
    }
  } else { // APP_DONE
    if (cmd == 't' || cmd == 'T' || be == 1) {
      start_ladder();
    } else if (cmd >= '1' && cmd <= '8') {
      start_hold(cmd - '1');
    } else if (cmd == 'w' || cmd == 'W') {
      cycle_sig_mode();
      enter_idle();
    } else if (cmd != 0 || be == 2) {
      enter_idle();
    }
  }

  delay(15);
}
