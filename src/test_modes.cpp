#include "test_modes.h"
#include "audio_hal.h"
#include "dsp_analyze.h"
#include "storage.h"
#include "ui_input.h"
#include <Arduino.h>
#include <M5Unified.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static RefBaseline    s_ref;
static BurnSignalMode s_burn_mode = (BurnSignalMode)BURN_MODE_DEFAULT;
static uint32_t       s_qual_run  = 0;
static uint32_t       s_lad_run   = 0;

void test_init()
{
  storage_load_ref(s_ref);
}

bool test_ref_loaded() { return s_ref.loaded; }
BurnSignalMode test_burn_mode() { return s_burn_mode; }

BurnSignalMode test_cycle_burn_mode()
{
  s_burn_mode = (BurnSignalMode)(((uint8_t)s_burn_mode + 1u) % 3u);
  Serial.printf("BURN_MODE,%s\n", ui_burn_mode_name(s_burn_mode));
  return s_burn_mode;
}

// ============================================================================
//  基础测量原语
// ============================================================================
static NoiseAnalysis meas_noise_floor()
{
  audio_play_silence();
  delay(800); // 等扬声器余振与 ADC 滤波器彻底回稳
  NoiseAnalysis a;
  if (audio_capture(audio_cap_buf(), NOISE_BLKS * BLK, 3000)) {
    a = dsp_analyze_noise(audio_cap_buf(), NOISE_BLKS * BLK, false);
  }
  return a;
}

static ToneAnalysis meas_tone_1s(float hz, int16_t amp)
{
  audio_play_tone(hz, amp);
  delay(120);
  ToneAnalysis a;
  if (audio_capture(audio_cap_buf(), CAP_SAMPLES, 4000)) {
    a = dsp_analyze_tone(audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK, hz);
  }
  audio_play_silence();
  delay(50);
  return a;
}

static ToneAnalysis meas_sweep_pt(float hz, int16_t amp)
{
  audio_play_tone(hz, amp);
  delay(60);
  ToneAnalysis a;
  if (audio_capture(audio_cap_buf(), SWEEP_WARM + SWEEP_MEAS, 2000)) {
    a = dsp_analyze_tone(audio_cap_buf() + SWEEP_WARM, SWEEP_MEAS, hz);
  }
  audio_play_silence();
  delay(25);
  return a;
}

static NoiseAnalysis meas_pink_1s()
{
  audio_play_buffer(audio_pink_buf(), PINK_SAMPLES);
  delay(120);
  NoiseAnalysis a;
  if (audio_capture(audio_cap_buf(), CAP_SAMPLES, 4000)) {
    a = dsp_analyze_noise(audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK, true);
  }
  audio_play_silence();
  delay(50);
  return a;
}

struct SweepSnapshot {
  float    f0_dbfs[N_SWEEP];
  float    rms_dbfs[N_SWEEP];
  float    thd_pct[N_SWEEP];
  float    rb_db[N_SWEEP];
  int      peak[N_SWEEP];
  int      clip[N_SWEEP];
  int      pop[N_SWEEP];
  int      bad_cnt;
  int      clip_sum;
  int      pop_sum;
  float    max_thd_mid;
  float    max_rb_db;
  uint16_t peak_hz;
  float    peak_f0_dbfs;
};

static SweepSnapshot run_sweep_16pt(const char* label, const char* csv_path, float noise_dbfs,
                                    const char* tag)
{
  SweepSnapshot sw = {};
  sw.max_rb_db    = -99.0f;
  sw.peak_f0_dbfs = -999.0f;
  sw.peak_hz      = 1000;

  for (int i = 0; i < N_SWEEP; i++) {
    const float hz = (float)SWEEP_HZ[i];
    M5.Display.fillRect(4, 52, 232, 16, TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setCursor(4, 54);
    M5.Display.printf("%s %2d/%d  %4u Hz ...", tag, i + 1, N_SWEEP, (unsigned)SWEEP_HZ[i]);

    const ToneAnalysis a = meas_sweep_pt(hz, SWEEP_AMP);
    sw.f0_dbfs[i]  = a.f0_dbfs;
    sw.rms_dbfs[i] = a.rms_dbfs;
    sw.thd_pct[i]  = a.thd_pct;
    sw.rb_db[i]    = a.rb_db;
    sw.peak[i]     = a.peak;
    sw.clip[i]     = a.clip;
    sw.pop[i]      = a.pop;
    sw.clip_sum   += a.clip;
    sw.pop_sum    += a.pop;

    if (hz >= 800.0f && a.thd_pct > sw.max_thd_mid) sw.max_thd_mid = a.thd_pct;
    if (hz <= 3500.0f && a.rb_db > sw.max_rb_db)    sw.max_rb_db   = a.rb_db;
    if (a.f0_dbfs > sw.peak_f0_dbfs) {
      sw.peak_f0_dbfs = a.f0_dbfs;
      sw.peak_hz      = SWEEP_HZ[i];
    }

    const bool pt_bad = dsp_tone_is_bad(a, hz, noise_dbfs);
    if (pt_bad) sw.bad_cnt++;

    char row[160];
    snprintf(row, sizeof(row), "%s,%u,%.2f,%.2f,%.2f,%.1f,%d,%d,%d,%s",
             label, (unsigned)SWEEP_HZ[i], a.f0_dbfs, a.rms_dbfs,
             a.thd_pct, a.rb_db, a.peak, a.clip, a.pop, pt_bad ? "NG" : "OK");
    Serial.printf("SWEEP,%s\n", row);
    if (csv_path && csv_path[0]) {
      storage_append_csv(csv_path,
                         "label,freq_hz,f0_dbfs,rms_dbfs,thd_pct,rb_db,peak,clip,pop,verdict",
                         row);
    }
  }
  return sw;
}

// ============================================================================
//  1) 综合验证: G = 录原厂基准 REF / T = 测替代料 DUT 并对比 REF
// ============================================================================
void test_run_qual(bool is_ref)
{
  s_qual_run++;
  storage_reset_wav_count();

  char dir[48], label[24];
  storage_begin_sample_dir(is_ref, dir, sizeof(dir), label, sizeof(label));

  ui_head(is_ref ? "RECORD REF" : "DUT QUAL", label);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("run #%lu  dir %s", (unsigned long)s_qual_run, dir);

  audio_set_volume_db(0.0f);
  audio_gen_bandlimited_pink(audio_pink_buf(), PINK_SAMPLES, PINK_TEST_PK);

  // 1) 底噪
  M5.Display.setCursor(4, 40);
  M5.Display.print("1/4 noise floor ...");
  const NoiseAnalysis nz = meas_noise_floor();
  char path[64];
  snprintf(path, sizeof(path), "%s/N.wav", dir);
  storage_save_wav(path, audio_cap_buf(), NOISE_BLKS * BLK);

  // 2) 1 kHz 主测 (1.0 s)
  M5.Display.fillRect(4, 40, 232, 12, TFT_BLACK);
  M5.Display.setCursor(4, 40);
  M5.Display.print("2/4 1kHz tone (1.0s) ...");
  const ToneAnalysis t1k = meas_tone_1s(1000.0f, SIG_AMP);
  snprintf(path, sizeof(path), "%s/T.wav", dir);
  storage_save_wav(path, audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK);

  // 3) 16 点扫频频响 + THD + Rub & Buzz
  M5.Display.fillRect(4, 40, 232, 12, TFT_BLACK);
  M5.Display.setCursor(4, 40);
  M5.Display.print("3/4 16-pt sweep 250-8kHz ...");
  snprintf(path, sizeof(path), "%s/SWEEP.CSV", dir);
  storage_remove(path); // 每次扫频保持单套干净 16 点曲线, 便于 PC 工具对比
  const SweepSnapshot sw = run_sweep_16pt(label, path, nz.rms_dbfs, "sweep");

  // 4) 带限粉噪 (1.0 s)
  M5.Display.fillRect(4, 40, 232, 28, TFT_BLACK);
  M5.Display.setCursor(4, 40);
  M5.Display.print("4/4 pink noise (1.0s) ...");
  const NoiseAnalysis pk = meas_pink_1s();
  snprintf(path, sizeof(path), "%s/P.wav", dir);
  storage_save_wav(path, audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK);

  // ---- 绝对健康判据 ----
  const int  tot_clip = t1k.clip + pk.clip + sw.clip_sum;
  const int  tot_pop  = t1k.pop  + pk.pop  + sw.pop_sum;
  int        max_peak = t1k.peak;
  if (pk.peak > max_peak) max_peak = pk.peak;
  for (int i = 0; i < N_SWEEP; i++) if (sw.peak[i] > max_peak) max_peak = sw.peak[i];

  const bool ng_silent = (!t1k.valid) || (t1k.f0_dbfs < (float)MIN_TONE_DBFS)
                         || ((t1k.f0_dbfs - nz.rms_dbfs) < (float)MIN_SNR_1K_DB);
  const bool ng_noisy  = (!nz.valid) || (nz.rms_dbfs > (float)NOISE_MAX_DBFS) || (nz.clip > 0);
  const bool ng_clip   = (tot_clip > 0);
  const bool ng_pop    = (tot_pop > 0);
  const bool ng_thd    = (t1k.thd_pct > (float)MAX_THD_MID_PCT) || (sw.max_thd_mid > (float)MAX_THD_MID_PCT);
  const bool ng_rb     = (t1k.rb_db > (float)MAX_RB_DB) || (sw.max_rb_db > (float)MAX_RB_DB);

  // ---- 相对原厂 REF 替代料一致性判据 (支持同主机 / 跨主机 + C键麦互校) ----
  const UnitProfile& up = storage_unit_profile();
  bool  has_cmp         = false;
  bool  xhost_uncal     = false;
  float mic_corr_db     = 0.0f;
  float d1k_db          = 0.0f;
  float max_fr_rel      = 0.0f;
  float max_fr_abs      = 0.0f;
  float dthd_pct        = 0.0f;
  bool  ng_ref_spl      = false;
  bool  ng_ref_fr       = false;
  bool  ng_ref_thd      = false;

  if (is_ref) {
    // 只有绝对健康(无断路/无削顶)才覆盖基准, 避免空载误覆盖原厂基准
    if (!ng_silent && !ng_clip) {
      s_ref = RefBaseline();
      s_ref.loaded          = true;
      s_ref.noise_dbfs      = nz.rms_dbfs;
      s_ref.tone_1k_f0_dbfs = t1k.f0_dbfs;
      s_ref.tone_1k_thd_pct = t1k.thd_pct;
      s_ref.tone_1k_rb_db   = t1k.rb_db;
      s_ref.pink_dbfs       = pk.rms_dbfs;
      snprintf(s_ref.device_mac, sizeof(s_ref.device_mac), "%s", storage_mac_id());
      snprintf(s_ref.unit_tag, sizeof(s_ref.unit_tag), "%s", up.tag);
      s_ref.mic_cal_ok      = up.mic_cal_ok;
      s_ref.mic_cal_1k_dbfs = up.mic_cal_1k_dbfs;
      for (int i = 0; i < N_SWEEP; i++) {
        s_ref.sweep_f0_dbfs[i] = sw.f0_dbfs[i];
        s_ref.sweep_thd_pct[i] = sw.thd_pct[i];
        s_ref.sweep_rb_db[i]   = sw.rb_db[i];
      }
      const bool saved = storage_save_ref(s_ref);
      Serial.printf("REF,SAVED=%d,unit=%s,mac=%s,mcal=%d,tone1k=%.2f,thd1k=%.2f,rb1k=%.1f,peak_hz=%u\n",
                    (int)saved, s_ref.unit_tag, s_ref.device_mac, (int)s_ref.mic_cal_ok,
                    s_ref.tone_1k_f0_dbfs, s_ref.tone_1k_thd_pct, s_ref.tone_1k_rb_db, (unsigned)sw.peak_hz);
    } else {
      Serial.println("REF,REJECTED,reason=silent_or_clip");
    }
  } else if (s_ref.loaded && !ng_silent) {
    has_cmp = true;
    const bool same_host = (strcmp(s_ref.device_mac, storage_mac_id()) == 0);
    if (!same_host && s_ref.mic_cal_ok && up.mic_cal_ok) {
      // 跨主机且两台机均已完成 C 键外部声源互校 -> 扣除麦克风个体灵敏度差
      mic_corr_db = up.mic_cal_1k_dbfs - s_ref.mic_cal_1k_dbfs;
    } else if (!same_host) {
      xhost_uncal = true;
    }

    d1k_db   = (t1k.f0_dbfs - mic_corr_db) - s_ref.tone_1k_f0_dbfs;
    dthd_pct = t1k.thd_pct - s_ref.tone_1k_thd_pct;
    for (int i = 0; i < N_SWEEP; i++) {
      if (SWEEP_HZ[i] < FR_BAND_MIN_HZ || SWEEP_HZ[i] > FR_BAND_MAX_HZ) continue;
      const float diff = (sw.f0_dbfs[i] - mic_corr_db) - s_ref.sweep_f0_dbfs[i];
      const float rel  = diff - d1k_db; // 归一化频响形状偏差 (不受跨主机麦灵敏度偏移影响)
      if (fabsf(diff) > fabsf(max_fr_abs)) max_fr_abs = diff;
      if (fabsf(rel)  > fabsf(max_fr_rel)) max_fr_rel = rel;
    }
    const float tol_1k  = xhost_uncal ? (float)REF_TOL_1K_XHOST_DB : (float)REF_TOL_1K_DB;
    const float tol_abs = xhost_uncal ? ((float)REF_TOL_FR_ABS_DB + 1.5f) : (float)REF_TOL_FR_ABS_DB;
    ng_ref_spl = (fabsf(d1k_db) > tol_1k);
    ng_ref_fr  = (fabsf(max_fr_rel) > (float)REF_TOL_FR_DB) || (fabsf(max_fr_abs) > tol_abs);
    ng_ref_thd = (dthd_pct > (float)REF_TOL_THD_ADD_PCT) && (t1k.thd_pct > s_ref.tone_1k_thd_pct * 1.5f);
  }

  const char* reason = "OK";
  if      (ng_silent)  reason = "NO SOUND (HP?)";
  else if (ng_clip)    reason = "CLIPPING";
  else if (ng_pop)     reason = "POP/CRACKLE";
  else if (ng_rb)      reason = "RUB/BUZZ";
  else if (ng_thd)     reason = "HIGH THD";
  else if (ng_noisy)   reason = "NOISE HIGH";
  else if (ng_ref_spl) reason = "SPL DELTA>3dB";
  else if (ng_ref_fr)  reason = "FR SHAPE NG";
  else if (ng_ref_thd) reason = "THD WORSE";
  const bool ok = (strcmp(reason, "OK") == 0);

  // ---- LCD 综合结果 + 迷你频响叠加图 ----
  M5.Display.fillRect(0, 22, 240, 92, TFT_BLACK);
  M5.Display.setTextSize(3);
  M5.Display.setCursor(4, 24);
  M5.Display.setTextColor(ok ? TFT_GREEN : TFT_RED, TFT_BLACK);
  M5.Display.print(ok ? "OK" : "NG");

  // 右上角迷你频响曲线 (绿=REF, 青/红=DUT)
  ui_draw_fr_plot(112, 24, 124, 46, sw.f0_dbfs, (!is_ref && s_ref.loaded) ? s_ref.sweep_f0_dbfs : nullptr, ok);

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(ok ? TFT_LIGHTGREY : TFT_RED, TFT_BLACK);
  M5.Display.setCursor(4, 52);
  M5.Display.print(ok ? (is_ref ? "REF SAVED"
                                : (has_cmp ? (xhost_uncal ? "OK(XHOST UNC)" : "MATCH REF")
                                           : "OK (PC CMP)"))
                      : reason);

  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 73);
  M5.Display.printf("1k:%.1f Nz:%.1f Pk:%uHz", t1k.f0_dbfs, nz.rms_dbfs, (unsigned)sw.peak_hz);
  M5.Display.setCursor(4, 85);
  M5.Display.printf("THD:%.1f%% RB:%.0fdB c:%d p:%d",
                    t1k.thd_pct, t1k.rb_db, tot_clip, tot_pop);
  M5.Display.setCursor(4, 97);
  if (has_cmp) {
    M5.Display.setTextColor((ng_ref_spl || ng_ref_fr || ng_ref_thd) ? TFT_YELLOW : TFT_GREEN, TFT_BLACK);
    M5.Display.printf("d1k:%+.1f dFR:%+.1f wav:%d", d1k_db, max_fr_rel, storage_wav_count());
  } else {
    M5.Display.setTextColor(storage_ready() ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
    M5.Display.printf("pk:%d  wav:%d  %s", max_peak, storage_wav_count(),
                      storage_ready() ? dir : "no SD");
  }
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);

  // ---- 串口与 CSV 归档 ----
  char line[256];
  snprintf(line, sizeof(line),
           "%s,%s,%d,%.2f,%.2f,%.2f,%.2f,%.1f,%.2f,%u,%d,%d,%d,%.2f,%.2f,%.2f,%d,%s,%s",
           label, storage_mac_id(), M5.Power.getBatteryVoltage(),
           nz.rms_dbfs, t1k.f0_dbfs, t1k.rms_dbfs, t1k.thd_pct, t1k.rb_db,
           pk.rms_dbfs, (unsigned)sw.peak_hz, max_peak, tot_clip, tot_pop,
           d1k_db, max_fr_rel, max_fr_abs, storage_wav_count(),
           ok ? "OK" : "NG", reason);
  Serial.printf("TEST,%s\n", line);
  if (has_cmp) {
    Serial.printf("COMPARE,%s,xhost_uncal=%d,mic_corr=%+.2f,d1k=%+.2f,max_fr_rel=%+.2f,max_fr_abs=%+.2f,dthd=%+.2f,result=%s\n",
                  label, (int)xhost_uncal, mic_corr_db, d1k_db, max_fr_rel, max_fr_abs, dthd_pct, ok ? "OK" : "NG");
  }
  static constexpr const char* SUM_HDR =
      "label,mac,vbat_mv,noise_dbfs,tone1k_f0,tone1k_rms,thd1k_pct,rb1k_db,"
      "pink_dbfs,peak_hz,peak,clip,pop,d1k_vs_ref,dfr_rel_ref,dfr_abs_ref,wav,result,reason";
  storage_append_csv("/spk/SUMMARY.CSV", SUM_HDR, line);
  snprintf(path, sizeof(path), "%s/RESULT.CSV", dir);
  storage_append_csv(path, SUM_HDR, line);

  ui_hints("T=next DUT  G=REF  R=8-vol", "B=Burn  1-8=Aud  D=Chk");
  delay(250);
}

// ============================================================================
//  2) 8 档音量阶梯 (-30 dB ~ 0 dB): 线性度 + 失真拐点 + 无声/底噪完整判据
// ============================================================================
struct VolStep {
  float vol_db;
  float tone_f0, tone_thd, tone_rb;
  float pink_dbfs, noise_dbfs;
  int   peak, clip, pop;
  bool  bad;
};

void test_run_ladder()
{
  s_lad_run++;
  storage_reset_wav_count();

  const char* dir   = storage_current_dir();
  const char* label = storage_current_label();
  storage_ensure_current_dir();

  Serial.printf("=== VOLUME LADDER (%s) ===\n", label);
  Serial.println("VOL,label,vol_db,tone_f0,thd_pct,rb_db,pink_dbfs,noise_dbfs,peak,clip,pop,verdict");
  ui_head("VOL LADDER", label);

  char csv_path[64];
  snprintf(csv_path, sizeof(csv_path), "%s/VOLUME.CSV", dir);
  {
    char mk[32];
    snprintf(mk, sizeof(mk), "# RUN %lu (%s)", (unsigned long)s_lad_run, label);
    storage_append_csv(csv_path,
                       "label,vol_db,tone_f0,thd_pct,rb_db,pink_dbfs,noise_dbfs,peak,clip,pop,verdict",
                       mk);
  }

  audio_gen_bandlimited_pink(audio_pink_buf(), PINK_SAMPLES, PINK_TEST_PK);

  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 48);
  M5.Display.print("measuring noise floor ...");
  const NoiseAnalysis base_nz = meas_noise_floor();
  char wav_path[64];
  snprintf(wav_path, sizeof(wav_path), "%s/LN.wav", dir);
  storage_save_wav(wav_path, audio_cap_buf(), NOISE_BLKS * BLK);

  const bool base_noisy = (!base_nz.valid) || (base_nz.rms_dbfs > (float)NOISE_MAX_DBFS) || (base_nz.clip > 0);

  VolStep steps[N_VOL];
  bool    has_bad     = false;
  float   first_bad   = 0.0f;
  int     bad_cnt     = 0;
  int     clip_cnt    = 0;
  int     pop_cnt     = 0;
  int     nonmono_cnt = 0;

  for (int i = 0; i < N_VOL; i++) {
    VolStep& r = steps[i];
    r = VolStep();
    r.vol_db     = VOL_DB[i];
    r.noise_dbfs = base_nz.rms_dbfs;
    r.peak       = base_nz.peak;
    audio_set_volume_db(r.vol_db);

    M5.Display.fillRect(0, 24, 240, 88, TFT_BLACK);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(4, 26);
    M5.Display.printf("vol %+d dB", (int)r.vol_db);
    M5.Display.setTextSize(1);
    M5.Display.setCursor(4, 50);
    M5.Display.printf("[%d/%d] 1kHz + pink ...", i + 1, N_VOL);
    ui_hints("17 WAVs: LN + L1..L8_{t,p}", "testing ...");

    const ToneAnalysis t = meas_tone_1s(1000.0f, SIG_AMP);
    r.tone_f0  = t.f0_dbfs;
    r.tone_thd = t.thd_pct;
    r.tone_rb  = t.rb_db;
    if (t.peak > r.peak) r.peak = t.peak;
    r.clip += t.clip;
    r.pop  += t.pop;
    snprintf(wav_path, sizeof(wav_path), "%s/L%d_t.wav", dir, i + 1);
    storage_save_wav(wav_path, audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK);

    const NoiseAnalysis p = meas_pink_1s();
    r.pink_dbfs = p.rms_dbfs;
    if (p.peak > r.peak) r.peak = p.peak;
    r.clip += p.clip;
    r.pop  += p.pop;
    snprintf(wav_path, sizeof(wav_path), "%s/L%d_p.wav", dir, i + 1);
    storage_save_wav(wav_path, audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK);

    // 完整判据: 削顶 / 爆音 / 高THD / Rub&Buzz / 底噪超标 / 高音量档位无声
    bool step_bad = base_noisy || (r.clip > 0) || (r.pop > 0) || (!t.valid) || (!p.valid);
    if (t.f0_dbfs - r.noise_dbfs >= 12.0f) {
      if (t.thd_pct > (float)MAX_THD_MID_PCT) step_bad = true;
      if (t.rb_db   > (float)MAX_RB_DB)       step_bad = true;
    }
    // 在 >= -10 dB 档位仍无声/信噪比不足 -> 必然断线或插耳机
    if (r.vol_db >= -10.0f) {
      if (t.f0_dbfs < (float)MIN_TONE_DBFS || (t.f0_dbfs - r.noise_dbfs) < (float)MIN_SNR_1K_DB) {
        step_bad = true;
      }
    }
    // 单调性检查 (音量升高但基波电平反降 > 1 dB -> 压缩/异常)
    if (i > 0 && r.vol_db >= -15.0f && (r.tone_f0 < steps[i - 1].tone_f0 - 1.0f)) {
      nonmono_cnt++;
      step_bad = true;
    }

    r.bad = step_bad;
    if (r.bad) {
      bad_cnt++;
      if (!has_bad) { has_bad = true; first_bad = r.vol_db; }
    }
    clip_cnt += r.clip;
    pop_cnt  += r.pop;

    char line[180];
    snprintf(line, sizeof(line), "%s,%.0f,%.2f,%.2f,%.1f,%.2f,%.2f,%d,%d,%d,%s",
             label, r.vol_db, r.tone_f0, r.tone_thd, r.tone_rb,
             r.pink_dbfs, r.noise_dbfs, r.peak, r.clip, r.pop, r.bad ? "NG" : "OK");
    Serial.printf("VOL,%s\n", line);
    storage_append_csv(csv_path,
                       "label,vol_db,tone_f0,thd_pct,rb_db,pink_dbfs,noise_dbfs,peak,clip,pop,verdict",
                       line);

    M5.Display.fillRect(0, 24, 240, 88, TFT_BLACK);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(4, 26);
    M5.Display.setTextColor(r.bad ? TFT_RED : TFT_GREEN, TFT_BLACK);
    M5.Display.printf("%+d dB  %s", (int)r.vol_db, r.bad ? "NG" : "OK");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setCursor(4, 52);
    M5.Display.printf("f0:%.1f  THD:%.1f%%  RB:%.0f", r.tone_f0, r.tone_thd, r.tone_rb);
    M5.Display.setCursor(4, 66);
    M5.Display.printf("pink:%.1f  nz:%.1f  pk:%d", r.pink_dbfs, r.noise_dbfs, r.peak);
    M5.Display.setCursor(4, 80);
    M5.Display.printf("clip:%d  pop:%d", r.clip, r.pop);
    delay(250);
  }

  audio_set_volume_db(0.0f);
  const float gain_span = steps[N_VOL - 1].tone_f0 - steps[0].tone_f0;

  Serial.printf("SUMMARY,ladder,label=%s,result=%s,bad_steps=%d,first_bad_vol=%s%.0f,"
                "gain_span=%.1f,nonmono=%d,clip=%d,pop=%d,noise=%.1f,wav=%d\n",
                label, bad_cnt ? "NG" : "OK", bad_cnt,
                has_bad ? "" : "NONE:", has_bad ? first_bad : 0.0f,
                gain_span, nonmono_cnt, clip_cnt, pop_cnt, base_nz.rms_dbfs, storage_wav_count());

  ui_head("LADDER RES", label);
  M5.Display.setTextSize(4);
  M5.Display.setCursor(6, 26);
  M5.Display.setTextColor(bad_cnt ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.print(bad_cnt ? "NG" : "OK");
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(6, 68);
  M5.Display.printf("bad:%d/%d  span:%.1fdB  nz:%.1f", bad_cnt, N_VOL, gain_span, base_nz.rms_dbfs);
  M5.Display.setCursor(6, 80);
  M5.Display.printf("clip:%d  pop:%d  wav:%d/17", clip_cnt, pop_cnt, storage_wav_count());
  M5.Display.setCursor(6, 94);
  if (has_bad) {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.printf("first NG at %+.0f dB", first_bad);
  } else {
    M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
    M5.Display.printf("0dB THD:%.1f%% RB:%.0fdB",
                      steps[N_VOL - 1].tone_thd, steps[N_VOL - 1].tone_rb);
  }
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  ui_hints("T=DUT  G=REF  R=8-vol", "B=Burn  1-8=Aud  D=Chk");
}

// ============================================================================
//  3) 24h 可靠性老化: 老化前/中/后频响与失真漂移监控
// ============================================================================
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

void test_run_burn()
{
  const char* dir   = storage_current_dir();
  const char* label = storage_current_label();
  const char* mname = ui_burn_mode_name(s_burn_mode);
  storage_ensure_current_dir();

  const uint32_t burn_total_ms = (uint32_t)BURN_HOURS * 3600UL * 1000UL;
  const uint32_t burn_log_ms   = (uint32_t)BURN_LOG_S * 1000UL;

  audio_set_volume_db(0.0f);
  const float pink_rms_db = audio_gen_bandlimited_pink(audio_pink_buf(), PINK_SAMPLES,
                                                       (int16_t)BURN_PINK_PEAK);

  Serial.printf("=== BURN-IN %s  %dh  mode=%s  log_s=%d  pink_rms=%.1fdBFS ===\n",
                label, (int)BURN_HOURS, mname, (int)BURN_LOG_S, pink_rms_db);

  ui_head("BURN PRE", label);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 28);
  M5.Display.printf("mode: %s  %dh  log:%ds", mname, (int)BURN_HOURS, (int)BURN_LOG_S);
  M5.Display.setCursor(4, 40);
  M5.Display.print("1) Pre-burn 16-pt baseline...");

  // ---- 老化前基准快照 ----
  const NoiseAnalysis pre_nz  = meas_noise_floor();
  const ToneAnalysis  pre_1k  = meas_tone_1s(1000.0f, SIG_AMP);
  char pre_csv[64], post_csv[64], burn_csv[64];
  snprintf(pre_csv,  sizeof(pre_csv),  "%s/PRE_BURN.CSV",  dir);
  snprintf(post_csv, sizeof(post_csv), "%s/POST_BURN.CSV", dir);
  snprintf(burn_csv, sizeof(burn_csv), "%s/BURN.CSV",      dir);
  storage_remove(pre_csv);
  storage_remove(post_csv);
  const SweepSnapshot pre_sw = run_sweep_16pt(label, pre_csv, pre_nz.rms_dbfs, "pre");

  // 立即检查初始状态 (修复旧版盲信首次采样不告警的 Bug)
  int         warn_cnt = 0;
  const char* warn_msg = "";
  if (!pre_1k.valid || pre_1k.f0_dbfs < (float)MIN_TONE_DBFS
      || (pre_1k.f0_dbfs - pre_nz.rms_dbfs) < (float)MIN_SNR_1K_DB) {
    warn_cnt++;
    warn_msg = "init NO SOUND";
    Serial.println("WARN,pre_burn_no_sound");
  } else if (pre_nz.rms_dbfs > (float)NOISE_MAX_DBFS) {
    warn_cnt++;
    warn_msg = "init NOISE";
    Serial.printf("WARN,pre_burn_noise_high=%.1f\n", pre_nz.rms_dbfs);
  }

  Serial.println("BURN,elapsed_s,vbat_mv,mode,f0_dbfs,thd_pct,rb_db,noise_dbfs,peak,clip,pop,warn");

  const uint32_t t0       = millis();
  uint32_t       next_log = 0;
  uint32_t       last_lcd = 0;
  float          f0_now   = pre_1k.f0_dbfs;
  float          thd_now  = pre_1k.thd_pct;
  float          nz_now   = pre_nz.rms_dbfs;
  bool           running  = true;

  ui_head("BURN-IN", label);
  start_burn_signal(s_burn_mode);

  while (running) {
    const uint32_t elapsed = millis() - t0;
    if (elapsed >= burn_total_ms) break;

    // 停止方式: 键盘 S 或 串口 S 或 侧边 G0 长按 2s (防短按误触中断 24h 老化)
    char c = ui_kbd_poll();
    if (!c) c = ui_serial_poll();
    if (c == 's' || c == 'S') {
      Serial.println("BURN,stopped-by-key");
      running = false;
      break;
    }
    if (ui_btn_poll() == 2) {
      Serial.println("BURN,stopped-by-G0-long");
      running = false;
      break;
    }

    // 周期点检 (默认每 10 分钟): 统一用 SIG_AMP 1 kHz 探针测量, 与老化激励解耦, 读数严格可比
    if (elapsed >= next_log) {
      next_log = elapsed + burn_log_ms;

      const NoiseAnalysis nz = meas_noise_floor();
      const ToneAnalysis  lv = meas_tone_1s(1000.0f, SIG_AMP);
      nz_now  = nz.rms_dbfs;
      f0_now  = lv.f0_dbfs;
      thd_now = lv.thd_pct;

      const float drift = f0_now - pre_1k.f0_dbfs;
      if (!lv.valid || lv.f0_dbfs < (float)MIN_TONE_DBFS) {
        warn_cnt++; warn_msg = "NO SOUND";
        Serial.println("WARN,burn_no_sound");
      } else if (fabsf(drift) > (float)BURN_DRIFT_WARN_DB) {
        warn_cnt++; warn_msg = "drift>2dB";
        Serial.printf("WARN,burn_level_drift=%+.2f\n", drift);
      }
      if (lv.clip > 0 || lv.pop > 0) {
        warn_cnt++; warn_msg = "clip/pop";
        Serial.printf("WARN,burn_clip=%d,pop=%d\n", lv.clip, lv.pop);
      }
      if (lv.thd_pct > (float)MAX_THD_MID_PCT || lv.rb_db > (float)MAX_RB_DB) {
        warn_cnt++; warn_msg = "THD/RB";
        Serial.printf("WARN,burn_distort,thd=%.2f,rb=%.1f\n", lv.thd_pct, lv.rb_db);
      }
      if (nz_now > (float)NOISE_MAX_DBFS) {
        warn_cnt++; warn_msg = "noise high";
        Serial.printf("WARN,burn_noise=%.1f\n", nz_now);
      }

      char line[160];
      snprintf(line, sizeof(line), "%lu,%d,%s,%.2f,%.2f,%.1f,%.2f,%d,%d,%d,%d",
               (unsigned long)(elapsed / 1000UL), M5.Power.getBatteryVoltage(), mname,
               f0_now, lv.thd_pct, lv.rb_db, nz_now, lv.peak, lv.clip, lv.pop, warn_cnt);
      Serial.printf("BURN,%s\n", line);
      storage_append_csv(burn_csv,
                         "elapsed_s,vbat_mv,mode,f0_dbfs,thd_pct,rb_db,noise_dbfs,peak,clip,pop,warn",
                         line);

      // 恢复老化播放
      start_burn_signal(s_burn_mode);
    }

    if (millis() - last_lcd >= 1000) {
      last_lcd = millis();
      const uint32_t s = elapsed / 1000UL;
      M5.Display.fillRect(0, 23, 240, 91, TFT_BLACK);
      M5.Display.setTextSize(2);
      M5.Display.setCursor(4, 25);
      M5.Display.printf("%02lu:%02lu:%02lu/%02dh",
                        (unsigned long)(s / 3600UL),
                        (unsigned long)((s / 60UL) % 60UL),
                        (unsigned long)(s % 60UL), (int)BURN_HOURS);

      M5.Display.setTextSize(1);
      M5.Display.setCursor(4, 47);
      M5.Display.printf("%s  Vbat:%dmV  d1k:%+.1f",
                        mname, M5.Power.getBatteryVoltage(), f0_now - pre_1k.f0_dbfs);

      const int w = (int)((uint64_t)elapsed * 228ULL / (uint64_t)burn_total_ms);
      M5.Display.drawRect(4, 60, 232, 9, TFT_DARKGREY);
      M5.Display.fillRect(5, 61, (w > 228) ? 228 : w, 7, warn_cnt ? TFT_YELLOW : TFT_GREEN);

      M5.Display.setCursor(4, 74);
      M5.Display.printf("1k:%.1f THD:%.1f%% Nz:%.1f", f0_now, thd_now, nz_now);
      if (warn_cnt) {
        M5.Display.setCursor(4, 88);
        M5.Display.setTextColor(TFT_RED, TFT_BLACK);
        M5.Display.printf("WARN x%d: %s", warn_cnt, warn_msg);
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
      } else {
        M5.Display.setCursor(4, 88);
        M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
        M5.Display.print("STATUS: OK");
        M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
      }
      ui_hints("S or G0 long(2s) = stop", "auto post-burn sweep on exit");
    }

    delay(30);
  }

  audio_play_silence();
  const uint32_t done_s = (millis() - t0) / 1000UL;

  // ---- 老化后复测快照 + 漂移对比 ----
  ui_head("BURN POST", label);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 34);
  M5.Display.print("Post-burn 16-pt sweep ...");

  const NoiseAnalysis post_nz = meas_noise_floor();
  const ToneAnalysis  post_1k = meas_tone_1s(1000.0f, SIG_AMP);
  const SweepSnapshot post_sw = run_sweep_16pt(label, post_csv, post_nz.rms_dbfs, "post");

  const float drift_1k  = post_1k.f0_dbfs - pre_1k.f0_dbfs;
  const float drift_thd = post_1k.thd_pct - pre_1k.thd_pct;
  float max_fr_drift = 0.0f;
  for (int i = 0; i < N_SWEEP; i++) {
    if (SWEEP_HZ[i] < FR_BAND_MIN_HZ || SWEEP_HZ[i] > FR_BAND_MAX_HZ) continue;
    const float d = post_sw.f0_dbfs[i] - pre_sw.f0_dbfs[i];
    if (fabsf(d) > fabsf(max_fr_drift)) max_fr_drift = d;
  }

  const bool post_bad = (fabsf(drift_1k) > (float)BURN_DRIFT_FAIL_DB)
                        || (fabsf(max_fr_drift) > (float)BURN_FR_DRIFT_FAIL_DB)
                        || (post_1k.thd_pct > (float)MAX_THD_MID_PCT)
                        || (drift_thd > (float)REF_TOL_THD_ADD_PCT && post_1k.thd_pct > pre_1k.thd_pct * 1.5f)
                        || (post_1k.rb_db > (float)MAX_RB_DB)
                        || (post_1k.clip > 0) || (post_1k.pop > 0);

  Serial.printf("BURN,DONE,label=%s,elapsed_s=%lu,warn=%d,drift_1k=%+.2f,max_fr_drift=%+.2f,"
                "pre_thd=%.2f,post_thd=%.2f,dthd=%+.2f,result=%s\n",
                label, (unsigned long)done_s, warn_cnt, drift_1k, max_fr_drift,
                pre_1k.thd_pct, post_1k.thd_pct, drift_thd, post_bad ? "NG" : "OK");

  char done_note[128];
  snprintf(done_note, sizeof(done_note),
           "# DONE elapsed_s=%lu warn=%d drift_1k=%+.2f max_fr_drift=%+.2f result=%s",
           (unsigned long)done_s, warn_cnt, drift_1k, max_fr_drift, post_bad ? "NG" : "OK");
  storage_append_csv(burn_csv, nullptr, done_note);

  ui_head("BURN DONE", label);
  M5.Display.setTextSize(3);
  M5.Display.setCursor(4, 24);
  M5.Display.setTextColor(post_bad ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.print(post_bad ? "NG" : "OK");
  ui_draw_fr_plot(112, 24, 124, 46, post_sw.f0_dbfs, pre_sw.f0_dbfs, !post_bad);

  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 54);
  M5.Display.printf("%luh%02lum warn:%d",
                    (unsigned long)(done_s / 3600UL),
                    (unsigned long)((done_s / 60UL) % 60UL), warn_cnt);
  M5.Display.setCursor(4, 74);
  M5.Display.printf("d1k:%+.2fdB  dFR:%+.2fdB", drift_1k, max_fr_drift);
  M5.Display.setCursor(4, 88);
  M5.Display.printf("THD:%.1f->%.1f%% RB:%.0fdB",
                    pre_1k.thd_pct, post_1k.thd_pct, post_1k.rb_db);
  M5.Display.setCursor(4, 100);
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.print("plot: Green=Pre  Cyan/Red=Post");
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  ui_hints("T=DUT  G=REF  R=8-vol", "B=Burn  W=Sig  D=Chk");
}

// ============================================================================
//  4) 跨主机外部参考源麦克风互校 (C 键)
//     用途: 三台不同主机(原厂/歌尔/AAC)各自板载 MEMS 麦有 ±1~2 dB 个体灵敏度差;
//          用同一台手机/音箱固定距离播放 1 kHz 稳态音, 三台机依次按 C 即可记录各自
//          麦接收基准电平到 NVS 与 SD 卡, PC 端对比报告自动扣除主机麦个体误差!
// ============================================================================
void test_mic_calibrate()
{
  const UnitProfile& up = storage_unit_profile();
  ui_head("MIC CAL", up.tag);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 26);
  M5.Display.print("Play external 1kHz steady tone");
  M5.Display.setCursor(4, 38);
  M5.Display.print("at FIXED distance, listening...");
  ui_hints("speaker is MUTED during cal", "keep position identical per host");

  audio_play_silence();
  delay(400);

  ToneAnalysis a;
  if (audio_capture(audio_cap_buf(), CAP_SAMPLES, 4000)) {
    a = dsp_analyze_tone(audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK, 1000.0f);
  }

  // 检验外部声源是否足够清晰、无削顶
  const bool valid_src = a.valid && (a.f0_dbfs > -55.0f) && (a.clip == 0) && (a.thdn_db < -6.0f);
  M5.Display.fillRect(0, 24, 240, 88, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 28);
  if (valid_src) {
    storage_save_mic_cal(a.f0_dbfs);
    storage_ensure_current_dir();
    storage_write_unit_meta(storage_current_dir());
    M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
    M5.Display.printf("CAL %.2f dB", a.f0_dbfs);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setCursor(4, 56);
    M5.Display.printf("Saved to NVS (%s / %s)", up.tag, storage_mac_id());
    M5.Display.setCursor(4, 70);
    M5.Display.printf("pk:%d  THD+N:%.1fdB", a.peak, a.thdn_db);
    Serial.printf("MIC_CAL,OK,unit=%s,mac=%s,f0_1k=%.2f,peak=%d,thdn=%.1f\n",
                  up.tag, storage_mac_id(), a.f0_dbfs, a.peak, a.thdn_db);
  } else {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.print("CAL FAIL");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setTextSize(1);
    M5.Display.setCursor(4, 56);
    M5.Display.printf("1kHz:%.1f dBFS  pk:%d  clip:%d", a.f0_dbfs, a.peak, a.clip);
    M5.Display.setCursor(4, 70);
    M5.Display.print("Need clear ext 1kHz (>-55dBFS)");
    Serial.printf("MIC_CAL,FAIL,unit=%s,mac=%s,f0_1k=%.2f,peak=%d,clip=%d,thdn=%.1f\n",
                  up.tag, storage_mac_id(), a.f0_dbfs, a.peak, a.clip, a.thdn_db);
  }
  ui_hints("press any key to return", "");
  const uint32_t t0 = millis();
  while (millis() - t0 < 3500) {
    if (ui_kbd_poll() || ui_serial_poll() || ui_btn_poll()) break;
    delay(20);
  }
}

// ============================================================================
//  5) 试听 / 底噪 / 硬件自检
// ============================================================================
void test_audition(int idx)
{
  if (idx < 0 || idx >= N_VOL) return;
  const float db = VOL_DB[idx];
  audio_set_volume_db(db);
  audio_gen_bandlimited_pink(audio_pink_buf(), PINK_SAMPLES, PINK_TEST_PK);

  ui_head("AUDITION", storage_current_label());
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 26);
  M5.Display.printf("vol %+d dB", (int)db);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 50);
  M5.Display.print("1kHz 3s ...");
  ui_hints("listen: 1kHz then pink", "any key = skip");

  const NoiseAnalysis nz = meas_noise_floor();

  audio_play_tone(1000.0f, SIG_AMP);
  uint32_t t0 = millis();
  while (millis() - t0 < 2500) {
    if (ui_kbd_poll() || ui_serial_poll()) break;
    delay(20);
  }
  ToneAnalysis t;
  if (audio_capture(audio_cap_buf(), CAP_SAMPLES, 4000)) {
    t = dsp_analyze_tone(audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK, 1000.0f);
  }

  M5.Display.fillRect(4, 50, 200, 12, TFT_BLACK);
  M5.Display.setCursor(4, 50);
  M5.Display.print("pink 3s ...");
  audio_play_buffer(audio_pink_buf(), PINK_SAMPLES);
  t0 = millis();
  while (millis() - t0 < 2500) {
    if (ui_kbd_poll() || ui_serial_poll()) break;
    delay(20);
  }
  NoiseAnalysis p;
  if (audio_capture(audio_cap_buf(), CAP_SAMPLES, 4000)) {
    p = dsp_analyze_noise(audio_cap_buf() + WARM_BLKS * BLK, TONE_BLKS * BLK, true);
  }
  audio_play_silence();

  const bool bad = dsp_tone_is_bad(t, 1000.0f, nz.rms_dbfs) || (p.clip > 0) || (p.pop > 0);
  M5.Display.fillRect(0, 24, 240, 88, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(4, 26);
  M5.Display.setTextColor(bad ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.printf("%+d dB  %s", (int)db, bad ? "NG" : "OK");
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 52);
  M5.Display.printf("1kHz:%.1f  THD:%.1f%%  RB:%.0f", t.f0_dbfs, t.thd_pct, t.rb_db);
  M5.Display.setCursor(4, 66);
  M5.Display.printf("pink:%.1f  noise:%.1f dBFS", p.rms_dbfs, nz.rms_dbfs);
  M5.Display.setCursor(4, 80);
  M5.Display.printf("pk:%d  clip:%d  pop:%d",
                    (t.peak > p.peak) ? t.peak : p.peak,
                    t.clip + p.clip, t.pop + p.pop);
  ui_hints("1-8=Aud  T=DUT  R=8-vol", "B=Burn  W=Sig  D=Chk");

  Serial.printf("AUDITION,%.0f,%.2f,%.2f,%.1f,%.2f,%.2f,%d,%d,%d,%s\n",
                db, t.f0_dbfs, t.thd_pct, t.rb_db, p.rms_dbfs, nz.rms_dbfs,
                (t.peak > p.peak) ? t.peak : p.peak,
                t.clip + p.clip, t.pop + p.pop, bad ? "NG" : "OK");
  delay(400);
}

void test_play_1khz()
{
  audio_set_volume_db(0.0f);
  ui_head("PLAY 1kHz");
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 40);
  M5.Display.printf("1000 Hz  amp=%d (~0.21W)", (int)SIG_AMP);
  audio_play_tone(1000.0f, SIG_AMP);
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    if (ui_kbd_poll() || ui_serial_poll()) break;
    delay(20);
  }
  audio_play_silence();
}

void test_noise_only()
{
  const NoiseAnalysis a = meas_noise_floor();
  const bool high = (!a.valid) || (a.rms_dbfs > (float)NOISE_MAX_DBFS);
  ui_head("NOISE FLOOR");
  M5.Display.setTextSize(3);
  M5.Display.setCursor(6, 30);
  M5.Display.setTextColor(high ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.printf("%.1f", a.rms_dbfs);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(6, 66);
  M5.Display.printf("dBFS  peak:%d  dc:%.1f", a.peak, a.dc_offset);
  M5.Display.setCursor(6, 80);
  M5.Display.setTextColor(high ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.printf("%s (limit %.0f dBFS)", high ? "TOO NOISY" : "QUIET OK", (float)NOISE_MAX_DBFS);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  ui_hints("PGA +24dB / ADC 0dB", "waiting ...");
  Serial.printf("NOISE,%.2f,%d,%.1f,%s\n",
                a.rms_dbfs, a.peak, a.dc_offset, high ? "NG" : "OK");
  delay(1800);
}

void test_self_check()
{
  // 若开机未插卡, 允许在自检时尝试重挂一次 (注: M5测试报告提示部分TF卡不支持热插拔)
  if (!storage_ready()) {
    if (storage_init()) storage_load_ref(s_ref);
  }
  const EsRegCheck   es = audio_check_es8311();
  const StorageStats st = storage_scan_stats();

  ui_head("SELF TEST", FW_VERSION);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 25);
  M5.Display.setTextColor(es.mismatch_count ? TFT_RED : TFT_GREEN, TFT_BLACK);
  M5.Display.printf("ES8311: %s (mis:%d)", es.mismatch_count ? "FAIL" : "OK", es.mismatch_count);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 37);
  M5.Display.printf("R14:%02X(+%ddB) R17:%02X R32:%02X",
                    es.pga_reg, (int)(es.pga_reg & 0x0Fu) * 3, es.adc_vol_reg, es.dac_vol_reg);
  M5.Display.setCursor(4, 49);
  M5.Display.printf("KBD:%s  SD:%s  REF:%s",
                    ui_kbd_ok() ? "OK" : "NG",
                    storage_ready() ? "OK(16M)" : "NO",
                    s_ref.loaded ? "YES" : "NO");
  M5.Display.setCursor(4, 61);
  M5.Display.printf("Vbat:%d mV  Heap:%u KB",
                    M5.Power.getBatteryVoltage(), (unsigned)(ESP.getFreeHeap() / 1024u));
  M5.Display.setCursor(4, 73);
  M5.Display.printf("/spk: %d dirs, %d files, %lu KB",
                    st.sample_dirs, st.total_files, (unsigned long)st.total_kb);
  const UnitProfile& up = storage_unit_profile();
  M5.Display.setCursor(4, 87);
  M5.Display.setTextColor(TFT_CYAN, TFT_BLACK);
  M5.Display.printf("%s(%s) Cal:%s", up.tag, storage_mac_id(),
                    up.mic_cal_ok ? "YES" : "NO");
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  ui_hints("press any key to return", "");

  Serial.printf("SELFTEST,fw=%s,unit=%s,mac=%s,mcal_ok=%d,mcal_db=%.2f,es_mis=%d,r14=0x%02X,r17=0x%02X,r32=0x%02X,"
                "kbd=%d,sd=%d,ref=%d,vbat=%d,heap=%u,dirs=%d,files=%d,kb=%lu\n",
                FW_VERSION, up.tag, storage_mac_id(), (int)up.mic_cal_ok,
                up.mic_cal_ok ? up.mic_cal_1k_dbfs : -999.0f,
                es.mismatch_count, es.pga_reg, es.adc_vol_reg, es.dac_vol_reg,
                (int)ui_kbd_ok(), (int)storage_ready(), (int)s_ref.loaded,
                M5.Power.getBatteryVoltage(), ESP.getFreeHeap(),
                st.sample_dirs, st.total_files, (unsigned long)st.total_kb);

  const uint32_t t0 = millis();
  while (millis() - t0 < 4000) {
    if (ui_kbd_poll() || ui_serial_poll() || ui_btn_poll()) break;
    delay(20);
  }
}
