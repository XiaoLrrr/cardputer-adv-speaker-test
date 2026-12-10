/*
 * ============================================================================
 *  Cardputer-Adv 扬声器替代料验证固件 (v2.0.0-qual)
 * ============================================================================
 *  全按键脱机操作 (同时支持串口指令与 @LABEL=<样品名> 自动化):
 *    G     录制原厂基准料 REF (底噪 + 1kHz + 16点扫频FR/THD/R&B + 粉噪 -> /spk/REF)
 *    T     待测替代料综合测试 DUT (自动新建 /spk/S001.. 目录 + 与 REF 对比判定)
 *    R     8 档音量阶梯 (-30~0 dB, 含无声/底噪/单调性/THD/削顶拐点 + 17 WAV)
 *    B/S   开始 / 停止 24h 老化 (含老化前/中/后 16点频响与 THD 漂移监控)
 *    W     切换老化激励模式 (PINK6dB 带限粉噪 / SWEEP 循环扫频 / 1kHz 正弦)
 *    1~8   分档试听 (同时支持键盘与串口)
 *    P     纯试听 1 kHz 3s
 *    M     实时底噪检测
 *    D     硬件自检 (ES8311/增益/键盘/SD/电量/REF/文件统计)
 *    G0    侧边按钮: 短按 = T(替代料测试), 长按 2s = 开始/停止老化
 * ============================================================================
 */

#include <Arduino.h>
#include <M5Unified.h>
#include "audio_hal.h"
#include "config.h"
#include "storage.h"
#include "test_modes.h"
#include "ui_input.h"

static bool s_audio_ok = false;

void setup()
{
  Serial.begin(115200);
  delay(500);

  auto cfg = M5.config();
  cfg.internal_spk = false; // 禁用 M5Unified 内部音频, 避免与全双工 I2S 抢时钟
  cfg.internal_mic = false;
  M5.begin(cfg);

  ui_init();
  storage_load_unit_profile(); // 从 NVS 读取本机角色 (OEM/GOERTEK/AAC) 与麦互校值
  storage_init();
  s_audio_ok = audio_begin();

  if (s_audio_ok) {
    // ES8311 上电约 1 s 内 ADC 路径稳定建立, 先预热后静置
    audio_play_tone(1000.0f, SIG_AMP);
    delay(1200);
    audio_play_silence();
    delay(1000);
  }

  randomSeed((uint32_t)ESP.getEfuseMac());
  const float pink_rms = audio_gen_bandlimited_pink(audio_pink_buf(), PINK_SAMPLES, PINK_TEST_PK);
  test_init();

  Serial.printf("BOOT,spk-qual,fw=%s,unit=%s,mac=%s,mcal=%d,audio=%d,sd=%d,kbd=%d,ref=%d,pga_db=%d,pink_rms=%.1f,heap=%u\n",
                FW_VERSION, storage_unit_profile().tag, storage_mac_id(),
                (int)storage_unit_profile().mic_cal_ok, (int)s_audio_ok, (int)storage_ready(),
                (int)ui_kbd_ok(), (int)test_ref_loaded(), (int)MIC_PGA_STEP * 3,
                pink_rms, ESP.getFreeHeap());
  Serial.println("KEYS: U=unit(OEM/GOERTEK/AAC) C=mic_cal G=REF T=DUT R=ladder B=burn W=mode 1-8=aud P=1kHz M=noise D=chk @UNIT= / @LABEL=");

  ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
  if (!s_audio_ok) {
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.setCursor(4, 106);
    M5.Display.print("ERROR: I2S/ES8311 INIT FAIL");
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  }
}

void loop()
{
  // 侧边 G0 按钮: 与 README 严格一致 -> 短按=T(替代料测试), 长按2s=开始老化
  const int be = ui_btn_poll();
  if (be == 1) {
    Serial.println("BTN,short");
    if (s_audio_ok) test_run_qual(false);
  } else if (be == 2) {
    Serial.println("BTN,long");
    if (s_audio_ok) test_run_burn();
  }

  char cmd = ui_kbd_poll();
  if (cmd) {
    Serial.printf("KEY,%c\n", cmd);
  } else {
    cmd = ui_serial_poll();
  }

  if (cmd) {
    switch (cmd) {
      case 'u': case 'U':
        storage_cycle_unit_role();
        Serial.printf("UNIT,%s,mac=%s\n", storage_unit_profile().tag, storage_mac_id());
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      case 'c': case 'C':
        if (s_audio_ok) test_mic_calibrate();
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      case 'g': case 'G':
        if (s_audio_ok) test_run_qual(true);
        break;
      case 't': case 'T':
        if (s_audio_ok) test_run_qual(false);
        break;
      case 'r': case 'R':
        if (s_audio_ok) test_run_ladder();
        break;
      case 'b': case 'B':
        if (s_audio_ok) test_run_burn();
        break;
      case 'w': case 'W':
        test_cycle_burn_mode();
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      case 's': case 'S':
        audio_play_silence();
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      case 'p': case 'P':
        if (s_audio_ok) test_play_1khz();
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      case 'm': case 'M':
        if (s_audio_ok) test_noise_only();
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      case 'd': case 'D':
        test_self_check();
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      case '1': case '2': case '3': case '4':
      case '5': case '6': case '7': case '8':
        if (s_audio_ok) test_audition(cmd - '1'); // 修复旧版串口误用 c-'1' 的 Bug
        ui_home(s_audio_ok, storage_ready(), test_ref_loaded(), test_burn_mode());
        break;
      default:
        break;
    }
  }

  delay(15);
}
