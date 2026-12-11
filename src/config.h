#pragma once
#include <Arduino.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ============================================================================
//  Cardputer-Adv 扬声器测试播放固件 (spk-qc)
//  用途: 纯放音激励源 (收音/判据由外部声级计、录音设备或音频分析仪完成)
//  目标: 1) 检测爆音 / 削波 (内置 10 ms 平滑淡入淡出, 杜绝固件换档咔嗒误报)
//        2) 验证相同档位下分贝一致 (固定 8 档精确 ES8311 DAC 寄存器与恒定幅度)
// ============================================================================

static constexpr const char* FW_VERSION = "1.0.0-qc";

// ---- 采样率与硬件引脚 (Sch_M5CardputerAdv_v1.0) ----
static constexpr uint32_t SR = 48000;

static constexpr uint8_t ES8311_ADDR  = 0x18;
static constexpr int     PIN_I2S_BCK  = 41;
static constexpr int     PIN_I2S_WS   = 43;
static constexpr int     PIN_I2S_DOUT = 42;

static constexpr uint8_t TCA_ADDR     = 0x34;
static constexpr int     PIN_BTN      = 0;     // 侧边 G0 按键

// ---- ES8311 DAC 音量基准 ----
static constexpr uint8_t DAC_VOL_0DB  = 0xBF;  // 0.0 dB (0.5 dB/步)

// ---- 8 档音量阶梯 (-30 dB ~ 0 dB, 全部为 0.5 dB 整数倍, 跨机寄存器完全一致) ----
static const int8_t VOL_DB[] = { -30, -25, -20, -15, -10, -6, -3, 0 };
static constexpr int N_VOL = (int)(sizeof(VOL_DB) / sizeof(VOL_DB[0]));

// ---- 播放激励信号模式 ----
enum QcSignalMode : uint8_t {
  QC_SIG_1KHZ_STD = 0, // 1 kHz 标准电平 (amp=20000, -4.3 dBFS -> ~0.215W @ 0dB, 线性区测同档分贝一致)
  QC_SIG_1KHZ_MAX = 1, // 1 kHz 高电平   (amp=30000, -0.8 dBFS -> ~0.49W  @ 0dB, 考核大音量削波/破音)
  QC_SIG_SWEEP    = 2, // 300 Hz~4 kHz 循环对数扫频 (amp=20000, 扫出谐振异响/擦音)
};

// ---- 可覆写测试参数 (可在 platformio.ini build_flags 调整) ----
#ifndef QC_SIG_DEFAULT
#define QC_SIG_DEFAULT 0             // 默认 0 = 1kHz 标准电平
#endif
#ifndef QC_TONE_HZ
#define QC_TONE_HZ 1000.0f           // 默认单频测试频率 (Hz)
#endif
#ifndef QC_AMP_STD
#define QC_AMP_STD 20000             // 标准电平 (-4.3 dBFS -> ~1.31 Vrms -> ~0.215 W @ 8Ω, 功放 THD < 0.2%)
#endif
#ifndef QC_AMP_MAX
#define QC_AMP_MAX 30000             // 高电平   (-0.8 dBFS -> ~1.97 Vrms -> ~0.49 W  @ 8Ω, 逼近 3.3V 削波边界)
#endif
#ifndef STEP_PLAY_MS
#define STEP_PLAY_MS 1000            // 自动 8 档每档稳态播放时长 (ms)
#endif
#ifndef STEP_GAP_MS
#define STEP_GAP_MS 250              // 自动 8 档档间静音间隔 (ms), 含淡出与切换 DAC 音量
#endif
#ifndef RAMP_MS
#define RAMP_MS 10                   // 启停平滑淡入/淡出时长 (ms), 杜绝软件换档咔嗒声
#endif
