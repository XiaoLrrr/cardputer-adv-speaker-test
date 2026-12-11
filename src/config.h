#pragma once
#include <Arduino.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ============================================================================
//  Cardputer-Adv 扬声器纯老化固件 — 硬件与激励参数配置
//
//  电气链路依据官方原理图 (Sch_M5CardputerAdv_v1.0.pdf) 与器件手册核算:
//    - +3.3V 电源: SY8089 (~3.32V), 24h 老化请接入 >= 1A USB 电源
//    - Codec     : ES8311 (I2C 0x18), OUTP 经 C30(22uF) 驱动功放
//    - 功放      : NS4150B, 闭环增益 Av = 2.4 (+7.6 dB), 3.3V/8Ω 下 THD=1% ≈ 0.58W
//    - 耳机检测  : 插 3.5 mm 耳机时 HP_DET 硬件关断功放, 老化前请拔掉耳机
// ============================================================================

static constexpr const char* FW_VERSION = "1.0.0-burn";

// ---- 采样率与硬件引脚 (Sch_M5CardputerAdv_v1.0) ----
static constexpr uint32_t SR = 48000;

static constexpr uint8_t ES8311_ADDR  = 0x18;
static constexpr int     PIN_I2S_BCK  = 41;
static constexpr int     PIN_I2S_WS   = 43;
static constexpr int     PIN_I2S_DOUT = 42;

static constexpr uint8_t TCA_ADDR     = 0x34;
static constexpr int     PIN_BTN      = 0;     // 侧边 G0 按键

// ---- ES8311 DAC 音量 ----
static constexpr uint8_t DAC_VOL_0DB  = 0xBF;  // 0 dB

// ---- 无缝循环粉噪缓冲长度 (32768 * 2 = 65.5 KB) ----
static constexpr uint32_t PINK_SAMPLES = 32768; // ~0.683 s @ 48 kHz

// ---- 老化激励信号模式 ----
enum BurnSignalMode : uint8_t {
  BURN_SIG_PINK  = 0,  // 300Hz-6kHz 带限 6 dB CF 粉噪 (~0.26 W avg / 0.55 W pk)
  BURN_SIG_SWEEP = 1,  // 300Hz-4kHz 循环对数扫频 (~0.45 W)
  BURN_SIG_1KHZ  = 2,  // 1 kHz 连续正弦 (~0.45 W)
};

// ---- 老化参数 (均可通过 platformio.ini 的 build_flags 覆写) ----
#ifndef BURN_MODE_DEFAULT
#define BURN_MODE_DEFAULT 0          // 0=PINK6dB, 1=SWEEP, 2=1kHz
#endif
#ifndef BURN_SINE_AMP
#define BURN_SINE_AMP 29000          // 正弦/扫频幅度 (-1.06 dBFS -> ~1.90 Vrms -> ~0.45 W @ 8Ω)
#endif
#ifndef BURN_PINK_PEAK
#define BURN_PINK_PEAK 31000         // 6 dB CF 粉噪峰值 -> RMS ~15500 (~0.26 W avg / 0.55 W pk)
#endif
#ifndef BURN_HOURS
#define BURN_HOURS 24                // 老化总时长 (小时); 设为 0 表示不限时连续老化
#endif
#ifndef BURN_SERIAL_LOG_S
#define BURN_SERIAL_LOG_S 60         // 老化期间串口心跳打印间隔 (秒)
#endif
