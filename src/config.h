#pragma once
#include <Arduino.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ============================================================================
//  Cardputer-Adv 扬声器替代料验证固件 — 硬件与声学参数配置
//
//  所有电气参数均依据官方原理图 (Sch_M5CardputerAdv_v1.0.pdf) 与器件手册核算:
//    1. 电源轨 : SY8089 输出 +3.32V (R11=68k, R13=15k), 驱动 NS4150B (VCC 经 FB3)
//               ES8311 AVDD 经 R24=33R 滤波 (~8mA -> 实际 AVDD ≈ 3.04V)
//    2. Codec  : ES8311 (I2C 0x18), 单端 OUTP -> C30(22uF) -> DAC_P, OUTN 悬空
//               0 dBFS 满幅单端输出 V_dac ≈ 0.85 ~ 0.92 Vrms
//    3. 功放   : NS4150B (MSOP8), R16=R17=100k, C13=C15=100nF (HPF fc=15.9Hz)
//               手册 V1.1 §9.9: 内部 Rf=240k -> 闭环增益 Av = 240k/100k = 2.4 (+7.6 dB)
//               0 dBFS 正弦时扬声器端 V_spk ≈ 2.04 ~ 2.21 Vrms (pk 2.88 ~ 3.12V)
//               手册 3.3V / 8Ω 实测曲线: THD=1% 上限 ~0.58W (2.15 Vrms), THD=10% ~0.72W
//    4. 耳机检测: HP_DET 经 Q4(2N7002T) 硬件拉低 AMP_EN -> 插耳机时功放硬件关断
//    5. 麦克风 : MSM381A3729H9BPC (模拟 MEMS, -38 dBV/Pa, SNR 65 dB, AOP 123 dB SPL)
// ============================================================================

static constexpr const char* FW_VERSION = "2.1.0-multihost";

// ---- 采样率与硬件引脚 (Sch_M5CardputerAdv_v1.0) ----
static constexpr uint32_t SR = 48000;

static constexpr uint8_t ES8311_ADDR  = 0x18;
static constexpr int     PIN_I2S_BCK  = 41;
static constexpr int     PIN_I2S_WS   = 43;
static constexpr int     PIN_I2S_DOUT = 42;
static constexpr int     PIN_I2S_DIN  = 46;

static constexpr uint8_t TCA_ADDR     = 0x34;
static constexpr int     PIN_BTN      = 0;     // 侧边 G0 按键

static constexpr int     PIN_SD_SCK   = 40;
static constexpr int     PIN_SD_MOSI  = 14;
static constexpr int     PIN_SD_MISO  = 39;
static constexpr int     PIN_SD_CS    = 12;

// ---- ES8311 增益配置 ----
// 模拟 PGA 优先于数字放大: 避免原版 0dB PGA + 32dB 数字放大导致的底噪虚高与数字假削顶
// 0x14 bit[3:0]: 0=0dB .. 8=+24dB .. 10=+30dB (3 dB/步); bit[5:4]=01 选 MIC1P-MIC1N 差分
#ifndef MIC_PGA_STEP
#define MIC_PGA_STEP 8          // 默认 +24 dB 模拟 PGA (留约 10 dB ADC 余量防替代料高灵敏度顶满)
#endif
#ifndef ADC_VOL_REG
#define ADC_VOL_REG 0xBF        // 默认 0xBF = 0 dB 数字增益 (0.5 dB/步, 不引入数字削顶)
#endif
static constexpr uint8_t DAC_VOL_0DB = 0xBF;   // ES8311 DAC 0 dB

// ---- 测试激励幅度 (DAC = 0 dB 下) ----
// 正弦 amp=20000 (-4.3 dBFS): 扬声器实得 ~1.31 Vrms -> ~0.215 W (8Ω), 功放 THD < 0.2%
static constexpr int16_t SIG_AMP      = 20000;
// 扫频测试幅度同 SIG_AMP, 保证功放处于极低失真线性区, 测出的失真代表扬声器本体
static constexpr int16_t SWEEP_AMP    = 20000;
// 测试用带限粉噪 (300Hz-6kHz, 6 dB 峰值因数): 峰值限 28000 -> RMS ~14000 (-7.4 dBFS) -> ~0.21 W
static constexpr int16_t PINK_TEST_PK = 28000;

// ---- 音量阶梯 (-30 dB ~ 0 dB, 8 档) ----
static const float VOL_DB[] = { -30, -25, -20, -15, -10, -6, -3, 0 };
static constexpr int N_VOL = (int)(sizeof(VOL_DB) / sizeof(VOL_DB[0]));

// ---- 16 点 ISO 1/3 倍频程扫频表 (全为 5 Hz 整数倍 -> 200 ms 窗口零频谱泄漏) ----
static const uint16_t SWEEP_HZ[] = {
  250, 315, 400, 500, 630, 800, 1000, 1250,
  1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000
};
static constexpr int N_SWEEP = (int)(sizeof(SWEEP_HZ) / sizeof(SWEEP_HZ[0]));
static constexpr int IDX_1KHZ = 6;             // SWEEP_HZ[6] == 1000 Hz
// 频响一致性考核主频段: 微型 1W 腔体喇叭有效工作区 400 Hz ~ 6300 Hz
static constexpr uint16_t FR_BAND_MIN_HZ = 400;
static constexpr uint16_t FR_BAND_MAX_HZ = 6300;

// ---- 采集块与缓冲长度 (SRAM 受控于 ~175 KB, 适配 ESP32-S3FN8 无 PSRAM) ----
static constexpr uint32_t BLK           = 1200;  // 25 ms @ 48 kHz
static constexpr uint32_t TONE_BLKS     = 40;    // 1.0 s (1 kHz / 粉噪主测)
static constexpr uint32_t WARM_BLKS     = 6;     // 0.15 s 丢弃瞬态
static constexpr uint32_t NOISE_BLKS    = 24;    // 0.6 s 底噪
static constexpr uint32_t SWEEP_WARM    = 4800;  // 100 ms 扫频稳态建立
static constexpr uint32_t SWEEP_MEAS    = 9600;  // 200 ms 扫频测量 (Δf = 5 Hz)
static constexpr uint32_t CAP_SAMPLES   = (TONE_BLKS + WARM_BLKS) * BLK; // 55200 = 110.4 KB
static constexpr uint32_t PINK_SAMPLES  = 32768; // 0.683 s 无缝循环粉噪 = 65.5 KB

// ============================================================================
//  科学测试界限 (面向 8Ω / 1W 微型扬声器替代料导入验证, 均可用 build_flags 覆写)
// ============================================================================

// 1) 绝对健康红线 (单颗独立检验)
static constexpr int   CLIP_LEVEL       = 32000; // 削顶样点门限 (~ -0.2 dBFS)
static constexpr int   CLIP_RUN         = 6;     // 连续 >= 6 样点视为削顶
static constexpr float POP_STEP_MULT    = 2.5f;  // 频率自适应跳变系数 (相对理论最大步长)
static constexpr int   POP_STEP_FLOOR   = 2500;  // 最低跳变门限 (防极低频微噪声误触发)
static constexpr float POP_BLOCK_DB     = 10.0f; // 粉噪 25 ms 块能量相对中位数突跳门限 (dB)

#ifndef NOISE_MAX_DBFS
#define NOISE_MAX_DBFS -42.0f                    // 环境/电路底噪上限 (PGA=+24dB/Dig=0dB 安静室约 -58~-65 dBFS)
#endif
#ifndef MIN_SNR_1K_DB
#define MIN_SNR_1K_DB 15.0f                      // 1 kHz 基波相对底噪最小信噪比 (低于此判无声/耳机插入/断路)
#endif
#ifndef MIN_TONE_DBFS
#define MIN_TONE_DBFS -65.0f                     // 绝对无声门限 (双重保险)
#endif
#ifndef MAX_THD_MID_PCT
#define MAX_THD_MID_PCT 10.0f                    // >= 800 Hz 谐波失真上限 (微型喇叭 >10% 已明显破音)
#endif
#ifndef MAX_THD_LOW_PCT
#define MAX_THD_LOW_PCT 15.0f                    // < 800 Hz 谐振区谐波失真上限 (允许低频大冲程稍宽)
#endif
#ifndef MAX_RB_DB
#define MAX_RB_DB -22.0f                         // Rub & Buzz (H6~H15 高阶残差相对基波) 上限 (~8%, 正常 < -30 dB)
#endif

// 2) 相对原厂基准 (REF vs DUT) 替代料一致性判据 (IQC / 承认书常用标准)
#ifndef REF_TOL_1K_DB
#define REF_TOL_1K_DB 3.0f                       // 同主机(或已完成C键麦互校): 1 kHz 灵敏度偏差上限 ±3.0 dB
#endif
#ifndef REF_TOL_1K_XHOST_DB
#define REF_TOL_1K_XHOST_DB 4.5f                 // 跨主机未做麦互校: 计入 MEMS 麦个体 ±1dB 与装配误差, 放宽至 ±4.5 dB
#endif
#ifndef REF_TOL_FR_DB
#define REF_TOL_FR_DB 4.0f                       // 400Hz~6.3kHz 扣除整体平移后的频响形状偏差上限 ±4.0 dB (跨主机依然严格)
#endif
#ifndef REF_TOL_FR_ABS_DB
#define REF_TOL_FR_ABS_DB 5.0f                   // 400Hz~6.3kHz 逐点绝对电平偏差上限 ±5.0 dB (同主机/已互校)
#endif
#ifndef REF_TOL_THD_ADD_PCT
#define REF_TOL_THD_ADD_PCT 3.0f                 // 1 kHz THD 相对原厂允许增幅上限 (+3.0%)
#endif

// 主机厂商角色预设 (开机按 U 切换并存 NVS 掉电保持, 避免三台主机目录撞名)
enum UnitRole : uint8_t {
  UNIT_OEM     = 0,  // 原厂扬声器主机
  UNIT_GOERTEK = 1,  // 歌尔扬声器主机
  UNIT_AAC     = 2,  // AAC 扬声器主机
  UNIT_DUT     = 3,  // 其他替代料主机
};

// 3) 24h 老化参数 (默认带限 6 dB CF 粉噪: ~0.26 W 连续平均 / ~0.55 W 峰值, 接近 3.3V 供电热极限)
enum BurnSignalMode : uint8_t {
  BURN_SIG_PINK  = 0,  // 300Hz-6kHz 带限 6 dB CF 粉噪 (推荐: 贴近真实节目谱的热+机械老化)
  BURN_SIG_SWEEP = 1,  // 300Hz-4kHz 循环对数扫频 (~0.45 W, 强考核音圈机械疲劳与擦音)
  BURN_SIG_1KHZ  = 2,  // 1 kHz 连续正弦 (~0.45 W, 传统单频热负荷)
};

#ifndef BURN_MODE_DEFAULT
#define BURN_MODE_DEFAULT 0                      // 默认 BURN_SIG_PINK
#endif
#ifndef BURN_SINE_AMP
#define BURN_SINE_AMP 29000                      // 正弦/扫频老化幅度 (-1.06 dBFS -> ~1.90 Vrms -> ~0.45 W @ 8Ω)
#endif
#ifndef BURN_PINK_PEAK
#define BURN_PINK_PEAK 31000                     // 6 dB CF 带限粉噪峰值 -> RMS ~15500 (-6.5 dBFS -> ~0.26 W avg / 0.55 W pk)
#endif
#ifndef BURN_HOURS
#define BURN_HOURS 24
#endif
#ifndef BURN_LOG_S
#define BURN_LOG_S 600                           // 默认每 10 分钟点检一次 (144 点/24h)
#endif
#ifndef BURN_DRIFT_WARN_DB
#define BURN_DRIFT_WARN_DB 2.0f                  // 老化期间/老化后 1 kHz 灵敏度漂移告警线 ±2.0 dB
#endif
#ifndef BURN_DRIFT_FAIL_DB
#define BURN_DRIFT_FAIL_DB 3.0f                  // 老化后灵敏度漂移失效线 ±3.0 dB
#endif
#ifndef BURN_FR_DRIFT_FAIL_DB
#define BURN_FR_DRIFT_FAIL_DB 3.5f               // 老化后频响最大漂移失效线 ±3.5 dB
#endif
