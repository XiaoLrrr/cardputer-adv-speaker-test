#pragma once
#include <stdint.h>
#include "config.h"
#include "storage.h"

// ============================================================================
//  核心测试模式 (面向扬声器替代料导入验证)
//    - G : 录制原厂基准料 (REF) -> 存 /spk/REF/baseline.csv
//    - T : 待测替代料综合验证 (DUT) -> 底噪 + 1kHz + 16点扫频FR/THD/R&B + 粉噪 + REF对比
//    - R : 8 档音量阶梯 (-30~0 dB) -> 线性度/削顶拐点/THD/无声/底噪全检
//    - B : 24h 可靠性老化 -> 老化前/中/后频响与 THD 漂移监控 (支持粉噪/扫频/1kHz 切换)
//    - W : 循环切换老化激励信号模式
//    - 1~8 / P / M / D : 分档试听 / 1kHz试听 / 实时底噪 / 硬件自检
// ============================================================================

void           test_init();
bool           test_ref_loaded();
BurnSignalMode test_burn_mode();
BurnSignalMode test_cycle_burn_mode();

void test_run_qual(bool is_ref);
void test_run_ladder();
void test_run_burn();
void test_mic_calibrate();
void test_audition(int idx);
void test_play_1khz();
void test_noise_only();
void test_self_check();
