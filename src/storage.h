#pragma once
#include <stdint.h>
#include "config.h"

// ============================================================================
//  SD 卡存储与原厂基准 (REF) 管理
//  - SPI 时钟 16 MHz (依据 M5Stack Cardputer-Adv 测试报告 M5-WI-YF-002 6 品牌实测基准)
//  - 原厂基准存于 /spk/REF/baseline.csv, 开机自动加载
//  - 替代料按样品建独立目录 /spk/S001/, /spk/S002/ 或自定义 @LABEL, 绝不覆盖历史数据
// ============================================================================

struct RefBaseline {
  bool  loaded                    = false;
  float noise_dbfs                = -999.0f;
  float tone_1k_f0_dbfs           = -999.0f;
  float tone_1k_thd_pct           = 0.0f;
  float tone_1k_rb_db             = -99.0f;
  float pink_dbfs                 = -999.0f;
  float sweep_f0_dbfs[N_SWEEP]    = {};
  float sweep_thd_pct[N_SWEEP]    = {};
  float sweep_rb_db[N_SWEEP]      = {};
  char  device_mac[16]            = {};
  char  unit_tag[16]              = {};
  bool  mic_cal_ok                = false;
  float mic_cal_1k_dbfs           = -999.0f;
};

struct UnitProfile {
  UnitRole role            = UNIT_OEM;
  char     tag[16]         = "OEM";   // OEM / GOERTEK / AAC / DUT 或 @UNIT=自定义
  bool     mic_cal_ok      = false;
  float    mic_cal_1k_dbfs = -999.0f; // 外部固定 1kHz 声源接收电平 (用于消除跨主机麦个体差)
};

// 初始化或重挂 SD 卡 & 加载本机 NVS 配置 (厂商角色 / 麦互校值)
bool               storage_init();
bool               storage_ready();
void               storage_load_unit_profile();
const UnitProfile& storage_unit_profile();
void               storage_cycle_unit_role();
void               storage_set_unit_tag(const char* tag);
void               storage_save_mic_cal(float f0_1k_dbfs);
void               storage_clear_mic_cal();
void               storage_write_unit_meta(const char* dir);

// 获取设备唯一 6-hex 后缀 MAC ID (写入 CSV 溯源母板)
const char* storage_mac_id();

// 单次测试 WAV 成功计数 (每轮测试前显式清零, 修复旧版累加 Bug)
void storage_reset_wav_count();
int  storage_wav_count();

// 样品目录管理
void        storage_set_next_label(const char* label); // 串口 @LABEL=xxx 设置下一次目录名
void        storage_begin_sample_dir(bool is_ref, char* out_dir, size_t out_dir_sz,
                                     char* out_label, size_t out_label_sz);
const char* storage_current_dir();
const char* storage_current_label();
void        storage_ensure_current_dir();
void        storage_remove(const char* path);

// 原厂基准读写 (/spk/REF/baseline.csv)
bool storage_load_ref(RefBaseline& ref);
bool storage_save_ref(const RefBaseline& ref);

// 写入一行 CSV (若文件不存在则先写表头)
bool storage_append_csv(const char* path, const char* header, const char* line);

// 保存 16-bit mono 48 kHz WAV 文件
bool storage_save_wav(const char* path, const int16_t* pcm, uint32_t n);

// 统计 /spk 目录下样品目录与文件信息 (自检用)
struct StorageStats {
  int      sample_dirs;
  int      total_files;
  uint32_t total_kb;
  bool     has_ref_file;
};
StorageStats storage_scan_stats();
