#include "storage.h"
#include <Arduino.h>
#include <Preferences.h>
#include <SD.h>
#include <SPI.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static SPIClass    s_sd_spi(HSPI);
static bool        s_sd_inited = false;
static bool        s_sd_ok     = false;
static int         s_wav_ok    = 0;
static UnitProfile s_unit;

static char        s_mac_id[16]     = {};
static char        s_next_label[24] = {};
static char        s_cur_dir[56]    = "/spk/OEM_000000_01";
static char        s_cur_label[32]  = "OEM_000000_01";

static const char* role_default_tag(UnitRole r)
{
  switch (r) {
    case UNIT_OEM:     return "OEM";
    case UNIT_GOERTEK: return "GOERTEK";
    case UNIT_AAC:     return "AAC";
    case UNIT_DUT:     return "DUT";
    default:           return "OEM";
  }
}

static void ensure_mac_id()
{
  if (s_mac_id[0]) return;
  const uint64_t mac = ESP.getEfuseMac();
  snprintf(s_mac_id, sizeof(s_mac_id), "%06lX", (unsigned long)((mac >> 24) & 0xFFFFFFULL));
}

const char* storage_mac_id()
{
  ensure_mac_id();
  return s_mac_id;
}

bool storage_init()
{
  ensure_mac_id();
  if (s_sd_ok) SD.end();
  if (!s_sd_inited) {
    s_sd_spi.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI);
    s_sd_inited = true;
  }
  // 16 MHz SPI: 对齐 M5Stack Cardputer-Adv 测试报告 6 品牌 TF 卡兼容性实测结论
  s_sd_ok = SD.begin(PIN_SD_CS, s_sd_spi, 16000000);
  if (s_sd_ok && !SD.exists("/spk")) {
    SD.mkdir("/spk");
  }
  return s_sd_ok;
}

bool storage_ready() { return s_sd_ok; }

void storage_reset_wav_count() { s_wav_ok = 0; }
int  storage_wav_count()       { return s_wav_ok; }

static void sanitize_label(const char* src, char* dst, size_t dst_sz)
{
  size_t j = 0;
  for (size_t i = 0; src && src[i] && j + 1 < dst_sz; i++) {
    const char ch = src[i];
    if ((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z')
        || (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') {
      dst[j++] = ch;
    }
  }
  dst[j] = '\0';
}

void storage_load_unit_profile()
{
  ensure_mac_id();
  Preferences prefs;
  if (prefs.begin("spkqual", true)) {
    const uint8_t r = prefs.getUChar("role", (uint8_t)UNIT_OEM);
    s_unit.role = (r <= (uint8_t)UNIT_DUT) ? (UnitRole)r : UNIT_OEM;
    String tag = prefs.getString("tag", role_default_tag(s_unit.role));
    sanitize_label(tag.c_str(), s_unit.tag, sizeof(s_unit.tag));
    if (!s_unit.tag[0]) snprintf(s_unit.tag, sizeof(s_unit.tag), "%s", role_default_tag(s_unit.role));
    s_unit.mic_cal_ok      = prefs.getBool("mcal_ok", false);
    s_unit.mic_cal_1k_dbfs = prefs.getFloat("mcal_db", -999.0f);
    prefs.end();
  } else {
    s_unit = UnitProfile();
    snprintf(s_unit.tag, sizeof(s_unit.tag), "%s", role_default_tag(s_unit.role));
  }
  snprintf(s_cur_label, sizeof(s_cur_label), "%s_%s_01", s_unit.tag, s_mac_id);
  snprintf(s_cur_dir, sizeof(s_cur_dir), "/spk/%s", s_cur_label);
}

const UnitProfile& storage_unit_profile() { return s_unit; }

static void persist_unit_profile()
{
  Preferences prefs;
  if (prefs.begin("spkqual", false)) {
    prefs.putUChar("role", (uint8_t)s_unit.role);
    prefs.putString("tag", s_unit.tag);
    prefs.putBool("mcal_ok", s_unit.mic_cal_ok);
    prefs.putFloat("mcal_db", s_unit.mic_cal_1k_dbfs);
    prefs.end();
  }
}

void storage_cycle_unit_role()
{
  s_unit.role = (UnitRole)(((uint8_t)s_unit.role + 1u) % 4u);
  snprintf(s_unit.tag, sizeof(s_unit.tag), "%s", role_default_tag(s_unit.role));
  persist_unit_profile();
  snprintf(s_cur_label, sizeof(s_cur_label), "%s_%s_01", s_unit.tag, storage_mac_id());
  snprintf(s_cur_dir, sizeof(s_cur_dir), "/spk/%s", s_cur_label);
}

void storage_set_unit_tag(const char* tag)
{
  char clean[16];
  sanitize_label(tag, clean, sizeof(clean));
  if (!clean[0]) return;
  snprintf(s_unit.tag, sizeof(s_unit.tag), "%s", clean);
  if (strcasecmp(clean, "OEM") == 0)          s_unit.role = UNIT_OEM;
  else if (strcasecmp(clean, "GOERTEK") == 0) s_unit.role = UNIT_GOERTEK;
  else if (strcasecmp(clean, "AAC") == 0)     s_unit.role = UNIT_AAC;
  else                                        s_unit.role = UNIT_DUT;
  persist_unit_profile();
}

void storage_save_mic_cal(float f0_1k_dbfs)
{
  s_unit.mic_cal_ok      = true;
  s_unit.mic_cal_1k_dbfs = f0_1k_dbfs;
  persist_unit_profile();
}

void storage_clear_mic_cal()
{
  s_unit.mic_cal_ok      = false;
  s_unit.mic_cal_1k_dbfs = -999.0f;
  persist_unit_profile();
}

void storage_write_unit_meta(const char* dir)
{
  if (!s_sd_ok || !dir || !dir[0]) return;
  char path[72];
  snprintf(path, sizeof(path), "%s/UNIT.CSV", dir);
  File f = SD.open(path, FILE_WRITE);
  if (!f) return;
  f.println("unit_tag,mac,mic_cal_ok,mic_cal_1k_dbfs,pga_db,adc_reg,fw");
  f.printf("%s,%s,%d,%.2f,%d,0x%02X,%s\n",
           s_unit.tag, storage_mac_id(), (int)s_unit.mic_cal_ok,
           s_unit.mic_cal_ok ? s_unit.mic_cal_1k_dbfs : -999.0f,
           (int)MIC_PGA_STEP * 3, (unsigned)ADC_VOL_REG, FW_VERSION);
  f.close();
}

void storage_set_next_label(const char* label)
{
  sanitize_label(label, s_next_label, sizeof(s_next_label));
}

// 按 "<UNIT>_<MAC>_" 前缀扫描下一个序号, 多主机共用一卡或合卡汇总均 100% 不撞名
static uint32_t find_next_sample_index(const char* prefix)
{
  static uint32_t s_mem_idx = 0;
  if (!s_sd_ok) return ++s_mem_idx;

  const size_t plen = strlen(prefix);
  uint32_t max_idx = 0;
  File dir = SD.open("/spk");
  if (dir) {
    File f;
    while ((f = dir.openNextFile())) {
      const char* nm   = f.name();
      const char* base = strrchr(nm, '/');
      base = base ? (base + 1) : nm;
      if (strncmp(base, prefix, plen) == 0 && base[plen] >= '0' && base[plen] <= '9') {
        const uint32_t v = (uint32_t)strtoul(base + plen, nullptr, 10);
        if (v > max_idx) max_idx = v;
      }
      f.close();
    }
    dir.close();
  }
  s_mem_idx = max_idx + 1;
  return s_mem_idx;
}

void storage_begin_sample_dir(bool is_ref, char* out_dir, size_t out_dir_sz,
                              char* out_label, size_t out_label_sz)
{
  ensure_mac_id();
  if (is_ref) {
    snprintf(s_cur_label, sizeof(s_cur_label), "REF");
    snprintf(s_cur_dir, sizeof(s_cur_dir), "/spk/REF");
  } else if (s_next_label[0]) {
    snprintf(s_cur_label, sizeof(s_cur_label), "%s", s_next_label);
    snprintf(s_cur_dir, sizeof(s_cur_dir), "/spk/%s", s_cur_label);
    s_next_label[0] = '\0';
  } else {
    char prefix[32];
    snprintf(prefix, sizeof(prefix), "%s_%s_", s_unit.tag, s_mac_id);
    const uint32_t idx = find_next_sample_index(prefix);
    snprintf(s_cur_label, sizeof(s_cur_label), "%s%02lu", prefix, (unsigned long)idx);
    snprintf(s_cur_dir, sizeof(s_cur_dir), "/spk/%s", s_cur_label);
  }

  if (s_sd_ok) {
    if (!SD.exists("/spk")) SD.mkdir("/spk");
    if (!SD.exists(s_cur_dir)) SD.mkdir(s_cur_dir);
    storage_write_unit_meta(s_cur_dir);
  }
  if (out_dir && out_dir_sz)     snprintf(out_dir, out_dir_sz, "%s", s_cur_dir);
  if (out_label && out_label_sz) snprintf(out_label, out_label_sz, "%s", s_cur_label);
}

const char* storage_current_dir()   { return s_cur_dir; }
const char* storage_current_label() { return s_cur_label; }

void storage_ensure_current_dir()
{
  if (!s_sd_ok) return;
  if (!SD.exists("/spk")) SD.mkdir("/spk");
  if (!SD.exists(s_cur_dir)) SD.mkdir(s_cur_dir);
}

void storage_remove(const char* path)
{
  if (!s_sd_ok || !path) return;
  if (SD.exists(path)) SD.remove(path);
}

bool storage_append_csv(const char* path, const char* header, const char* line)
{
  if (!s_sd_ok || !path || !line) return false;
  const bool fresh = !SD.exists(path);
  File f = SD.open(path, FILE_APPEND);
  if (!f) return false;
  if (fresh && header && header[0]) f.println(header);
  f.println(line);
  f.close();
  return true;
}

static void wav_put32(uint8_t* p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
  p[2] = (uint8_t)((v >> 16) & 0xFF);
  p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static void wav_put16(uint8_t* p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
}

bool storage_save_wav(const char* path, const int16_t* pcm, uint32_t n)
{
  if (!s_sd_ok || !path || !pcm || n == 0) return false;
  File f = SD.open(path, FILE_WRITE);
  if (!f) return false;

  const uint32_t bytes = n * 2;
  uint8_t h[44] = {0};
  memcpy(h,      "RIFF", 4); wav_put32(h + 4, 36 + bytes);
  memcpy(h + 8,  "WAVE", 4);
  memcpy(h + 12, "fmt ", 4); wav_put32(h + 16, 16);
  wav_put16(h + 20, 1);        // PCM
  wav_put16(h + 22, 1);        // mono
  wav_put32(h + 24, SR);
  wav_put32(h + 28, SR * 2);
  wav_put16(h + 32, 2);
  wav_put16(h + 34, 16);
  memcpy(h + 36, "data", 4); wav_put32(h + 40, bytes);

  const size_t w1 = f.write(h, 44);
  const size_t w2 = f.write((const uint8_t*)pcm, bytes);
  f.close();
  if (w1 == 44 && w2 == bytes) {
    s_wav_ok++;
    return true;
  }
  return false;
}

static constexpr const char* REF_FILE_PATH = "/spk/REF/baseline.csv";

bool storage_save_ref(const RefBaseline& ref)
{
  if (!s_sd_ok) return false;
  if (!SD.exists("/spk"))     SD.mkdir("/spk");
  if (!SD.exists("/spk/REF")) SD.mkdir("/spk/REF");
  File f = SD.open(REF_FILE_PATH, FILE_WRITE);
  if (!f) return false;

  f.printf("META,mac=%s,unit=%s,mcal_ok=%d,mcal_db=%.2f,pga_step=%d,adc_reg=0x%02X,noise=%.2f,tone1k=%.2f,thd1k=%.2f,rb1k=%.2f,pink=%.2f\n",
           ref.device_mac, ref.unit_tag[0] ? ref.unit_tag : "OEM",
           (int)ref.mic_cal_ok, ref.mic_cal_ok ? ref.mic_cal_1k_dbfs : -999.0f,
           (int)MIC_PGA_STEP, (unsigned)ADC_VOL_REG,
           ref.noise_dbfs, ref.tone_1k_f0_dbfs, ref.tone_1k_thd_pct,
           ref.tone_1k_rb_db, ref.pink_dbfs);
  f.println("freq_hz,f0_dbfs,thd_pct,rb_db");
  for (int i = 0; i < N_SWEEP; i++) {
    f.printf("%u,%.2f,%.2f,%.2f\n",
             (unsigned)SWEEP_HZ[i],
             ref.sweep_f0_dbfs[i], ref.sweep_thd_pct[i], ref.sweep_rb_db[i]);
  }
  f.close();
  return true;
}

bool storage_load_ref(RefBaseline& ref)
{
  ref = RefBaseline();
  if (!s_sd_ok || !SD.exists(REF_FILE_PATH)) return false;

  File f = SD.open(REF_FILE_PATH, FILE_READ);
  if (!f) return false;

  int loaded_pts = 0;
  char line[160];
  while (f.available()) {
    size_t len = f.readBytesUntil('\n', line, sizeof(line) - 1);
    line[len] = '\0';
    while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == ' ')) line[--len] = '\0';
    if (len == 0) continue;

    if (strncmp(line, "META,", 5) == 0) {
      const char* p;
      if ((p = strstr(line, "mac="))) {
        size_t k = 0; p += 4;
        while (*p && *p != ',' && k + 1 < sizeof(ref.device_mac)) ref.device_mac[k++] = *p++;
        ref.device_mac[k] = '\0';
      }
      if ((p = strstr(line, "unit="))) {
        size_t k = 0; p += 5;
        while (*p && *p != ',' && k + 1 < sizeof(ref.unit_tag)) ref.unit_tag[k++] = *p++;
        ref.unit_tag[k] = '\0';
      }
      if ((p = strstr(line, "mcal_ok="))) ref.mic_cal_ok      = (atoi(p + 8) != 0);
      if ((p = strstr(line, "mcal_db="))) ref.mic_cal_1k_dbfs = strtof(p + 8, nullptr);
      if ((p = strstr(line, "noise=")))   ref.noise_dbfs      = strtof(p + 6, nullptr);
      if ((p = strstr(line, "tone1k=")))  ref.tone_1k_f0_dbfs = strtof(p + 7, nullptr);
      if ((p = strstr(line, "thd1k=")))   ref.tone_1k_thd_pct = strtof(p + 6, nullptr);
      if ((p = strstr(line, "rb1k=")))    ref.tone_1k_rb_db   = strtof(p + 5, nullptr);
      if ((p = strstr(line, "pink=")))    ref.pink_dbfs       = strtof(p + 5, nullptr);
    } else if (line[0] >= '0' && line[0] <= '9') {
      unsigned hz = 0;
      float f0 = -999.0f, thd = 0.0f, rb = -99.0f;
      if (sscanf(line, "%u,%f,%f,%f", &hz, &f0, &thd, &rb) == 4) {
        for (int i = 0; i < N_SWEEP; i++) {
          if (SWEEP_HZ[i] == (uint16_t)hz) {
            ref.sweep_f0_dbfs[i] = f0;
            ref.sweep_thd_pct[i] = thd;
            ref.sweep_rb_db[i]   = rb;
            loaded_pts++;
            break;
          }
        }
      }
    }
  }
  f.close();

  if (loaded_pts == N_SWEEP && ref.tone_1k_f0_dbfs > -900.0f) {
    ref.loaded = true;
    return true;
  }
  ref = RefBaseline();
  return false;
}

StorageStats storage_scan_stats()
{
  StorageStats st = {};
  if (!s_sd_ok) return st;

  st.has_ref_file = SD.exists(REF_FILE_PATH);
  File root = SD.open("/spk");
  if (!root) return st;

  uint64_t total_bytes = 0;
  File entry;
  while ((entry = root.openNextFile())) {
    if (entry.isDirectory()) {
      st.sample_dirs++;
      File sub;
      while ((sub = entry.openNextFile())) {
        if (!sub.isDirectory()) {
          st.total_files++;
          total_bytes += sub.size();
        }
        sub.close();
      }
    } else {
      st.total_files++;
      total_bytes += entry.size();
    }
    entry.close();
  }
  root.close();
  st.total_kb = (uint32_t)(total_bytes / 1024ULL);
  return st;
}
