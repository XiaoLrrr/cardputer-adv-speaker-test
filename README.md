# spk-burn — Cardputer-Adv 扬声器纯老化精简固件

基于 `cardputer-adv-speaker-test` 精简而来的 **M5Stack Cardputer-Adv (K132-Adv)** 专用扬声器老化固件。

移除了麦克风回采、DSP 频响/失真分析、SD 卡存储与 REF 对比等所有测试模块，仅保留单向 I2S 放音老化、信号模式切换、倒计时进度条与实时电量监控。

---

## 一、老化激励与硬件驱动参数

基于 `Sch_M5CardputerAdv_v1.0.pdf`、`ES8311` 与 `NS4150B` 实算（`+3.3V / 8Ω`，`DAC = 0xBF (0 dB)`，功放闭环增益 `2.4 V/V`）：

| 信号模式 | 说明 | 实得功率 (8Ω) | 适用场景 |
|---|---|---|---|
| **`PINK6dB`**（默认） | 300 Hz ~ 6 kHz 带限 6 dB CF 无缝循环粉噪 (`peak=31000`) | 连续平均 **`~0.26 W`** / 峰值 **`~0.55 W`** | IEC 60268-1 宽带热+机械综合老化 |
| **`SWEEP`** | 300 Hz ~ 4 kHz 三角对数循环扫频 (`amp=29000`, 周期 4 s) | 连续 **`~0.45 W`** (`1.90 Vrms`) | 音圈大冲程机械疲劳老化 |
| **`1kHz`** | 1 kHz 连续正弦波 (`amp=29000`) | 连续 **`~0.45 W`** (`1.90 Vrms`) | 单频持续热负荷老化 |

> **注意**：
> 1. 板上 `HP_DET` 经 `Q4(2N7002T)` 硬拉低 `AMP_EN`，**插 3.5 mm 耳机时功放硬件断电**，老化前务必拔掉耳机。
> 2. 长时间老化请接入 **≥ 1 A USB 电源**。

---

## 二、按键与串口操作

开机进入待机页，支持机身键盘、侧边 `G0` 按键和 USB 串口（`115200`）控制：

| 状态 | 操作 | 功能 |
|---|---|---|
| **待机页** | **`B`** 或 **侧边 `G0` 短按** | 开始老化（默认 24 小时） |
| **待机页** | **`W`** | 循环切换激励信号：`PINK6dB` → `SWEEP` → `1kHz` |
| **老化中** | **`S`** 或 **侧边 `G0` 长按 2 秒** | 停止老化（长按防误触打断） |
| **结束/停止页** | **`B`** 或 **侧边 `G0` 短按** | 重新开始新一轮老化 |
| **结束/停止页** | **`W`** / 任意键 | 切换信号并返回待机 / 返回待机页 |

串口附加指令：`@PING` 返回固件版本与当前电池电压。老化期间默认每 60 秒打印一次 `BURN,TICK,...` 状态行。

---

## 三、编译与烧录

可通过 `platformio.ini` 的 `build_flags` 覆写 `BURN_HOURS`（设为 `0` 表示不限时连续老化）、`BURN_MODE_DEFAULT`、`BURN_PINK_PEAK`、`BURN_SINE_AMP` 等参数。

```bash
# 编译
pio run

# 烧录
pio run -t upload

# Windows 下若烧录后停在 ROM download 模式，可执行复位退出
python tools/boot_app.py COM52
```

---

## 四、工程结构

```text
cardputer-adv-speaker-test/
├─ platformio.ini          # PlatformIO 配置与老化参数覆写宏
├─ src/
│  ├─ config.h             # 引脚、DAC 音量与老化参数宏
│  ├─ audio_hal.h / .cpp   # ES8311 DAC 初始化、TX-only I2S、带限无缝粉噪/扫频/1kHz 生成
│  ├─ ui_input.h / .cpp    # TCA8418 键盘、G0 侧键、串口命令与 LCD 老化界面
│  └─ main.cpp             # 待机 / 老化 / 结束状态机主循环
└─ tools/
   ├─ boot_app.py          # Win32 DTR/RTS 复位退出 ROM download 模式
   └─ serial_read.py       # Win32 无复位串口读取工具
```
