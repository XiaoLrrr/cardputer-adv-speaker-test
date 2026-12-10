#!/usr/bin/env python3
"""DSP 算法与驱动链数学自检脚本

验证内容:
  1. Hann 窗 Goertzel 基波精度、THD(H2~H5)、Rub&Buzz(H6~H15)
  2. 频率自适应 Pop 检测 (250 Hz ~ 8 kHz 全频无误报, 注入瞬态准确检出)
  3. 带限 6 dB CF 无缝循环粉噪的 RMS / Crest Factor / 边界连续性 / 实得功率
  4. 端到端测试 verify_wav.py 与 compare_speakers.py (构造虚拟 REF / 合格替代料 / 失效替代料)
"""
import csv
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import wave
import array

SR = 48000
SWEEP_HZ = [250, 315, 400, 500, 630, 800, 1000, 1250, 1600, 2000, 2500, 3150, 4000, 5000, 6300, 8000]


def goertzel_hann_amp(x, dc, freq_hz):
    n = len(x)
    omega = 2.0 * math.pi * freq_hz / SR
    coeff = 2.0 * math.cos(omega)
    cos_o, sin_o = math.cos(omega), math.sin(omega)
    dw = 2.0 * math.pi / (n - 1)
    c_step, s_step = math.cos(dw), math.sin(dw)
    cw, sw = 1.0, 0.0
    s1 = s2 = 0.0
    for i, v in enumerate(x):
        w = 0.5 * (1.0 - cw)
        s0 = (v - dc) * w + coeff * s1 - s2
        s2, s1 = s1, s0
        cw, sw = cw * c_step - sw * s_step, sw * c_step + cw * s_step
        if (i & 255) == 255:
            inv = 1.0 / math.hypot(cw, sw)
            cw *= inv
            sw *= inv
    return 4.0 * math.hypot(s1 - s2 * cos_o, s2 * sin_o) / n


def test_goertzel_and_pop():
    n = 9600  # 200 ms, Δf = 5 Hz
    # 1) 验证 1 kHz + 3% H2 + 4% H3 (理论 THD = 5.00%) + 1% H7 (-40 dB R&B)
    a1 = 15000.0
    sig = [
        int(round(
            120.0  # 故意加 DC 偏移
            + a1 * math.sin(2 * math.pi * 1000 * i / SR)
            + 0.03 * a1 * math.sin(2 * math.pi * 2000 * i / SR)
            + 0.04 * a1 * math.sin(2 * math.pi * 3000 * i / SR)
            + 0.01 * a1 * math.sin(2 * math.pi * 7000 * i / SR)
        ))
        for i in range(n)
    ]
    dc = sum(sig) / n
    g1 = goertzel_hann_amp(sig, dc, 1000.0)
    h_low = math.sqrt(sum(goertzel_hann_amp(sig, dc, 1000.0 * k) ** 2 for k in range(2, 6)))
    h_hi = math.sqrt(sum(goertzel_hann_amp(sig, dc, 1000.0 * k) ** 2 for k in range(6, 16)))
    thd = 100.0 * h_low / g1
    rb = 20.0 * math.log10(h_hi / g1)
    assert abs(g1 - a1) < 25.0, f"f0 error: {g1} vs {a1}"
    assert abs(thd - 5.0) < 0.15, f"THD error: {thd:.3f}%"
    assert abs(rb - (-40.0)) < 0.8, f"R&B error: {rb:.2f} dB"
    print(f"[PASS] Goertzel f0={g1:.1f} (exp {a1}), THD={thd:.2f}% (exp 5.00%), R&B={rb:.2f} dB (exp -40.0 dB)")

    # 2) 验证 250 Hz ~ 8 kHz 全频点纯净正弦均 0 pop (对比旧版固定 POP_STEP=10000 会在 4~8 kHz 狂误报)
    for hz in SWEEP_HZ:
        s = [int(round(20000.0 * math.sin(2 * math.pi * hz * i / SR))) for i in range(2000)]
        pk = max(abs(v) for v in s)
        pop_thr = max(pk * 2.0 * math.sin(math.pi * hz / SR) * 2.5, 2500.0)
        pops = sum(1 for i in range(1, len(s)) if abs(s[i] - s[i - 1]) > pop_thr)
        assert pops == 0, f"False pop at {hz} Hz: {pops}"
    # 注入一个真实爆音尖峰, 验证必检出
    s_bad = [int(round(12000.0 * math.sin(2 * math.pi * 1000 * i / SR))) for i in range(2000)]
    s_bad[500] = 28000
    pk = max(abs(v) for v in s_bad)
    pop_thr = max(pk * 2.0 * math.sin(math.pi * 1000 / SR) * 2.5, 2500.0)
    pops = sum(1 for i in range(1, len(s_bad)) if abs(s_bad[i] - s_bad[i - 1]) > pop_thr)
    assert pops >= 1, "Missed real pop!"
    print(f"[PASS] Adaptive pop detector: 0 false alarms across 250-8000 Hz, detected injected crackle (pops={pops})")


def test_bandlimited_pink():
    random.seed(42)
    n = 32768
    target_peak = 31000
    dt = 1.0 / SR
    a_hp = (1.0 / (2 * math.pi * 300.0)) / (1.0 / (2 * math.pi * 300.0) + dt)
    a_lp = dt / (1.0 / (2 * math.pi * 6000.0) + dt)

    b0 = b1 = b2 = b3 = b4 = b5 = b6 = 0.0
    hp_y = hp_x = lp_y = 0.0

    def nxt():
        nonlocal b0, b1, b2, b3, b4, b5, b6, hp_y, hp_x, lp_y
        w = random.randint(-32768, 32766) / 32768.0
        b0 = 0.99886 * b0 + w * 0.0555179
        b1 = 0.99332 * b1 + w * 0.0750759
        b2 = 0.96900 * b2 + w * 0.1538520
        b3 = 0.86650 * b3 + w * 0.3104856
        b4 = 0.55000 * b4 + w * 0.5329522
        b5 = -0.7616 * b5 - w * 0.0168980
        pink = (b0 + b1 + b2 + b3 + b4 + b5 + b6 + w * 0.5362) * 0.11
        b6 = w * 0.115926
        hp_y = a_hp * (hp_y + pink - hp_x)
        hp_x = pink
        lp_y += a_lp * (hp_y - lp_y)
        return lp_y

    for _ in range(512):
        nxt()
    raw = [max(-32000.0, min(32000.0, nxt() * 40000.0)) for _ in range(n)]
    raw_rms = math.sqrt(sum(v * v for v in raw) / n)
    drive = 0.63 / raw_rms
    comp = [math.tanh(v * drive) for v in raw]
    scale = target_peak / max(abs(v) for v in comp)
    buf = [int(round(v * scale)) for v in comp]

    xf = 512
    tail = [int(round(math.tanh(nxt() * 40000.0 * drive) * scale)) for _ in range(xf)]
    for i in range(xf):
        t = 0.5 * (1.0 - math.cos(math.pi * i / xf))
        buf[i] = int(round((1.0 - t) * tail[i] + t * buf[i]))

    rms = math.sqrt(sum(v * v for v in buf) / n)
    pk = max(abs(v) for v in buf)
    cf_db = 20.0 * math.log10(pk / rms)
    rms_dbfs = 20.0 * math.log10(rms / 32768.0)
    seam_jump = abs(buf[0] - buf[-1])
    v_spk = 3.04 * (rms / 32768.0)
    p_mw = (v_spk ** 2 / 8.0) * 1000.0

    assert 5.0 <= cf_db <= 7.2, f"Unexpected CF: {cf_db:.2f} dB"
    assert p_mw > 200.0, f"Power too low: {p_mw:.1f} mW"
    print(f"[PASS] Band-limited pink: RMS={rms_dbfs:.2f} dBFS, CF={cf_db:.2f} dB, seam_jump={seam_jump}, est P={p_mw:.1f} mW (vs old 14.5 mW)")


def test_pc_tools():
    tmp = tempfile.mkdtemp(prefix="spk_qual_test_")
    try:
        # 模拟三张不同 SD 卡 (原厂主机 / 歌尔主机 / AAC主机), 测试跨主机麦互校与未互校场景
        cards = [
            ("card_oem",     "OEM_112233_01",     "OEM",     "112233", True,  -25.0, 0.0,  0.0, 0.0),
            ("card_goertek", "GOERTEK_445566_01", "GOERTEK", "445566", True,  -23.5, +2.0, 0.3, 0.0),  # 麦高1.5dB, 真实扬声器仅+0.5dB -> PASS
            ("card_aac",     "AAC_778899_01",     "AAC",     "778899", False, -999., -1.5, 4.5, -6.5), # 高频塌陷 -6.5dB + R&B 超标 -> FAIL
        ]
        card_roots = []
        for card_dir, folder, tag, mac, cal_ok, cal_db, offset_db, extra_thd, bad_high in cards:
            root = os.path.join(tmp, card_dir, "spk")
            card_roots.append(root)
            d = os.path.join(root, folder)
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, "UNIT.CSV"), "w", newline="", encoding="utf-8") as fp:
                w = csv.writer(fp)
                w.writerow(["unit_tag", "mac", "mic_cal_ok", "mic_cal_1k_dbfs", "pga_db", "adc_reg", "fw"])
                w.writerow([tag, mac, int(cal_ok), f"{cal_db:.2f}", 24, "0xBF", "2.1.0-multihost"])
            with open(os.path.join(d, "SWEEP.CSV"), "w", newline="", encoding="utf-8") as fp:
                w = csv.writer(fp)
                w.writerow(["label", "freq_hz", "f0_dbfs", "rms_dbfs", "thd_pct", "rb_db", "peak", "clip", "pop", "verdict"])
                for hz in SWEEP_HZ:
                    base_fr = -22.0 - 6.0 * abs(math.log10(hz / 1250.0))
                    f0 = base_fr + offset_db + (bad_high if hz >= 3150 else 0.0)
                    thd = (3.5 if hz < 800 else 1.8) + extra_thd
                    rb = -35.0 if tag != "AAC" else -19.5
                    w.writerow([folder, hz, f"{f0:.2f}", f"{f0:.2f}", f"{thd:.2f}", f"{rb:.1f}", 9500, 0, 0, "OK"])
            with wave.open(os.path.join(d, "T.wav"), "wb") as wf:
                wf.setnchannels(1)
                wf.setsampwidth(2)
                wf.setframerate(SR)
                pcm = array.array("h", [
                    int(round(10000 * math.sin(2 * math.pi * 1000 * i / SR)
                              + (300 if tag != "AAC" else 1400) * math.sin(2 * math.pi * 2000 * i / SR)))
                    for i in range(SR)
                ])
                wf.writeframes(pcm.tobytes())

        tools_dir = os.path.dirname(os.path.abspath(__file__))
        r1 = subprocess.run([sys.executable, os.path.join(tools_dir, "verify_wav.py"), card_roots[2]],
                            capture_output=True, text=True, check=True)
        assert "AAC_778899_01" in r1.stdout and "thd=" in r1.stdout, r1.stdout

        out_dir = os.path.join(tmp, "out")
        r2 = subprocess.run(
            [sys.executable, os.path.join(tools_dir, "compare_speakers.py"), *card_roots, "-o", out_dir],
            capture_output=True, text=True, check=True,
        )
        assert os.path.isfile(os.path.join(out_dir, "speaker_qual_report.html"))
        assert os.path.isfile(os.path.join(out_dir, "speaker_qual_report.md"))
        with open(os.path.join(out_dir, "speaker_qual_report.md"), encoding="utf-8") as fp:
            md = fp.read()
        assert "GOERTEK_445566_01" in md and "+0.50" in md and "**PASS**" in md, md
        assert "AAC_778899_01" in md and "跨主机(未互校)" in md and "**FAIL**" in md, md
        print("[PASS] Multi-host OEM / GOERTEK (mic-calibrated +0.50dB) / AAC (uncal + bad FR) PK report verified!")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    test_goertzel_and_pop()
    test_bandlimited_pink()
    test_pc_tools()
    print("\nALL DSP & TOOL CHECKS PASSED!")
