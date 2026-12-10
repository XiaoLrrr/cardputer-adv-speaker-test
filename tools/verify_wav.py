#!/usr/bin/env python3
"""递归检查 SD 卡 /spk 目录下的 WAV 波形：
格式、时长、去直流 RMS、峰值、削顶、DC偏移、以及 1kHz 波形的 Goertzel 基波 / THD(%) / Rub&Buzz(dB)

用法:
    python tools/verify_wav.py E:\\spk
    python tools/verify_wav.py E:\\spk --csv wav_audit.csv
"""
import argparse
import array
import csv
import math
import os
import wave


def db(x: float) -> float:
    return 20.0 * math.log10(x) if x > 1e-12 else -999.0


def goertzel_hann_amp(samples, sr: int, dc: float, freq_hz: float) -> float:
    n = len(samples)
    omega = 2.0 * math.pi * freq_hz / sr
    coeff = 2.0 * math.cos(omega)
    cos_o = math.cos(omega)
    sin_o = math.sin(omega)
    dw = 2.0 * math.pi / (n - 1)
    c_step, s_step = math.cos(dw), math.sin(dw)
    cw, sw = 1.0, 0.0
    s1 = s2 = 0.0
    for i, x in enumerate(samples):
        w = 0.5 * (1.0 - cw)
        s0 = (x - dc) * w + coeff * s1 - s2
        s2, s1 = s1, s0
        cw, sw = cw * c_step - sw * s_step, sw * c_step + cw * s_step
        if (i & 255) == 255:
            inv = 1.0 / math.hypot(cw, sw)
            cw *= inv
            sw *= inv
    re = s1 - s2 * cos_o
    im = s2 * sin_o
    return 4.0 * math.hypot(re, im) / n


def analyze_wav(path: str):
    with wave.open(path, "rb") as w:
        ch, sw, sr, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    a = array.array("h")
    a.frombytes(raw)
    n = len(a)
    if n == 0:
        return None

    dc = sum(a) / n
    peak = max(abs(x) for x in a)
    rms = math.sqrt(sum((x - dc) ** 2 for x in a) / n)
    run = mx = 0
    for x in a:
        if abs(x) >= 32000:
            run += 1
            if run > mx:
                mx = run
        else:
            run = 0
    zc = sum(1 for i in range(1, n) if (a[i - 1] - dc) <= 0 < (a[i] - dc))
    est_freq = zc / (n / sr)

    # 若文件名像 1kHz 测试音 (T.wav 或 *_t.wav)，做精确 Goertzel THD & Rub&Buzz 分析
    base = os.path.basename(path).lower()
    is_tone = (base == "t.wav" or base.endswith("_t.wav"))
    f0_db = thd_pct = rb_db = None
    pop = 0
    if is_tone and sr >= 16000:
        a1 = goertzel_hann_amp(a, sr, dc, 1000.0)
        f0_db = db((a1 / math.sqrt(2.0)) / 32768.0)
        if a1 > 1.0:
            h_low = sum(goertzel_hann_amp(a, sr, dc, 1000.0 * k) ** 2 for k in range(2, 6))
            h_hi = sum(goertzel_hann_amp(a, sr, dc, 1000.0 * k) ** 2 for k in range(6, 16))
            thd_pct = 100.0 * math.sqrt(h_low) / a1
            rb_db = 10.0 * math.log10(max(h_hi, 1e-12) / (a1 * a1))
        max_step = peak * 2.0 * math.sin(math.pi * 1000.0 / sr)
        pop_thr = max(max_step * 2.5, 2500.0)
        pop = sum(1 for i in range(1, n) if abs(a[i] - a[i - 1]) > pop_thr)

    return dict(
        ch=ch, sw=sw, sr=sr, dur=n / sr,
        rms=db(rms / 32768.0), dc=dc, peak=peak,
        cliprun=mx, clip=1 if mx >= 6 else 0, pop=pop,
        freq=est_freq, f0_db=f0_db, thd_pct=thd_pct, rb_db=rb_db,
    )


def find_wavs(root: str):
    hits = []
    for cur, _, files in os.walk(root):
        for fn in sorted(files):
            if fn.lower().endswith(".wav"):
                full = os.path.join(cur, fn)
                rel = os.path.relpath(full, root)
                hits.append((rel, full))
    return sorted(hits)


def main() -> int:
    ap = argparse.ArgumentParser(description="递归检查 /spk WAV 波形与 1kHz THD/Rub&Buzz")
    ap.add_argument("dir", help="SD 卡上的 /spk 目录，例如 E:\\spk")
    ap.add_argument("--csv", default="", help="导出汇总 CSV 路径")
    args = ap.parse_args()

    wavs = find_wavs(args.dir)
    if not wavs:
        print("没有找到 WAV 文件")
        return 1

    print(f"{'file':22s} {'sec':>5s} {'rms':>7s} {'f0':>7s} {'THD%':>6s} {'RBdB':>6s} "
          f"{'peak':>6s} {'clip':>4s} {'pop':>4s} {'dc':>6s}")
    rows = []
    bad = []
    for rel, full in wavs:
        d = analyze_wav(full)
        if not d:
            bad.append((rel, "empty"))
            continue
        f0_s = f"{d['f0_db']:7.1f}" if d["f0_db"] is not None else "      -"
        thd_s = f"{d['thd_pct']:6.2f}" if d["thd_pct"] is not None else "     -"
        rb_s = f"{d['rb_db']:6.1f}" if d["rb_db"] is not None else "     -"
        print(f"{rel:22s} {d['dur']:5.2f} {d['rms']:7.1f} {f0_s} {thd_s} {rb_s} "
              f"{d['peak']:6d} {d['clip']:4d} {d['pop']:4d} {d['dc']:6.1f}")
        rows.append(dict(file=rel, **d))
        if d["ch"] != 1 or d["sw"] != 2 or d["sr"] != 48000:
            bad.append((rel, "header"))
        if d["dur"] < 0.5:
            bad.append((rel, "too short"))
        if d["clip"]:
            bad.append((rel, "clipping"))
        if d["pop"]:
            bad.append((rel, f"pop={d['pop']}"))
        if d["thd_pct"] is not None and d["thd_pct"] > 10.0:
            bad.append((rel, f"thd={d['thd_pct']:.1f}%"))
        if d["rb_db"] is not None and d["rb_db"] > -22.0:
            bad.append((rel, f"rb={d['rb_db']:.1f}dB"))

    print()
    print("异常文件:", bad if bad else "无")

    if args.csv and rows:
        with open(args.csv, "w", newline="", encoding="utf-8") as fp:
            w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print("已导出:", args.csv)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
