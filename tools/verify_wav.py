#!/usr/bin/env python3
"""检查 SD 卡里的 WAV/CSV：格式、时长、电平、峰值、削顶、基频

用法:
    python tools/verify_wav.py E:\\spk
    python tools/verify_wav.py E:\\spk --csv out.csv
"""
import argparse
import array
import csv
import math
import os
import wave


def db(x):
    return 20 * math.log10(x) if x > 0 else -999.0


def analyze(path):
    with wave.open(path, "rb") as w:
        ch, sw, sr, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        raw = w.readframes(n)
    a = array.array("h")
    a.frombytes(raw)
    n = len(a)
    if n == 0:
        return None
    peak = max(abs(x) for x in a)
    rms = math.sqrt(sum(x * x for x in a) / n)
    run = mx = 0
    for x in a:
        if abs(x) >= 32000:
            run += 1
            mx = max(mx, run)
        else:
            run = 0
    zc = sum(1 for i in range(1, n) if a[i - 1] <= 0 < a[i])
    return dict(ch=ch, sw=sw, sr=sr, dur=n / sr, rms=db(rms / 32768),
                peak=peak, cliprun=mx, clip=1 if mx >= 8 else 0,
                freq=zc / (n / sr))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir", help="SD 卡上的 /spk 目录，例如 E:\\spk")
    ap.add_argument("--csv", default="")
    args = ap.parse_args()

    files = sorted(f for f in os.listdir(args.dir) if f.lower().endswith(".wav"))
    if not files:
        print("没有找到 WAV 文件")
        return 1

    rows = []
    print(f"{'file':12s} {'ch':>2s} {'bits':>4s} {'sr':>6s} {'sec':>5s} "
          f"{'rms_dBFS':>9s} {'peak':>6s} {'cliprun':>7s} {'freq':>7s}")
    bad = []
    for name in files:
        d = analyze(os.path.join(args.dir, name))
        if not d:
            bad.append((name, "empty"))
            continue
        print(f"{name:12s} {d['ch']:2d} {d['sw'] * 8:4d} {d['sr']:6d} {d['dur']:5.2f} "
              f"{d['rms']:9.1f} {d['peak']:6d} {d['cliprun']:7d} {d['freq']:7.1f}")
        rows.append(dict(file=name, **d))
        if d["ch"] != 1 or d["sw"] != 2 or d["sr"] != 48000:
            bad.append((name, "header"))
        if d["dur"] < 0.5:
            bad.append((name, "too short"))
        if d["clip"]:
            bad.append((name, "clipping"))

    print()
    print("问题文件:", bad if bad else "无")

    if args.csv:
        with open(args.csv, "w", newline="", encoding="utf-8") as fp:
            w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print("已导出", args.csv)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
