#!/usr/bin/env python3
"""多主机扬声器替代料对比验收报告生成器（原厂 OEM vs 歌尔 GOERTEK vs AAC）
零第三方依赖，纯 Python 3 标准库。

支持两种读取方式:
  1. 三台主机共用一张卡，或已把多张卡合并到一个目录:
       python tools/compare_speakers.py E:\\spk -o ./report
  2. 直接传入多个目录/多张 SD 卡路径:
       python tools/compare_speakers.py E:\\spk F:\\spk G:\\spk -o ./report

自动识别:
  - 读取各样品目录 UNIT.CSV 中的主机 MAC 与 C 键外部声源麦互校值 (mic_cal_1k_dbfs)
  - 跨主机且均做过 C 键互校 -> 自动扣除各主机 MEMS 麦灵敏度差，还原真实扬声器灵敏度差
  - 跨主机未做互校 -> 自动标注"跨主机未互校(含±1.5~2dB麦公差)"，并重点输出
    不受麦灵敏度影响的【1kHz对齐归一化频响形状叠加图】、【THD曲线】、【Rub&Buzz】与【24h老化漂移PK图】
"""
import argparse
import csv
import html
import math
import os
from typing import List, Optional, Tuple


COLORS = [
    "#00c853",  # 基准原厂绿
    "#2979ff",  # 蓝 (如歌尔)
    "#ff6d00",  # 橙 (如AAC)
    "#aa00ff", "#00b8d4", "#ff1744", "#ffd600", "#64dd17", "#f50057", "#651fff",
]


def load_unit_csv(path: str) -> dict:
    meta = dict(unit_tag="", mac="", mic_cal_ok=False, mic_cal_db=-999.0)
    if not os.path.isfile(path):
        return meta
    with open(path, encoding="utf-8", errors="replace") as fp:
        for r in csv.DictReader(fp):
            try:
                meta["unit_tag"] = r.get("unit_tag", "")
                meta["mac"] = r.get("mac", "")
                meta["mic_cal_ok"] = int(float(r.get("mic_cal_ok", 0))) != 0
                meta["mic_cal_db"] = float(r.get("mic_cal_1k_dbfs", -999.0))
            except ValueError:
                pass
    return meta


def load_sweep_csv(path: str) -> List[dict]:
    if not os.path.isfile(path):
        return []
    rows = []
    with open(path, encoding="utf-8", errors="replace") as fp:
        lines = [ln for ln in fp if ln.strip() and not ln.startswith("META,") and not ln.startswith("#")]
    if len(lines) < 2:
        return []
    for r in csv.DictReader(lines):
        try:
            rows.append(dict(
                freq=int(float(r["freq_hz"])),
                f0=float(r["f0_dbfs"]),
                rms=float(r.get("rms_dbfs", r["f0_dbfs"])),
                thd=float(r["thd_pct"]),
                rb=float(r["rb_db"]),
                peak=int(float(r.get("peak", 0))),
                clip=int(float(r.get("clip", 0))),
                pop=int(float(r.get("pop", 0))),
                verdict=r.get("verdict", ""),
            ))
        except (KeyError, ValueError):
            continue
    rows.sort(key=lambda x: x["freq"])
    return rows


def load_volume_csv(path: str) -> List[dict]:
    if not os.path.isfile(path):
        return []
    with open(path, encoding="utf-8", errors="replace") as fp:
        lines = [ln for ln in fp if ln.strip() and not ln.startswith("#")]
    if len(lines) < 2:
        return []
    rows = []
    for r in csv.DictReader(lines):
        try:
            rows.append(dict(
                vol=float(r["vol_db"]),
                f0=float(r["tone_f0"]),
                thd=float(r["thd_pct"]),
                rb=float(r["rb_db"]),
            ))
        except (KeyError, ValueError):
            continue
    return rows[-8:]


def load_burn_csv(path: str) -> List[dict]:
    if not os.path.isfile(path):
        return []
    with open(path, encoding="utf-8", errors="replace") as fp:
        lines = [ln for ln in fp if ln.strip() and not ln.startswith("#")]
    if len(lines) < 2:
        return []
    rows = []
    for r in csv.DictReader(lines):
        try:
            rows.append(dict(
                hrs=float(r["elapsed_s"]) / 3600.0,
                vbat=int(float(r["vbat_mv"])),
                f0=float(r["f0_dbfs"]),
                thd=float(r["thd_pct"]),
                nz=float(r["noise_dbfs"]),
                warn=int(float(r["warn"])),
            ))
        except (KeyError, ValueError):
            continue
    return rows


def render_svg_chart(
    title: str,
    x_label: str,
    y_label: str,
    series: List[Tuple[str, str, List[Tuple[float, float]], bool]],
    log_x: bool = False,
    y_bounds: Optional[Tuple[float, float]] = None,
    band_y: Optional[Tuple[float, float]] = None,
    width: int = 820,
    height: int = 310,
) -> str:
    pl, pr, pt, pb = 62, 24, 38, 46
    pw, ph = width - pl - pr, height - pt - pb

    all_x = [x for _, _, pts, _ in series for x, _ in pts]
    all_y = [y for _, _, pts, _ in series for _, y in pts]
    if not all_x or not all_y:
        return f"<p><em>{html.escape(title)}: 无数据</em></p>"

    xmin, xmax = min(all_x), max(all_x)
    if xmin == xmax:
        xmax = xmin + 1.0
    if y_bounds:
        ymin, ymax = y_bounds
    else:
        ymin, ymax = min(all_y), max(all_y)
        pad = max((ymax - ymin) * 0.15, 2.0)
        ymin, ymax = math.floor(ymin - pad), math.ceil(ymax + pad)
        if ymax <= ymin:
            ymax = ymin + 10.0

    def tx(x: float) -> float:
        if log_x:
            u = (math.log10(max(x, 1.0)) - math.log10(max(xmin, 1.0))) / max(
                math.log10(max(xmax, 1.0)) - math.log10(max(xmin, 1.0)), 1e-9
            )
        else:
            u = (x - xmin) / max(xmax - xmin, 1e-9)
        return pl + u * pw

    def ty(y: float) -> float:
        u = (y - ymin) / max(ymax - ymin, 1e-9)
        u = max(0.0, min(1.0, u))
        return pt + ph - u * ph

    out = [
        f'<svg viewBox="0 0 {width} {height}" width="100%" style="max-width:{width}px;background:#111827;border-radius:8px;border:1px solid #374151">',
        f'<text x="{pl}" y="22" fill="#f3f4f6" font-size="14" font-weight="600">{html.escape(title)}</text>',
    ]

    if band_y:
        y_hi, y_lo = ty(band_y[1]), ty(band_y[0])
        out.append(f'<rect x="{pl}" y="{y_hi:.1f}" width="{pw}" height="{max(y_lo - y_hi, 1.0):.1f}" fill="#10b981" opacity="0.14"/>')

    for k in range(6):
        yv = ymin + (ymax - ymin) * k / 5
        yp = ty(yv)
        out.append(f'<line x1="{pl}" y1="{yp:.1f}" x2="{pl+pw}" y2="{yp:.1f}" stroke="#1f2937" stroke-width="1"/>')
        out.append(f'<text x="{pl-8}" y="{yp+4:.1f}" fill="#9ca3af" font-size="11" text-anchor="end">{yv:.1f}</text>')

    if log_x:
        ticks = [f for f in (250, 400, 630, 1000, 1600, 2500, 4000, 6300, 8000) if xmin <= f <= xmax]
    else:
        ticks = [xmin + (xmax - xmin) * k / 5 for k in range(6)]
    for xv in ticks:
        xp = tx(xv)
        out.append(f'<line x1="{xp:.1f}" y1="{pt}" x2="{xp:.1f}" y2="{pt+ph}" stroke="#1f2937" stroke-width="1"/>')
        lbl = f"{int(xv)}" if (log_x and xv < 1000) else (f"{xv/1000:.1f}k" if log_x else f"{xv:.1f}")
        out.append(f'<text x="{xp:.1f}" y="{pt+ph+16}" fill="#9ca3af" font-size="11" text-anchor="middle">{lbl}</text>')

    out.append(f'<rect x="{pl}" y="{pt}" width="{pw}" height="{ph}" fill="none" stroke="#4b5563" stroke-width="1"/>')
    out.append(f'<text x="{pl+pw/2:.1f}" y="{height-8}" fill="#d1d5db" font-size="11" text-anchor="middle">{html.escape(x_label)}</text>')
    out.append(f'<text x="15" y="{pt+ph/2:.1f}" fill="#d1d5db" font-size="11" text-anchor="middle" transform="rotate(-90 15 {pt+ph/2:.1f})">{html.escape(y_label)}</text>')

    for name, col, pts, is_ref in series:
        if not pts:
            continue
        pstr = " ".join(f"{tx(x):.1f},{ty(y):.1f}" for x, y in pts)
        out.append(f'<polyline fill="none" stroke="{col}" stroke-width="{"3.0" if is_ref else "2.0"}" points="{pstr}"/>')
        for x, y in pts:
            out.append(f'<circle cx="{tx(x):.1f}" cy="{ty(y):.1f}" r="{"3.2" if is_ref else "2.5"}" fill="{col}"/>')

    lx, ly = pl + pw - 6, 22
    for name, col, _, is_ref in reversed(series):
        tag = f"{name} [基准]" if is_ref else name
        lx -= len(tag) * 7 + 18
        out.append(f'<rect x="{lx}" y="{ly-8}" width="10" height="4" fill="{col}"/>')
        out.append(f'<text x="{lx+14}" y="{ly-3}" fill="#e5e7eb" font-size="11">{html.escape(tag)}</text>')

    out.append("</svg>")
    return "\n".join(out)


def evaluate_sample(ref: Optional[dict], dut: dict, tol_1k: float, tol_1k_xhost: float,
                    tol_fr: float, tol_fr_abs: float):
    sw = dut["sweep"]
    dut_map = {r["freq"]: r for r in sw}
    f0_1k = dut_map[1000]["f0"] if 1000 in dut_map else -999.0
    thd_1k = dut_map[1000]["thd"] if 1000 in dut_map else 0.0
    max_thd_mid = max((r["thd"] for r in sw if r["freq"] >= 800), default=0.0)
    max_rb = max((r["rb"] for r in sw if r["freq"] <= 3500), default=-99.0)
    peak_hz = max(sw, key=lambda r: r["f0"])["freq"] if sw else 0
    clips = sum(r["clip"] for r in sw)
    pops = sum(r["pop"] for r in sw)

    # 归一化频响 (以本机 1 kHz 为 0 dB, 消除跨主机麦灵敏度偏移)
    norm_pts = [(float(r["freq"]), r["f0"] - f0_1k) for r in sw] if f0_1k > -900 else []

    same_host = True
    mic_cal_used = False
    mic_corr = 0.0
    host_mode = "基准" if ref is None else "同主机"
    d1k = None
    max_abs = 0.0
    max_rel = 0.0
    shape_diff_pts = []

    if ref is not None and ref["sweep"] and sw:
        rm, dm = ref["meta"], dut["meta"]
        if rm["mac"] and dm["mac"] and rm["mac"] != dm["mac"]:
            same_host = False
            if rm["mic_cal_ok"] and dm["mic_cal_ok"]:
                mic_cal_used = True
                mic_corr = dm["mic_cal_db"] - rm["mic_cal_db"]
                host_mode = f"跨主机(已互校 {mic_corr:+.2f}dB)"
            else:
                host_mode = "跨主机(未互校)"

        ref_map = {r["freq"]: r for r in ref["sweep"]}
        if 1000 in ref_map and 1000 in dut_map:
            d1k = (dut_map[1000]["f0"] - mic_corr) - ref_map[1000]["f0"]

        for f in sorted(set(ref_map) & set(dut_map)):
            diff_cal = (dut_map[f]["f0"] - mic_corr) - ref_map[f]["f0"]
            rel = diff_cal - (d1k if d1k is not None else 0.0)
            shape_diff_pts.append((float(f), rel))
            if 400 <= f <= 6300:
                if abs(diff_cal) > abs(max_abs):
                    max_abs = diff_cal
                if abs(rel) > abs(max_rel):
                    max_rel = rel

    reasons = []
    if f0_1k < -65.0:
        reasons.append("NO_SOUND")
    if clips > 0:
        reasons.append(f"CLIP({clips})")
    if pops > 0:
        reasons.append(f"POP({pops})")
    if max_rb > -22.0:
        reasons.append(f"RB({max_rb:.1f}dB)")
    if max_thd_mid > 10.0:
        reasons.append(f"THD({max_thd_mid:.1f}%)")

    if ref is not None:
        eff_tol_1k = tol_1k if (same_host or mic_cal_used) else tol_1k_xhost
        eff_tol_abs = tol_fr_abs if (same_host or mic_cal_used) else (tol_fr_abs + 1.5)
        if d1k is not None and abs(d1k) > eff_tol_1k:
            reasons.append(f"d1k({d1k:+.1f}dB)")
        if abs(max_rel) > tol_fr:
            reasons.append(f"shapeFR({max_rel:+.1f}dB)")
        elif abs(max_abs) > eff_tol_abs:
            reasons.append(f"absFR({max_abs:+.1f}dB)")

    return dict(
        f0_1k=f0_1k, f0_1k_cal=(f0_1k - mic_corr), thd_1k=thd_1k,
        max_thd_mid=max_thd_mid, max_rb=max_rb, peak_hz=peak_hz,
        d1k=d1k, max_rel=max_rel, max_abs=max_abs, mic_corr=mic_corr,
        host_mode=host_mode, same_host=same_host, mic_cal_used=mic_cal_used,
        norm_pts=norm_pts, shape_diff_pts=shape_diff_pts,
        verdict="PASS" if not reasons else "FAIL",
        reasons=", ".join(reasons) if reasons else "OK",
    )


def discover_samples(spk_dirs: List[str]):
    found = {}
    for root in spk_dirs:
        if not os.path.isdir(root):
            print(f"警告: 目录不存在，跳过 {root}")
            continue
        for entry in sorted(os.listdir(root)):
            sub = os.path.join(root, entry)
            if not os.path.isdir(sub):
                continue
            sw = load_sweep_csv(os.path.join(sub, "SWEEP.CSV"))
            if not sw and os.path.isfile(os.path.join(sub, "baseline.csv")):
                sw = load_sweep_csv(os.path.join(sub, "baseline.csv"))
            burn = load_burn_csv(os.path.join(sub, "BURN.CSV"))
            if not sw and not burn:
                continue
            key = entry
            if key in found:
                # 防止不同卡上出现重名 REF
                key = f"{entry}_{os.path.basename(os.path.normpath(root))}"
            found[key] = dict(
                name=key,
                path=sub,
                meta=load_unit_csv(os.path.join(sub, "UNIT.CSV")),
                sweep=sw,
                volume=load_volume_csv(os.path.join(sub, "VOLUME.CSV")),
                burn=burn,
                pre_burn=load_sweep_csv(os.path.join(sub, "PRE_BURN.CSV")),
                post_burn=load_sweep_csv(os.path.join(sub, "POST_BURN.CSV")),
            )
    return found


def pick_ref(samples: dict, explicit_ref: str) -> Optional[str]:
    if explicit_ref:
        if explicit_ref in samples:
            return explicit_ref
        for k in samples:
            if explicit_ref.upper() in k.upper():
                return k
    # 优先 REF，其次 OEM 开头，其次 UNIT.CSV 标为 OEM 的
    for k in samples:
        if k.upper() == "REF":
            return k
    for k, s in samples.items():
        if k.upper().startswith("OEM") or s["meta"]["unit_tag"].upper() == "OEM":
            return k
    return next(iter(samples), None)


def main() -> int:
    ap = argparse.ArgumentParser(description="多主机扬声器替代料对比报告生成器 (原厂/歌尔/AAC)")
    ap.add_argument("spk_dirs", nargs="+", help="一个或多个 SD 卡 /spk 目录路径 (如 E:\\spk F:\\spk G:\\spk)")
    ap.add_argument("-o", "--out-dir", default=".", help="报告输出目录")
    ap.add_argument("--ref", default="", help="手动指定基准目录名 (默认自动选 REF 或 OEM*)")
    ap.add_argument("--tol-1k", type=float, default=3.0, help="同主机/已互校 1kHz 灵敏度容差 (dB)")
    ap.add_argument("--tol-1k-xhost", type=float, default=4.5, help="跨主机未互校 1kHz 灵敏度容差 (dB)")
    ap.add_argument("--tol-fr", type=float, default=4.0, help="400-6.3kHz 相对频响形状容差 (dB)")
    ap.add_argument("--tol-fr-abs", type=float, default=5.0, help="400-6.3kHz 绝对频响容差 (dB)")
    args = ap.parse_args()

    samples = discover_samples(args.spk_dirs)
    if not samples:
        print("未找到包含 SWEEP.CSV / BURN.CSV 的样品目录")
        return 1

    ref_key = pick_ref(samples, args.ref)
    ordered = ([ref_key] if ref_key else []) + [k for k in sorted(samples) if k != ref_key]
    ref_obj = samples[ref_key] if ref_key else None

    summary = []
    raw_fr_series, norm_fr_series, shape_diff_series, thd_series, vol_series, burn_drift_series = [], [], [], [], [], []
    burn_prepost_charts = []
    cidx = 1

    for k in ordered:
        s = samples[k]
        is_ref = (k == ref_key)
        col = COLORS[0] if is_ref else COLORS[cidx % len(COLORS)]
        if not is_ref:
            cidx += 1

        ev = evaluate_sample(None if is_ref else ref_obj, s,
                             args.tol_1k, args.tol_1k_xhost, args.tol_fr, args.tol_fr_abs)
        s["eval"] = ev
        summary.append((k, is_ref, ev, s))

        if s["sweep"]:
            # 若已完成跨主机麦互校，画校准后的绝对电平；否则画实测 dBFS
            raw_fr_series.append((k, col, [(float(r["freq"]), r["f0"] - ev["mic_corr"]) for r in s["sweep"]], is_ref))
            if ev["norm_pts"]:
                norm_fr_series.append((k, col, ev["norm_pts"], is_ref))
            thd_series.append((k, col, [(float(r["freq"]), r["thd"]) for r in s["sweep"]], is_ref))
            if not is_ref and ev["shape_diff_pts"]:
                shape_diff_series.append((k, col, ev["shape_diff_pts"], False))

        if s["volume"]:
            vol_series.append((k, col, [(r["vol"], r["f0"]) for r in s["volume"]], is_ref))

        if s["burn"]:
            base_f0 = s["burn"][0]["f0"]
            burn_drift_series.append((k, col, [(r["hrs"], r["f0"] - base_f0) for r in s["burn"]], is_ref))

        if s["pre_burn"] and s["post_burn"]:
            burn_prepost_charts.append(render_svg_chart(
                f"24h 老化前后频响对比 ({k})", "Frequency (Hz)", "f0 (dBFS)",
                [
                    (f"{k} 老化前", "#00c853", [(float(r["freq"]), r["f0"]) for r in s["pre_burn"]], True),
                    (f"{k} 老化后", "#ff6d00", [(float(r["freq"]), r["f0"]) for r in s["post_burn"]], False),
                ],
                log_x=True,
            ))

    any_xhost_uncal = any((not is_ref) and (not ev["same_host"]) and (not ev["mic_cal_used"])
                          for _, is_ref, ev, _ in summary)

    os.makedirs(args.out_dir, exist_ok=True)
    md_path = os.path.join(args.out_dir, "speaker_qual_report.md")
    html_path = os.path.join(args.out_dir, "speaker_qual_report.html")

    # ---- Markdown 汇总 ----
    md_lines = [
        "# Cardputer-Adv 多主机扬声器替代料对比报告（原厂 / 歌尔 / AAC）",
        "",
        f"- 基准样品: `{ref_key}` | 判据: 相对频响形状 `±{args.tol_fr:.1f} dB` | 中高频 THD `≤ 10%` | Rub & Buzz `≤ -22 dB` | 1 kHz 灵敏度 `±{args.tol_1k:.1f} dB` (跨主机未互校 `±{args.tol_1k_xhost:.1f} dB`)",
    ]
    if any_xhost_uncal:
        md_lines.append("- **跨主机提示**: 检测到不同主机 MAC 且未执行 `C` 键外部声源麦互校。绝对 `Δ1kHz` 含板载 MEMS 麦个体公差（约 `±1.5~2.0 dB`），请重点参考不受麦灵敏度影响的 **归一化频响形状偏差 (`ΔFR shape`)、THD、Rub & Buzz 与老化漂移**；若需精确对比绝对响度，请三台主机对同一固定 1 kHz 声源各按一次 `C` 键。")
    md_lines += [
        "",
        "| 样品 | 对比模式 | 1kHz f0 (dBFS) | Δ1kHz vs 基准 | 频响形状偏差 ΔFR (dB) | 1kHz THD (%) | Max THD≥800Hz | Max R&B (dB) | 主峰 (Hz) | 结论 | 说明 |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|",
    ]
    for k, is_ref, ev, _ in summary:
        d1k_s = "-" if (is_ref or ev["d1k"] is None) else f"{ev['d1k']:+.2f}"
        dfr_s = "-" if is_ref else f"{ev['max_rel']:+.2f}"
        md_lines.append(
            f"| `{k}` | {ev['host_mode']} | {ev['f0_1k_cal']:.2f} | {d1k_s} | {dfr_s} | "
            f"{ev['thd_1k']:.2f} | {ev['max_thd_mid']:.2f} | {ev['max_rb']:.1f} | "
            f"{ev['peak_hz']} | **{ev['verdict']}** | {ev['reasons']} |"
        )

    with open(md_path, "w", encoding="utf-8") as fp:
        fp.write("\n".join(md_lines) + "\n")

    # ---- HTML 报告 ----
    svg_norm = render_svg_chart(
        "【核心跨主机图】归一化频响形状叠加 (各曲线以 1 kHz = 0 dB 对齐，消除主机麦个体差)",
        "Frequency (Hz)", "Relative Level vs 1kHz (dB)", norm_fr_series, log_x=True
    )
    svg_diff = render_svg_chart(
        f"频响形状偏差 (DUT - 基准，已扣除 1kHz 平移，绿带 = ±{args.tol_fr:.1f} dB)",
        "Frequency (Hz)", "Shape Delta (dB)", shape_diff_series, log_x=True,
        y_bounds=(-max(8.0, args.tol_fr + 3.0), max(8.0, args.tol_fr + 3.0)),
        band_y=(-args.tol_fr, args.tol_fr),
    ) if shape_diff_series else ""
    svg_raw = render_svg_chart(
        "原始/麦互校后频响曲线叠加 (250 Hz ~ 8 kHz)",
        "Frequency (Hz)", "f0 (dBFS)", raw_fr_series, log_x=True
    )
    svg_thd = render_svg_chart(
        "谐波失真 THD (%) 随频率对比 (绿带 ≤ 10%)",
        "Frequency (Hz)", "THD (%)", thd_series, log_x=True, y_bounds=(0.0, 20.0), band_y=(0.0, 10.0)
    )
    svg_vol = render_svg_chart(
        "8 档音量阶梯线性度对比 (-30 ~ 0 dB)",
        "DAC Volume (dB)", "1kHz f0 (dBFS)", vol_series, log_x=False
    ) if vol_series else ""
    svg_burn_pk = render_svg_chart(
        "24h 老化过程 1 kHz 电平漂移横向 PK (相对各自初始值, 绿带 ±2 dB)",
        "Elapsed (hours)", "Drift vs Start (dB)", burn_drift_series, log_x=False,
        y_bounds=(-6.0, 4.0), band_y=(-2.0, 2.0),
    ) if burn_drift_series else ""

    notice_html = (
        '<div style="background:#422006;border:1px solid #d97706;color:#fde68a;padding:10px 14px;border-radius:6px;margin-bottom:16px;font-size:13px">'
        '<b>跨主机测试提示：</b>检测到部分对比样品来自不同主机且未做 <code>C</code> 键外部声源麦互校。'
        '跨主机绝对响度包含约 ±1.5~2.0 dB 的板载 MEMS 麦个体差；请重点对比下方<b>「归一化频响形状叠加图」</b>、<b>THD</b>、<b>Rub &amp; Buzz</b> 与 <b>24h 老化漂移</b>。'
        '</div>'
    ) if any_xhost_uncal else ""

    rows_html = []
    for k, is_ref, ev, _ in summary:
        badge = (
            '<span style="background:#065f46;color:#6ee7b7;padding:2px 8px;border-radius:4px;font-weight:700">PASS</span>'
            if ev["verdict"] == "PASS"
            else '<span style="background:#7f1d1d;color:#fca5a5;padding:2px 8px;border-radius:4px;font-weight:700">FAIL</span>'
        )
        d1k_s = "-" if (is_ref or ev["d1k"] is None) else f"{ev['d1k']:+.2f} dB"
        dfr_s = "-" if is_ref else f"{ev['max_rel']:+.2f} dB"
        rows_html.append(
            f"<tr><td><b>{html.escape(k)}</b></td><td>{html.escape(ev['host_mode'])}</td>"
            f"<td>{ev['f0_1k_cal']:.2f}</td><td>{d1k_s}</td><td>{dfr_s}</td>"
            f"<td>{ev['thd_1k']:.2f}%</td><td>{ev['max_thd_mid']:.2f}%</td>"
            f"<td>{ev['max_rb']:.1f} dB</td><td>{ev['peak_hz']} Hz</td>"
            f"<td>{badge}</td><td>{html.escape(ev['reasons'])}</td></tr>"
        )

    html_doc = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>Cardputer-Adv 多主机扬声器替代料对比报告</title>
<style>
  body {{ font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif; background:#0b1120; color:#e5e7eb; margin:24px auto; max-width:1120px; padding:0 16px; }}
  h1 {{ color:#f9fafb; margin-bottom:8px; }}
  .meta {{ color:#9ca3af; font-size:13px; margin-bottom:16px; }}
  table {{ border-collapse:collapse; width:100%; margin:12px 0 24px; font-size:13px; background:#111827; border-radius:8px; overflow:hidden; }}
  th, td {{ border-bottom:1px solid #1f2937; padding:9px 10px; text-align:right; }}
  th:nth-child(1), td:nth-child(1), th:nth-child(2), td:nth-child(2), th:last-child, td:last-child {{ text-align:left; }}
  th {{ background:#1f2937; color:#d1d5db; }}
  .charts {{ display:grid; grid-template-columns:1fr; gap:18px; }}
</style>
</head>
<body>
<h1>Cardputer-Adv 多主机扬声器替代料对比报告（原厂 / 歌尔 / AAC）</h1>
<div class="meta">基准: <code>{html.escape(str(ref_key))}</code> | 输入源: <code>{html.escape(", ".join(args.spk_dirs))}</code></div>
{notice_html}
<table>
  <thead>
    <tr>
      <th>样品</th><th>对比模式</th><th>1kHz f0</th><th>Δ1kHz</th><th>频响形状偏差</th>
      <th>1kHz THD</th><th>Max THD≥800Hz</th><th>Max R&amp;B</th><th>主峰</th><th>结论</th><th>说明</th>
    </tr>
  </thead>
  <tbody>{"".join(rows_html)}</tbody>
</table>
<div class="charts">
  {svg_norm}
  {svg_diff}
  {svg_raw}
  {svg_thd}
  {svg_vol}
  {svg_burn_pk}
  {"".join(burn_prepost_charts)}
</div>
</body>
</html>
"""
    with open(html_path, "w", encoding="utf-8") as fp:
        fp.write(html_doc)

    print("\n".join(md_lines))
    print(f"\n已生成报告:\n  HTML: {os.path.abspath(html_path)}\n  MD  : {os.path.abspath(md_path)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
