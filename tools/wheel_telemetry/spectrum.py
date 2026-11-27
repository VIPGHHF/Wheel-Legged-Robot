"""频谱与时域波形速查（纯 Python，无第三方依赖）。

把"看波形"从人眼估算变成可复现的计算：
  · 主峰频率 + 倍频关系  → 判断是自激还是外部激励
  · 分带能量（低频/中频/高频）→ 判断是相位问题还是噪声问题
  · 时域降采样图 → 肉眼确认波形形状

用法：
  python tools/spectrum.py tools/t12_B.csv
  python tools/spectrum.py tools/t12_B.csv --ch w1t --ch pitch
  python tools/spectrum.py tools/t12_B.csv --t0 2 --t1 8      # 只分析某段时间
  python tools/spectrum.py tools/t12_B.csv --svg out.svg      # 另存图

判读经验：
  · 峰在 0.2~3 Hz   → 慢模态：相位滞后、积分、极限环
  · 峰在 5~25 Hz    → 抖动：噪声经微分放大（D 项）
  · 峰成整数倍      → 基频 + 谐波，多为非线性/饱和
  · 只有 1/f 无峰   → 宽带噪声或随机扰动
"""

import argparse
import cmath
import csv
import math


# ---------------- 数据 ----------------

def load(path, chans, t0=None, t1=None):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    t = [float(r["t_s"]) for r in rows]
    data = {c: [float(r[c]) for r in rows] for c in chans if c in rows[0]}
    idx = [i for i in range(len(t))
           if (t0 is None or t[i] >= t0) and (t1 is None or t[i] <= t1)]
    t = [t[i] for i in idx]
    for c in data:
        data[c] = [data[c][i] for i in idx]
    return t, data


def sample_rate(t):
    d = sorted(t[i] - t[i - 1] for i in range(1, len(t)))
    return 1.0 / d[len(d) // 2] if d and d[len(d) // 2] > 0 else 0.0


# ---------------- FFT ----------------

def fft(a):
    """迭代式 radix-2 FFT，输入长度须为 2 的幂。"""
    n = len(a)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j |= bit
        if i < j:
            a[i], a[j] = a[j], a[i]

    length = 2
    while length <= n:
        ang = -2 * math.pi / length
        wl = cmath.exp(1j * ang)
        for i in range(0, n, length):
            w = 1 + 0j
            half = length >> 1
            for k in range(i, i + half):
                u = a[k]
                v = a[k + half] * w
                a[k] = u + v
                a[k + half] = u - v
                w *= wl
        length <<= 1
    return a


def psd(x, fs):
    """去均值 + Hann 窗 + 补零到 2 的幂 + FFT，返回 (freqs, 功率谱密度)。"""
    n = len(x)
    mean = sum(x) / n
    x = [v - mean for v in x]
    # 去线性趋势，避免低频被斜坡淹没
    if n > 2:
        i_mid = (n - 1) / 2.0
        sxy = sum((i - i_mid) * x[i] for i in range(n))
        sxx = sum((i - i_mid) ** 2 for i in range(n))
        if sxx > 0:
            slope = sxy / sxx
            x = [x[i] - slope * (i - i_mid) for i in range(n)]

    w = [0.5 - 0.5 * math.cos(2 * math.pi * i / (n - 1)) for i in range(n)]
    xw = [x[i] * w[i] for i in range(n)]

    size = 1
    while size < n:
        size <<= 1
    buf = [complex(v, 0) for v in xw] + [0j] * (size - n)

    spec = fft(buf)
    half = size // 2
    norm = fs * sum(v * v for v in w)
    p = [abs(spec[i]) ** 2 / norm for i in range(half)]
    df = fs / size
    return [i * df for i in range(half)], p, df


def find_peaks(freqs, p, top=5, rel=0.08):
    if not p:
        return []
    mx = max(p)
    if mx <= 0:
        return []
    cand = []
    for i in range(1, len(p) - 1):
        if p[i] > p[i - 1] and p[i] >= p[i + 1] and p[i] >= rel * mx:
            # 抛物线插值，提高频率分辨率
            a, b, c = p[i - 1], p[i], p[i + 1]
            den = a - 2 * b + c
            delta = 0.5 * (a - c) / den if abs(den) > 1e-20 else 0.0
            cand.append((freqs[i] + delta * (freqs[1] - freqs[0]), p[i]))
    cand.sort(key=lambda kv: -kv[1])
    return cand[:top]


def band_power(freqs, p, bands):
    out = []
    for lo, hi in bands:
        e = sum(p[i] for i in range(len(p)) if lo <= freqs[i] < hi)
        out.append((lo, hi, e))
    total = sum(e for _, _, e in out) or 1e-30
    return [(lo, hi, e, e / total * 100) for lo, hi, e in out]


# ---------------- 终端作图 ----------------

def ascii_time(t, x, width=68, height=9):
    n = len(x)
    if n < 2:
        return ""
    lo, hi = min(x), max(x)
    span = (hi - lo) or 1e-9
    grid = [[" "] * width for _ in range(height)]
    step = max(1, n // width)
    for col in range(width):
        seg = x[col * step:(col + 1) * step] or [x[min(col * step, n - 1)]]
        row = int((max(seg) - lo) / span * (height - 1))
        grid[height - 1 - row][col] = "#"
    lines = [f"  {hi:+8.3f} " + "".join(grid[0])]
    for r in range(1, height - 1):
        lines.append("           " + "".join(grid[r]))
    lines.append(f"  {lo:+8.3f} " + "".join(grid[height - 1]))
    lines.append(f"           {t[0]:.1f}s" + " " * (width - 12) + f"{t[-1]:.1f}s")
    return "\n".join(lines)


def ascii_spectrum(freqs, p, width=68, height=11, fmax=None):
    sel = [(f, v) for f, v in zip(freqs, p) if f > 0.05 and (fmax is None or f <= fmax)]
    if not sel:
        return ""
    freqs2 = [f for f, _ in sel]
    vals = [v for _, v in sel]
    top = max(vals) or 1e-30
    f_lo, f_hi = freqs2[0], freqs2[-1]
    grid = [[" "] * width for _ in range(height)]
    for f, v in zip(freqs2, vals):
        col = int((f - f_lo) / (f_hi - f_lo) * (width - 1))
        row = int(v / top * (height - 1))
        for r in range(row + 1):
            grid[height - 1 - r][col] = "#" if r == row else "|"
    lines = []
    for r in range(height):
        if r in (0, height // 2, height - 1):
            v = top * (height - 1 - r) / (height - 1)
            lab = (f"{v:6.3f} " if top < 1 else f"{v:6.2f} ") if v else "  ~0   "
        else:
            lab = " " * 7
        lines.append(lab + "".join(grid[r]))
    ticks = "         "
    marks = [(f_lo, "0"), (f_hi, f"{f_hi:.0f}Hz")]
    line = [" "] * width
    for f, txt in marks:
        c = int((f - f_lo) / (f_hi - f_lo) * (width - 1))
        for k, chn in enumerate(txt):
            if 0 <= c + k - (len(txt) // 2) < width:
                line[c + k - (len(txt) // 2)] = chn
    lines.append(ticks + "".join(line))
    return "\n".join(lines)


# ---------------- SVG ----------------

def write_svg(path, t, series, freqs, spectrum, title):
    W, H = 900, 560
    pad = 60
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
             f'viewBox="0 0 {W} {H}" font-family="monospace" font-size="12">',
             f'<rect width="{W}" height="{H}" fill="#111"/>',
             f'<text x="{pad}" y="24" fill="#eee" font-size="14">{title}</text>']

    # 时域
    y0, y1 = 50, 260
    vals = [v for s in series.values() for v in s]
    lo, hi = min(vals), max(vals)
    span = (hi - lo) or 1e-9
    n = len(t)
    colors = ["#4ec9b0", "#dcdcaa", "#ce9178"]
    for ci, (name, xs) in enumerate(series.items()):
        pts = []
        for i in range(0, n, max(1, n // 800)):
            x = pad + (t[i] - t[0]) / ((t[-1] - t[0]) or 1) * (W - 2 * pad)
            y = y1 - (xs[i] - lo) / span * (y1 - y0)
            pts.append(f"{x:.1f},{y:.1f}")
        col = colors[ci % len(colors)]
        parts.append(f'<polyline points="{" ".join(pts)}" fill="none" stroke="{col}" stroke-width="1"/>')
        parts.append(f'<text x="{pad + ci * 130}" y="{y1 + 18}" fill="{col}">{name}</text>')
    parts.append(f'<text x="{pad}" y="{y0 - 6}" fill="#888">time domain  {lo:.2f} ~ {hi:.2f}</text>')

    # 频域
    y2, y3 = 320, 520
    fm = max(p for p in spectrum) or 1e-30
    fmax = freqs[-1]
    pts = []
    for f, p in zip(freqs, spectrum):
        if f < 0.05:
            continue
        x = pad + f / fmax * (W - 2 * pad)
        y = y3 - p / fm * (y3 - y2)
        pts.append(f"{x:.1f},{y:.1f}")
    parts.append(f'<polyline points="{" ".join(pts)}" fill="none" stroke="#569cd6" stroke-width="1"/>')
    parts.append(f'<text x="{pad}" y="{y2 - 6}" fill="#888">spectrum  0 ~ {fmax:.0f} Hz</text>')
    parts.append(f'<text x="{pad}" y="{y3 + 18}" fill="#666">0 Hz</text>')
    parts.append(f'<text x="{W - pad - 60}" y="{y3 + 18}" fill="#666">{fmax:.0f} Hz</text>')
    parts.append("</svg>")
    open(path, "w", encoding="utf-8").write("\n".join(parts))


# ---------------- 主流程 ----------------

BANDS = [(0.05, 1.0), (1.0, 5.0), (5.0, 15.0), (15.0, 30.0), (30.0, 1e9)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--ch", action="append", default=None, help="要分析的通道，可多次给")
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--svg", default=None)
    ap.add_argument("--fmax", type=float, default=30.0, help="频谱图上限频率")
    a = ap.parse_args()

    default_ch = ["w1t", "pitch", "gyroY"]
    chans = a.ch or default_ch
    t, data = load(a.csv, chans, a.t0, a.t1)
    if not data or len(t) < 32:
        print("数据不足"); return
    fs = sample_rate(t)

    print(f"\n文件 {a.csv}")
    print(f"窗口 {t[0]:.2f} ~ {t[-1]:.2f} s（{t[-1]-t[0]:.1f} s，{len(t)} 点，fs ≈ {fs:.1f} Hz）")

    for name, x in data.items():
        print(f"\n{'='*72}\n[{name}]  均值 {sum(x)/len(x):+.3f}  σ {(sum((v-sum(x)/len(x))**2 for v in x)/len(x))**0.5:.3f}  "
              f"峰峰 {max(x)-min(x):.3f}")
        freqs, p, df = psd(x, fs)
        peaks = find_peaks(freqs, p)
        if peaks:
            base = peaks[0][0]
            desc = []
            for f, pv in peaks:
                ratio = f / base if base > 0 else 0
                tag = "基频" if abs(ratio - 1) < 0.08 else (f"{ratio:.0f}×倍频" if abs(ratio - round(ratio)) < 0.15 and 2 <= round(ratio) <= 6 else "")
                desc.append(f"{f:.2f} Hz{('(' + tag + ')') if tag else ''}")
            print("  主峰： " + "  ".join(desc))
        bands = band_power(freqs, p, BANDS)
        print("  分带： " + "  ".join(f"{lo:g}~{hi:g}Hz {pct:4.1f}%" for lo, hi, _, pct in bands))
        print()
        print(ascii_spectrum(freqs, p, fmax=a.fmax))
        print()
        print(ascii_time(t, x))

    if a.svg:
        name, x = next(iter(data.items()))
        freqs, p, _ = psd(x, fs)
        sel = [(f, v) for f, v in zip(freqs, p) if f <= a.fmax]
        write_svg(a.svg, t, {k: v for k, v in list(data.items())[:2]},
                  [f for f, _ in sel], [v for _, v in sel],
                  f"{a.csv.split('/')[-1]}  [{name}]")
        print(f"\n[i] 图已保存 {a.svg}")


if __name__ == "__main__":
    main()
