"""用水平拉力法测车身重心高度 l。

原理：在离轮轴高度 h 处施加水平力 F，机器人稳态倾角 Δθ 满足
      F·h = m·g·l·sin(Δθ)
   => l = F·h / (m·g·sin Δθ)

用法（轮子必须用挡块抵住，否则车会跑掉、无稳态）：
  python tools/cg_pull.py tools/pull.csv --force 4.9 --h 0.20 --mbody 6.5

注意：mass 用【整车质量】，因为拉力作用在整车上。
      l 得到的是【车身重心到轮轴】的距离（摆杆长度），不是整车重心。
"""

import argparse
import csv
import math
import statistics as st


def smooth(x, win):
    if win <= 1:
        return x[:]
    out = []
    half = win // 2
    n = len(x)
    for i in range(n):
        a = max(0, i - half)
        b = min(n, i + half + 1)
        out.append(sum(x[a:b]) / (b - a))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--force", type=float, required=True, help="水平拉力 N")
    ap.add_argument("--h", type=float, required=True, help="系绳点离轮轴高度 m")
    ap.add_argument("--mbody", type=float, default=6.5,
                    help="车身质量 kg（整车 10.1 减去两个轮毂电机 3.6）")
    ap.add_argument("--r", type=float, default=0.069, help="轮半径 m")
    a = ap.parse_args()

    rows = list(csv.DictReader(open(a.csv, encoding="utf-8")))
    t = [float(r["t_s"]) for r in rows]
    p = [float(r["pitch"]) for r in rows]
    n = len(p)
    if n < 100:
        print("数据太少"); return

    # 基准：前 15% 的时间（还没拉）
    k = max(20, int(n * 0.15))
    base = st.median(p[:k])
    d = [v - base for v in p]
    ds = smooth(d, 30)          # ~0.3 s 平滑

    # 找持续最大偏移（避开单点噪声）
    i_max = max(range(len(ds)), key=lambda i: abs(ds[i]))
    half = 50                   # ±0.5 s 取均值
    lo = max(0, i_max - half)
    hi = min(len(ds), i_max + half + 1)
    dtheta = sum(ds[lo:hi]) / (hi - lo)

    deg = abs(dtheta)          # pitch 本身已是度
    print(f"文件 {a.csv}")
    print(f"基准 pitch = {base:+.2f}°   （取前 {t[k-1]:.1f} s）")
    print(f"最大偏移出现在 t = {t[i_max]:.2f} s，稳态 Δθ = {dtheta:+.2f}°")
    print()

    if deg < 2.0:
        print("Δθ 太小（<2°），信噪比不够 —— 加大重物或提高 h 重测")
        return
    if deg > 30.0:
        print("Δθ 太大（>30°），线性近似已不可靠 —— 换小一点的重物")
        return

    l = a.force * (a.h + a.r) / (a.mbody * 9.81 * math.sin(math.radians(deg)))
    w = math.sqrt(9.81 / l)
    print(f"l = F·(h+r) / (m_body·g·sinΔθ)")
    print(f"  = {a.force:.2f} × ({a.h:.3f}+{a.r:.3f}) / ({a.mbody:.2f} × 9.81 × sin {deg:.2f}°)")
    print(f"  = {l:.4f} m   ({l*100:.1f} cm)")
    print()
    print(f"车身重心离地 = l + r = {l + a.r:.4f} m")
    print(f"开环不稳定极点 ω = √(g/l) = {w:.2f} rad/s  ({w/2/math.pi:.2f} Hz)")
    print()
    print("逐秒 pitch（核对扰动过程）:")
    out = []
    for s in range(int(t[-1]) + 1):
        idx = [i for i in range(n) if s <= t[i] < s + 1]
        if idx:
            out.append(f"{s}:{st.mean([p[i] for i in idx]):+.1f}")
    print("  " + "  ".join(out))


if __name__ == "__main__":
    main()
