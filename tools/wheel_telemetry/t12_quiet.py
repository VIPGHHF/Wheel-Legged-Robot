"""在"安静窗口"上统计，避免把扰动段算成噪声。

安静窗口定义：连续 2 秒内 max|gyroY|<15 °/s 且 max|w1t|<0.8。
只统计这些窗口，跨文件可比。
"""
import csv, glob, statistics as st, sys


def quiet_stats(path, win=2.0):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    t = [float(r["t_s"]) for r in rows]
    p = [float(r["pitch"]) for r in rows]
    w = [float(r["w1t"]) for r in rows]
    gy = [float(r["gyroY"]) for r in rows]
    n = len(t)

    mask = [False] * n
    j = 0
    for i in range(n):
        if j < i:
            j = i
        while j < n and t[j] - t[i] <= win:
            j += 1
        if j >= n:
            break
        seg = range(i, j)
        if max(abs(gy[k]) for k in seg) < 15 and max(abs(w[k]) for k in seg) < 0.8:
            for k in seg:
                mask[k] = True

    idx = [i for i in range(n) if mask[i] and i > 100]      # 跳过开头 1 s
    if len(idx) < 200:
        return None

    def hf(x, ids):
        return (st.mean([(x[ids[k]] - x[ids[k - 1]]) ** 2 for k in range(1, len(ids))])) ** 0.5

    pv = [p[i] for i in idx]
    wv = [w[i] for i in idx]
    gv = [gy[i] for i in idx]
    return dict(
        dur=t[idx[-1]] - t[idx[0]],
        p_sig=st.pstdev(pv), p_p2p=max(pv) - min(pv),
        w_sig=st.pstdev(wv), w_hf=hf(w, idx),
        g_sig=st.pstdev(gv),
    )


if __name__ == "__main__":
    files = sys.argv[1:] or sorted(glob.glob("tools/t12_*.csv"))
    print(f"{'文件':<32}{'静窗':>6}{'pitchσ':>9}{'峰峰':>7}{'w1tσ':>8}{'w1t差分':>9}{'gyroYσ':>8}")
    for f in files:
        r = quiet_stats(f)
        if r is None:
            print(f"{f.split('/')[-1]:<32}{'不足':>6}")
            continue
        print(f"{f.split('/')[-1]:<32}{r['dur']:>5.1f}s{r['p_sig']:>9.3f}{r['p_p2p']:>7.2f}"
              f"{r['w_sig']:>8.3f}{r['w_hf']:>9.4f}{r['g_sig']:>8.3f}")
