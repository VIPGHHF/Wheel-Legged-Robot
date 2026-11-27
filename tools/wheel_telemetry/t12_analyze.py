import csv, statistics as st, sys

def analyze(path, label):
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    t = [float(r["t_s"]) for r in rows]
    p = [float(r["pitch"]) for r in rows]
    gy = [float(r["gyroY"]) for r in rows]
    v = [float(r["vel1"]) for r in rows]

    # 找推力起点：|gyroY| 首次超过 25 °/s
    onset = next((i for i in range(len(gy)) if abs(gy[i]) > 25), None)
    if onset is None:
        print(f"{label}: 未检测到推力（|gyroY| 未超过 25）"); return None

    # 推力前静段：取 onset 前 8 秒（避开刚上传的那一两秒）
    a = max(0, onset - 800)
    base = st.median(p[a:onset])

    # 静段指标
    sig_p = st.pstdev(p[a:onset])
    sig_gy = st.pstdev(gy[a:onset])

    # 峰值：onset 之后 4 秒内 pitch 偏离基准的最大值
    b = min(len(p), onset + 400)
    dev = [abs(p[i] - base) for i in range(onset, b)]
    peak = max(dev)
    ipeak = onset + dev.index(peak)

    # 恢复时间：从峰值起，pitch 回到 ±1° 并保持 1 秒
    rec = None
    for i in range(ipeak, len(p) - 100):
        if all(abs(p[j] - base) < 1.0 for j in range(i, i + 100)):
            rec = t[i] - t[onset]
            break

    print(f"\n=== {label} ===")
    print(f"  静段噪声   pitch σ = {sig_p:.3f}°   gyroY σ = {sig_gy:.3f} °/s")
    print(f"  推力起点   t = {t[onset]:.2f} s（gyroY 峰值 {max(abs(x) for x in gy[onset:b]):.1f} °/s）")
    print(f"  倾角峰值   {peak:.2f}° 偏离（baseline {base:+.2f}°）")
    print(f"  恢复时间   {rec:.2f} s" if rec else "  恢复时间   >窗口（未回到 ±1°）")
    print(f"  轮速峰值   {max(abs(x) for x in v):.1f}")
    return dict(sig_p=sig_p, sig_gy=sig_gy, peak=peak, rec=rec)

if __name__ == "__main__":
    analyze(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else sys.argv[1])
