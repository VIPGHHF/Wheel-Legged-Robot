#!/usr/bin/env python3
"""复核 T32 LQR 状态、单位、位置积分与 trim 推荐值。"""

import argparse
import csv
import math
import statistics

R_WHEEL = 0.069
GEAR = 5.7
DEFAULT_K = [-9.49, -0.990, -0.533, -3.17]
DEFAULT_OFFSET = 2.0


def percentile_95(values):
    if not values:
        return float("nan")
    ordered = sorted(values)
    return ordered[int(0.95 * (len(ordered) - 1))]


def clamp(value, low, high):
    return max(low, min(high, value))


def value(row, name):
    return float(row[name])


def opt(row, name, default=0.0):
    """可选列：老固件（155 字节）没有 trim_int，按 0 处理。"""
    v = row.get(name)
    if v is None or v == "":
        return default
    try:
        return float(v)
    except ValueError:
        return default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True)
    ap.add_argument("--k", nargs=4, type=float, default=DEFAULT_K,
                    help="顺序 [theta, theta_dot, x, v]")
    ap.add_argument("--scale", type=float, default=0.6)
    ap.add_argument("--trim", type=float, default=0.0)
    ap.add_argument("--balance-offset", type=float, default=DEFAULT_OFFSET)
    ap.add_argument("--skip", type=float, default=1.0, help="开头跳过秒数")
    ap.add_argument("--dt-from", choices=("t_s", "t_ms"), default="t_s")
    args = ap.parse_args()

    with open(args.csv, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    required = {"pitch", "gyroY", "vel1", "vel2", "w1t", "steer",
                "up_start", "lqr_state", "x_pos_mm", "t_s", "t_ms"}
    missing = required - set(rows[0].keys() if rows else [])
    if missing:
        raise SystemExit(f"CSV 缺少字段: {', '.join(sorted(missing))}")
    if not rows:
        raise SystemExit("CSV 没有数据")

    t0 = value(rows[0], args.dt_from)
    errors = []
    x_errors_mm = []
    x_rebuild = 0.0
    displacement = 0.0
    steady_w = []
    trim_int_deg = []
    active_rows = 0
    enabled_active_rows = 0
    prev_t = None

    for row in rows:
        t = value(row, args.dt_from)
        dt = 0.0 if prev_t is None else (t - prev_t) / (1000.0 if args.dt_from == "t_ms" else 1.0)
        prev_t = t
        if dt < 0 or dt > 1.0:
            dt = 0.0

        up = int(float(row["up_start"]))
        state = int(float(row["lqr_state"]))
        v_ms = -((value(row, "vel1") + value(row, "vel2")) * 0.5) / GEAR * R_WHEEL
        if not up or not (state & 0x01):
            x_rebuild = 0.0
        if up and (state & 0x01):
            x_rebuild = clamp(x_rebuild + v_ms * dt, -0.1, 0.1)
            displacement += v_ms * dt
        x_meas = int(float(row["x_pos_mm"])) / 10000.0

        elapsed = (t - t0) / (1000.0 if args.dt_from == "t_ms" else 1.0)
        if elapsed < args.skip:
            continue
        if state & 0x01:
            active_rows += 1
            # thDeg = pitch + balance_offset + trim(手工) + trim_int/100(自适应)
            ti = opt(row, "trim_int") / 100.0
            th = (value(row, "pitch") + args.balance_offset + args.trim + ti) * math.pi / 180.0
            thdot = value(row, "gyroY") * math.pi / 180.0
            expected = args.scale * (
                args.k[0] * th + args.k[1] * thdot +
                args.k[2] * x_meas + args.k[3] * v_ms
            ) - 0.32 * value(row, "steer")
            errors.append(abs(value(row, "w1t") - expected))
            x_errors_mm.append(abs(x_rebuild - x_meas) * 1000.0)
            if up:
                enabled_active_rows += 1
                steady_w.append(value(row, "w1t"))
                trim_int_deg.append(ti)

    if not active_rows:
        raise SystemExit("跳过指定窗口后没有 lqr_state.bit0=1 的样本")

    print(f"样本: {active_rows}，跳过开头 {args.skip:.2f} s")
    print(f"w1t 误差: 中位 {statistics.median(errors):.6f}  "
          f"P95 {percentile_95(errors):.6f}  最大 {max(errors):.6f}")
    print(f"x_pos 重建误差: 中位 {statistics.median(x_errors_mm):.3f} mm  "
          f"P95 {percentile_95(x_errors_mm):.3f} mm  最大 {max(x_errors_mm):.3f} mm")
    print(f"测试窗口位移积分: {displacement:+.4f} m "
          f"(参考 0.0207 / 0.10 m)")
    if not steady_w:
        print("稳态 trim: 无真实使能样本；纯 up_start=0 干跑不推荐 trim")
    else:
        w0 = statistics.median(steady_w)
        print(f"真实使能样本: {enabled_active_rows}，稳态 w1t 中位: {w0:+.6f}")
    if steady_w and args.scale > 0 and abs(args.k[0]) > 1e-9:
        w0 = statistics.median(steady_w)
        trim = -w0 / (args.k[0] * args.scale * math.pi / 180.0)
        trim = clamp(trim, -5.0, 5.0)
        if trim_int_deg and max(abs(v) for v in trim_int_deg) > 1e-6:
            ti_med = statistics.median(trim_int_deg)
            print(f"自适应 trim_int 中位: {ti_med:+.3f} deg（已在模型里计入）")
            print(f"残余手工 trim*: {trim:+.3f} deg —— T33 生效后建议保持 0，"
                  f"由积分自己收敛")
        else:
            print(f"推荐 trim*: {trim:+.3f} deg，其中 K1*scale={args.k[0]*args.scale:.4f}")
    elif steady_w:
        print("无法推荐 trim：scale=0 或 K1 接近 0")


if __name__ == "__main__":
    main()
