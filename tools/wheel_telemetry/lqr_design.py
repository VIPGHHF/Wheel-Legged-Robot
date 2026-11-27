"""LQR 设计（纯标准库，无 numpy）。

被控对象：轮式倒立摆，输入为【轮速指令】(rad/s)，与固件里的 wheel_target 一致。
状态 x = [θ, θ̇, v, x_cart]

  θ̈ = (g/l)·θ − a/l ,  a = v̇
  v̇ = (v_cmd − v)/τ        （轮毂速度环当作一阶滞后）
  ẋ = v

用法：
  python tools/lqr_design.py                  # 默认参数
  python tools/lqr_design.py --l 0.1054 --tau 0.1 --qv 10 --r 1
"""

import argparse
import math
import sys

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")


def mat_mul(A, B):
    n, m, p = len(A), len(B), len(B[0])
    return [[sum(A[i][k] * B[k][j] for k in range(m)) for j in range(p)] for i in range(n)]


def transpose(A):
    return [list(r) for r in zip(*A)]


def mat_add(A, B):
    return [[A[i][j] + B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def mat_sub(A, B):
    return [[A[i][j] - B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def diag(vals):
    n = len(vals)
    return [[vals[i] if i == j else 0.0 for j in range(n)] for i in range(n)]


def build(g, l, tau):
    A = [[0.0, 1.0, 0.0, 0.0],
         [g / l, 0.0, 1.0 / (l * tau), 0.0],
         [0.0, 0.0, -1.0 / tau, 0.0],
         [0.0, 0.0, 1.0, 0.0]]
    B = [[0.0], [-1.0 / (l * tau)], [1.0 / tau], [0.0]]
    return A, B


def discretize(A, B, Ts):
    n = len(A)
    Ad = [[(A[i][j] * Ts + (1.0 if i == j else 0.0)) for j in range(n)] for i in range(n)]
    Bd = [[B[i][0] * Ts] for i in range(n)]
    return Ad, Bd


def dlqr(Ad, B, Q, R, iters=20000, tol=1e-12):
    n = len(Ad)
    P = [row[:] for row in Q]
    At = transpose(Ad)
    Bt = transpose(B)
    for _ in range(iters):
        BtP = mat_mul(Bt, P)          # 1×n
        BtPB = mat_mul(BtP, B)[0][0]  # 标量
        S = R + BtPB
        AtP = mat_mul(At, P)
        AtPA = mat_mul(AtP, Ad)
        AtPB = mat_mul(AtP, B)        # n×1
        Pn = mat_sub(mat_add(Q, AtPA),
                     [[AtPB[i][0] * BtP[0][j] / S for j in range(n)] for i in range(n)])
        diff = max(abs(Pn[i][j] - P[i][j]) for i in range(n) for j in range(n))
        P = Pn
        if diff < tol:
            break
    BtP = mat_mul(Bt, P)
    BtPB = mat_mul(BtP, B)[0][0]
    K = [[v / (R + BtPB) for v in row] for row in BtP]
    return K, P


def simulate(Ad, Bd, K, x0, steps):
    x = [row[:] for row in x0]
    out = []
    for _ in range(steps):
        u = -sum(K[0][i] * x[i][0] for i in range(len(x)))
        x = [[sum(Ad[i][j] * x[j][0] for j in range(len(x))) + Bd[i][0] * u] for i in range(len(x))]
        out.append([r[0] for r in x])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--l", type=float, default=0.1054)
    ap.add_argument("--r", type=float, default=0.069)
    ap.add_argument("--tau", type=float, default=0.1, help="轮毂速度环时间常数 s")
    ap.add_argument("--Ts", type=float, default=0.0112, help="控制周期 s（89 Hz）")
    ap.add_argument("--qtheta", type=float, default=100.0)
    ap.add_argument("--qw", type=float, default=1.0)
    ap.add_argument("--qv", type=float, default=10.0)
    ap.add_argument("--qx", type=float, default=1.0)
    ap.add_argument("--rr", type=float, default=1.0)
    a = ap.parse_args()

    g = 9.81
    A, B = build(g, a.l, a.tau)
    Ad, Bd = discretize(A, B, a.Ts)
    Q = diag([a.qtheta, a.qw, a.qv, a.qx])
    K, P = dlqr(Ad, Bd, Q, a.rr)

    print(f"参数  l={a.l} m  τ={a.tau} s  Ts={a.Ts*1000:.1f} ms")
    print(f"Q = diag({a.qtheta}, {a.qw}, {a.qv}, {a.qx})   R = {a.rr}")
    print()
    print("Riccati 原始 K（u = −K·x，状态 [θ, θ̇, v, x]）：")
    names = ["θ (rad)", "θ̇ (rad/s)", "v (rad/s)", "x (m)"]
    for i, nm in enumerate(names):
        print(f"  {nm:<12} {K[0][i]:>12.3f}")
    print()
    print("固件 SET_LQR 顺序 [θ, θ̇, x, v]：")
    print(f"  K = [{K[0][0]:.3f}, {K[0][1]:.3f}, {K[0][3]:.3f}, {K[0][2]:.3f}]")
    print("  注意：固件中 v 必须是 m/s、x 必须是 m；轮端 rad/s 要乘 r=0.069。")
    print()

    # 闭环响应：初始倾斜 5°
    x0 = [[math.radians(5.0)], [0.0], [0.0], [0.0]]
    sim = simulate(Ad, Bd, K, x0, int(3.0 / a.Ts))
    print("闭环响应（初值 θ=5°，每 0.1 s）：")
    line = []
    for k in range(0, len(sim), max(1, int(0.1 / a.Ts))):
        line.append(f"θ={math.degrees(sim[k][0]):+.2f}° v={sim[k][2]:+.2f} x={sim[k][3]:+.3f}")
    for i in range(0, len(line), 5):
        print("  " + " | ".join(line[i:i + 5]))

    # 峰值轮速、轮力矩需求
    vmax = max(abs(s[2]) for s in sim)
    amax = max(abs(s[2] - sim[i - 1][2]) / a.Ts for i, s in enumerate(sim) if i > 0)
    print()
    print(f"峰值轮速 {vmax:.2f} rad/s  → 线速度 {vmax*a.r:.2f} m/s")
    print(f"峰值轮加速度 {amax:.1f} rad/s²  → 力矩需求 {0.5*3.6*a.r*a.r*amax/a.r:.1f} N·m（堵转 11 N·m）")


if __name__ == "__main__":
    main()
