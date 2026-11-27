#!/usr/bin/env python3
"""
轮足机器人 WiFi UDP 遥测接收端

用法：
    python udp_monitor.py                      # 收包 + 存 CSV
    python udp_monitor.py --plot               # 结束后画曲线
    python udp_monitor.py --host 192.168.4.1   # 改目标地址（AP 模式默认即可）

前置：电脑连上机器人热点 SF-WheelBot（密码 12345678）
"""

import argparse
import os
import queue
import socket
import statistics
import struct
import sys
import threading
import time
from collections import deque

# 必须和 telemetry.cpp 的打包顺序完全一致
FMT = "<2sH16fIBBBfI4B4B4BI4f4f4IIBBhh"
PKT_LEN = struct.calcsize(FMT)          # 157
NAMES = ["pitch", "gyroY", "gyroY_raw", "roll", "gyroZ",
         "fb", "steer", "legH",
         "w1t", "w2t", "vel1", "vel2",
         "q1", "q2", "q3", "q4",
         "t_ms", "up_start", "eh_flag",
         "gyro_ok", "gyroY_off", "imu_cnt",
         "err1", "err2", "err3", "err4",
         "tmos1", "tmos2", "tmos3", "tmos4",
         "tmot1", "tmot2", "tmot3", "tmot4",
         "can_tx_fail",
         "q1_fb", "q2_fb", "q3_fb", "q4_fb",
         "dq1_fb", "dq2_fb", "dq3_fb", "dq4_fb",
         "rx1", "rx2", "rx3", "rx4",
         "rx_missed", "rx_fill", "lqr_state", "x_pos_mm", "trim_int"]

CMD_NAMES = {
    1: "PING", 2: "SET_ALPHA", 3: "SET_PID",
    4: "EXIT_MANUAL", 5: "SET_LIMIT", 6: "CLEAR_ERR",
    7: "WHEEL_TEST", 8: "SET_LQR", 10: "SET_TRIM", 11: "TRIM_RESET",
}
REASONS = {
    0: "OK", 1: "未知命令", 2: "长度错误", 3: "校验错",
    4: "来源IP不匹配", 5: "参数越界", 6: "轮毂已使能",
    7: "未处于手动模式", 8: "轮毂未使能",
}


def xor_checksum(data):
    value = 0
    for byte in data:
        value ^= byte
    return value


def send_command(sock, host, port, line):
    parts = line.strip().split()
    if not parts:
        return
    name = parts[0].lower()
    try:
        if name == "ping" and len(parts) == 1:
            cmd_type, payload = 1, b""
        elif name == "alpha" and len(parts) == 2:
            cmd_type, payload = 2, struct.pack("<f", float(parts[1]))
        elif name == "pid" and len(parts) == 5:
            cmd_type, payload = 3, struct.pack("<4f", *map(float, parts[1:]))
        elif name in ("exit", "exit_manual") and len(parts) == 1:
            cmd_type, payload = 4, b""
        elif name == "limit" and len(parts) == 2:
            cmd_type, payload = 5, struct.pack("<f", float(parts[1]))
        elif name == "clear" and len(parts) == 1:
            cmd_type, payload = 6, b""
        elif name in ("wheel", "wheel_test") and len(parts) == 3:
            cmd_type, payload = 7, struct.pack("<fH", float(parts[1]), int(parts[2]))
        elif name == "lqr" and len(parts) == 6:
            cmd_type, payload = 8, struct.pack("<5f", *map(float, parts[1:]))
        elif name == "trim" and len(parts) == 2:
            cmd_type, payload = 10, struct.pack("<f", float(parts[1]))
        elif name == "trimreset" and len(parts) == 1:
            cmd_type, payload = 11, b""
        else:
            print(f"\n[cmd] 用法错误: {line}")
            return
    except ValueError:
        print(f"\n[cmd] 参数不是有效数字: {line}")
        return

    frame = struct.pack("<2sBB", b"WC", cmd_type, len(payload)) + payload
    frame += bytes([xor_checksum(frame)])
    sock.sendto(frame, (host, port))
    print(f"\n[cmd] {CMD_NAMES[cmd_type]} -> {host}:{port}")


def handle_reply(data):
    if len(data) < 7 or data[:2] != b"WR":
        return False
    status, cmd_type, reason, plen = data[2], data[3], data[4], data[5]
    if len(data) != 7 + plen or xor_checksum(data[:-1]) != data[-1]:
        print("\n[cmd] 应答帧校验失败")
        return True

    kind = "ACK" if status == 0 else "NAK"
    name = CMD_NAMES.get(cmd_type, f"type={cmd_type}")
    print(f"\n[cmd] {kind} {name}: {REASONS.get(reason, reason)}")
    if plen == 4:
        print(f"[cmd] 回显: {struct.unpack('<f', data[6:10])[0]:.6g}")
    elif plen == 16 and cmd_type == 1:
        alpha, limit, manual, enabled = struct.unpack("<4f", data[6:22])
        print(f"[cmd] alpha={alpha:.6g} limit={limit:.3f} manual={int(manual)} en={int(enabled)}")
    elif plen == 16:
        gains = struct.unpack("<4f", data[6:22])
        print("[cmd] vel_kp={:.6g} balance_kp={:.6g} balance_kd={:.6g} robot_kp={:.6g}".format(*gains))
    elif plen == 6 and cmd_type == 7:
        target, duration = struct.unpack("<fH", data[6:12])
        print(f"[cmd] wheel target={target:.6g} rad/s duration={duration} ms")
    elif plen == 21 and cmd_type == 8:
        gains = struct.unpack("<5f", data[6:26])
        order_ver = data[26]
        if order_ver != 2:
            print(f"[cmd] LQR 协议版本错: order_ver={order_ver}，期望2")
            return True
        print("[cmd] LQR K=[{:.6g}, {:.6g}, {:.6g}, {:.6g}] scale={:.6g} order_ver=2".format(*gains))
    return True


def start_console(commands, stop):
    if not sys.stdin.isatty():
        return None

    def read_lines():
        while not stop.is_set():
            try:
                line = input("\ncmd> ")
            except (EOFError, KeyboardInterrupt):
                return
            if line.strip():
                commands.put(line.strip())

    thread = threading.Thread(target=read_lines, daemon=True)
    thread.start()
    return thread


def imu_hz_series(rows, window_ms=500):
    """Use imu_cnt and robot millis deltas to estimate f_imu.

    必须跨多帧累加：遥测 100 Hz，相邻帧只差 ~10 ms，用相邻帧永远凑不到窗口。
    做法：对每个起点 i，向后找第一个满足 t_ms[j]-t_ms[i] >= window_ms 的 j。
    """
    if len(rows) < 2:
        return []
    tms = [int(r["t_ms"]) for r in rows]
    cnt = [int(r["imu_cnt"]) for r in rows]
    out = []
    j = 0
    for i in range(len(rows)):
        if j < i:
            j = i
        while j < len(rows) and tms[j] - tms[i] < window_ms:
            j += 1
        if j >= len(rows):
            break
        dt = tms[j] - tms[i]
        if dt > 0:
            dc = (cnt[j] - cnt[i]) & 0xFFFFFFFF
            out.append((tms[j] / 1000.0, dc * 1000.0 / dt))
    return out


def discover(sock, hosts, port, tries=8):
    """给机器人发探测包，让它记住本机 IP。

    AP 模式：目标固定 192.168.4.1
    STA 模式：用广播找，不需要知道机器人 IP
    """
    for i in range(tries):
        for h in hosts:
            try:
                sock.sendto(b"HELLO", (h, port))
            except OSError:
                pass
        time.sleep(0.5)


def local_ip_toward(host):
    """探测系统发往 host 时会用哪个源地址。

    多网卡机器（VMware / Radmin VPN / 以太网 / WLAN 同时存在）上，
    绑定 0.0.0.0 时系统可能挑到别的网卡地址，机器人把回包发到那里，
    本进程就收不到——表现为 ping 通、但一帧遥测都没有。
    """
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 9))          # UDP connect 不发包，只查路由
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=None,
                    help="机器人 IP。不填则自动：广播 + 192.168.4.1")
    ap.add_argument("--bind", default=None,
                    help="本机绑定地址；默认按 --host 自动选对应网卡")
    ap.add_argument("--port", type=int, default=8888)
    ap.add_argument("--csv", default="telemetry.csv")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--seconds", type=float, default=0, help="0 = 一直录到 Ctrl+C")
    ap.add_argument("--script", default=None,
                    help="启动后批量执行命令，可用分号分隔或传入文本文件")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    bind_ip = args.bind
    if bind_ip is None and args.host:
        bind_ip = local_ip_toward(args.host) or "0.0.0.0"
    sock.bind((bind_ip or "0.0.0.0", args.port))
    sock.settimeout(1.0)
    print(f"[i] 本机绑定 {bind_ip or '0.0.0.0'}:{args.port}")

    hosts = [args.host] if args.host else ["255.255.255.255", "192.168.4.1"]
    print(f"[i] 监听 UDP {args.port}，探测目标 {hosts}")
    print("[i] AP 模式需电脑连上 SF-WheelBot；STA 模式需电脑与机器人同一局域网")
    discover(sock, hosts, args.port)
    print("[i] 等待数据…（机器人必须已上电且烧录了带遥测的固件）")
    print("[i] 命令: ping | alpha 0.02 | pid vk bk bd rk | limit 2.0 | exit | clear | wheel 1.0 1500 | lqr -9.49 -0.990 -0.533 -3.17 scale | trim -0.5 | trimreset")

    rows = []
    t_start = None
    last_print = 0.0
    t0 = time.time()
    seq_prev = None
    lost = 0
    first_frame = True
    robot_host = args.host or "192.168.4.1"
    command_queue = queue.Queue()
    stop_input = threading.Event()
    start_console(command_queue, stop_input)

    if args.script:
        if os.path.isfile(args.script):
            with open(args.script, encoding="utf-8") as script:
                script_lines = script.read().replace("\n", ";")
        else:
            script_lines = args.script
        for command in script_lines.split(";"):
            if command.strip():
                send_command(sock, robot_host, args.port, command.strip())

    try:
        while True:
            if args.seconds and (time.time() - t0) > args.seconds:
                break
            data = None
            try:
                data, addr = sock.recvfrom(256)
            except socket.timeout:
                print("\r[i] 暂无数据…", end="", flush=True)

            try:
                while True:
                    send_command(sock, robot_host, args.port, command_queue.get_nowait())
            except queue.Empty:
                pass

            if data is None:
                continue

            if handle_reply(data):
                continue

            if len(data) != PKT_LEN:
                continue
            v = struct.unpack(FMT, data)
            if v[0] != b"WL":
                continue

            seq = v[1]
            if seq_prev is not None and seq != (seq_prev + 1) & 0xFFFF:
                lost += (seq - seq_prev - 1) & 0xFFFF
            seq_prev = seq

            if t_start is None:
                t_start = time.time()
                print(f"\n[i] 收到第一帧，来自 {addr[0]}")

            row = dict(zip(NAMES, v[2:]))
            rows.append(row)

            if first_frame:
                if row["gyro_ok"] == 1:
                    print(f"[标定] OK   Y 轴零偏 {row['gyroY_off']:+.2f} deg/s")
                else:
                    print("[标定] 失败！offset 已被清零，本次数据带原始零偏，不建议作为基线")
                first_frame = False

            now = time.time()
            if now - last_print > 0.2:
                last_print = now
                print(f"\r pitch={row['pitch']:7.2f}  gyroY={row['gyroY']:7.2f}  "
                      f"raw={row['gyroY_raw']:7.2f}  "
                      f"roll={row['roll']:6.2f}  "
                      f"w1t={row['w1t']:6.2f}  w2t={row['w2t']:6.2f}  "
                      f"vel1={row['vel1']:6.2f}  vel2={row['vel2']:6.2f}  "
                      f"fb={row['fb']:5.2f}  H={row['legH']:5.0f}  "
                      f"en={row['up_start']}  帧={len(rows)}", end="", flush=True)
    except KeyboardInterrupt:
        print("\n[i] 手动停止")
    finally:
        stop_input.set()

    sock.close()

    if not rows:
        print("\n[!] 一帧都没收到。检查：① 电脑是否连上 SF-WheelBot 热点 ② 固件是否烧了遥测版 "
              "③ Windows 防火墙是否拦截了 UDP 8888")
        return

    dur = time.time() - t_start
    print(f"\n[i] 共 {len(rows)} 帧，{dur:.1f} 秒，平均 {len(rows)/dur:.1f} Hz，丢帧 {lost}")

    # 主循环健康度：CAN 无应答时 loop() 会被 4x1000ms 超时卡住，快照几乎不更新
    _tms = [r["t_ms"] for r in rows]
    _uniq = len(set(_tms))
    _span = (_tms[-1] - _tms[0]) / 1000.0 if _tms[-1] >= _tms[0] else dur
    _fps = len(rows) / max(_span, 0.001)
    if _uniq < len(rows) * 0.5 or _fps < 80:
        print(f"[!] 主循环疑似卡住：{_uniq} 个不同快照 / {len(rows)} 帧（{_fps:.0f} Hz）")
        print("    最常见原因：电池没开 → 关节电机不应答 CAN → 每帧等满 1000ms 超时 x4")
        print("    处理：打开电池开关重测；本次数据不可用于分析")
    else:
        print(f"[体检] 主循环健康：{_uniq} 个不同快照 / {len(rows)} 帧（{_fps:.0f} Hz）")

    with open(args.csv, "w", encoding="utf-8") as f:
        f.write("t_s," + ",".join(NAMES) + "\n")
        for i, r in enumerate(rows):
            f.write(f"{(r['t_ms'] - rows[0]['t_ms'])/1000.0:.4f}," +
                    ",".join(str(r[n]) for n in NAMES) + "\n")
    print(f"[i] 已保存 {args.csv}")

    # 快速体检
    v1 = max(abs(r["vel1"]) for r in rows)
    v2 = max(abs(r["vel2"]) for r in rows)
    print(f"[体检] 轮速最大绝对值 vel1={v1:.3f} vel2={v2:.3f}", end="")
    if v1 < 1e-6 and v2 < 1e-6:
        print("  ← 全程为 0，速度反馈可能没通（或轮毂未使能）")
    else:
        print("  ← 反馈正常")

    hz = [value for _, value in imu_hz_series(rows)]
    if len(hz) >= 4:
        q = statistics.quantiles(hz, n=4)
        print(f"[IMU] f_imu 中位数 {statistics.median(hz):.0f} Hz  "
              f"P25 {q[0]:.0f}  P75 {q[2]:.0f}")
    else:
        print(f"[IMU] 有效频率样本不足: {len(hz)}")

    span = (_tms[-1] - _tms[0]) / 1000.0
    if span > 0:
        rx_rates = []
        for name in ("rx1", "rx2", "rx3", "rx4"):
            delta = (int(rows[-1][name]) - int(rows[0][name])) & 0xFFFFFFFF
            rx_rates.append(delta / span)
        print("[CAN RX] 每节点 " + "  ".join(
            f"{name}={rate:.1f}/s" for name, rate in zip(("rx1", "rx2", "rx3", "rx4"), rx_rates)))
        if rx_rates and statistics.mean(rx_rates) > 0:
            spread = (max(rx_rates) - min(rx_rates)) / statistics.mean(rx_rates) * 100.0
            print(f"[CAN RX] 四节点速率最大差异 {spread:.2f}%")

        fills = sorted(int(r["rx_fill"]) for r in rows)
        p95_index = int(0.95 * (len(fills) - 1))
        missed_delta = (int(rows[-1]["rx_missed"]) - int(rows[0]["rx_missed"])) & 0xFFFFFFFF
        print(f"[CAN RX] rx_fill 中位 {statistics.median(fills):.0f}  "
              f"P95 {fills[p95_index]}  最大 {fills[-1]}  rx_missed 增量 {missed_delta}")

    if args.plot:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            t = [(r["t_ms"] - rows[0]["t_ms"]) / 1000.0 for r in rows]
            fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
            ax[0].plot(t, [r["pitch"] for r in rows], lw=1)
            ax[0].set_ylabel("pitch (deg)"); ax[0].grid(alpha=.25)
            ax[0].set_title("轮足遥测")
            ax[1].plot(t, [r["vel1"] for r in rows], lw=1, label="vel1")
            ax[1].plot(t, [r["vel2"] for r in rows], lw=1, label="vel2")
            ax[1].set_ylabel("wheel vel"); ax[1].legend(); ax[1].grid(alpha=.25)
            ax[2].plot(t, [r["w1t"] for r in rows], lw=1, label="target1")
            ax[2].plot(t, [r["fb"] for r in rows], lw=1, label="cmd")
            ax[2].set_ylabel("wheel cmd"); ax[2].set_xlabel("time (s)")
            ax[2].legend(); ax[2].grid(alpha=.25)
            fig.tight_layout()
            out = args.csv.rsplit(".", 1)[0] + ".png"
            fig.savefig(out, dpi=130)
            print(f"[i] 曲线已保存 {out}")
        except ImportError:
            print("[i] 未安装 matplotlib，跳过画图")


if __name__ == "__main__":
    main()
