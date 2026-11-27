"""下行命令小工具（T12/T11 用）。

用法：
  python tools/wc_cmd.py --host 192.168.0.46 ping
  python tools/wc_cmd.py --host 192.168.0.46 alpha 0.012
  python tools/wc_cmd.py --host 192.168.0.46 pid -1.25 -0.203 0.075 3.0
  python tools/wc_cmd.py --host 192.168.0.46 limit 2.0
  python tools/wc_cmd.py --host 192.168.0.46 exit
  python tools/wc_cmd.py --host 192.168.0.46 clear
  python tools/wc_cmd.py --host 192.168.0.46 wheel 1.0 1500
  python tools/wc_cmd.py --host 192.168.0.46 lqr -9.49 -0.990 -0.533 -3.17 0.3
  python tools/wc_cmd.py --host 192.168.0.46 trim -0.5
  python tools/wc_cmd.py --host 192.168.0.46 trimreset

注意：机器人以 100 Hz 向同一端口发遥测（'WL' 开头），必须先按 'WR' 过滤应答，
否则会把遥测序列号误当 status/reason 解析。
"""
import argparse
import socket
import struct
import sys
import time

PORT = 8888
REASON = {
    0: "OK",
    2: "长度错误",
    3: "校验错误",
    5: "参数越界",
    6: "轮毂使能中，拒绝改参数",
    7: "当前不是手动模式",
    8: "轮毂未使能",
}


def xor(buf):
    x = 0
    for b in buf:
        x ^= b
    return x


def frame(typ, payload=b""):
    body = b"WC" + bytes([typ, len(payload)]) + payload
    return body + bytes([xor(body)])


def wait_reply(sock, timeout=1.5):
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            data, _ = sock.recvfrom(200)
        except socket.timeout:
            continue
        if data[:2] == b"WR":
            return data[2], data[3], data[4], data[5], data[6:6 + data[5]]
    return None


def local_ip_toward(host):
    """探测系统发往 host 时会用哪个源地址（多网卡机器必须绑它，否则收不到回包）。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 9))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", required=True)
    ap.add_argument("--bind", default=None, help="本机绑定地址；默认按 --host 自动选网卡")
    ap.add_argument("cmd", choices=["ping", "alpha", "pid", "limit", "exit", "clear", "wheel", "lqr", "trim", "trimreset"])
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    bind_ip = a.bind or local_ip_toward(a.host) or "0.0.0.0"
    sock.bind((bind_ip, PORT))
    sock.settimeout(0.05)

    for _ in range(6):                      # 握手，让机器人记住本机 IP
        sock.sendto(b"HELLO", (a.host, PORT))
        time.sleep(0.15)
    time.sleep(0.3)

    if a.cmd == "ping":
        typ, payload = 1, b""
    elif a.cmd == "exit":
        typ, payload = 4, b""
    elif a.cmd == "clear":
        typ, payload = 6, b""
    elif a.cmd == "wheel":
        if len(a.args) != 2:
            print("wheel 用法: wheel <target_radps> <duration_ms>")
            return 1
        typ, payload = 7, struct.pack("<fH", float(a.args[0]), int(a.args[1]))
    elif a.cmd == "lqr":
        if len(a.args) != 5:
            print("lqr 用法: lqr <k1> <k2> <k3> <k4> <scale>")
            return 1
        typ, payload = 8, struct.pack("<5f", *[float(x) for x in a.args])
    elif a.cmd == "trim":
        if len(a.args) != 1:
            print("trim 用法: trim <degrees>")
            return 1
        typ, payload = 10, struct.pack("<f", float(a.args[0]))
    elif a.cmd == "trimreset":
        typ, payload = 11, b""
    elif a.cmd == "alpha":
        typ, payload = 2, struct.pack("<f", float(a.args[0]))
    elif a.cmd == "limit":
        typ, payload = 5, struct.pack("<f", float(a.args[0]))
    else:  # pid
        typ, payload = 3, struct.pack("<4f", *[float(x) for x in a.args[:4]])

    wait_reply(sock, 0.15)                  # 清掉积压的遥测帧
    sock.sendto(frame(typ, payload), (a.host, PORT))
    r = wait_reply(sock)
    sock.close()

    if r is None:
        print("无应答（检查 IP / 是否已发 HELLO / 防火墙）")
        return 1

    status, rtype, reason, ln, pl = r
    ok = "ACK" if status == 0 else "NAK"
    print(f"{a.cmd}: {ok}  status={status} reason={reason}({REASON.get(reason, '?')})")

    if a.cmd == "ping" and ln == 16:
        alpha, limit, manual, up = struct.unpack("<4f", pl)
        print(f"  alpha={alpha:.4f}  limit={limit:.2f}  manual={int(manual)}  up_start={int(up)}")
    elif a.cmd == "wheel" and ln == 6:
        target, duration = struct.unpack("<fH", pl)
        print(f"  target={target:.3f} rad/s  duration={duration} ms")
    elif a.cmd == "lqr" and ln == 21:
        k1, k2, k3, k4, scale = struct.unpack("<5f", pl[:20])
        order_ver = pl[20]
        if order_ver != 2:
            print(f"LQR 协议版本错误: order_ver={order_ver}，期望2")
            return 1
        print(f"  K=[{k1:.3f}, {k2:.3f}, {k3:.3f}, {k4:.3f}] scale={scale:.3f} order_ver=2")
    elif a.cmd == "trim" and ln == 4:
        print(f"  trim={struct.unpack('<f', pl)[0]:.3f} deg")

    return 0 if status == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
