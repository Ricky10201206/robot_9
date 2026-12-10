#!/usr/bin/env python3
"""
连续发送 HCR 腰部 action 27（speedL）到 Redis。

协议说明（与 HCR/JD 一致）：
  key      : waist_move
  action   : 27
  vx       : m/s
  vz       : m/s
  vtheta   : deg/s
  每条消息只执行一个 10 ms 步长，所以必须持续发送。

有效平均速度 ≈ 单条速度 × 0.01 × 发送频率。
例如 --rate 100 时，--vz 0.1 的平均速度约为 0.1 m/s；
--rate 10 时，同样 --vz 0.1 的平均速度约为 0.01 m/s。

脚本不依赖 redis-py，只使用 Python 标准库直接发 RESP 命令。
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import time


class RedisError(RuntimeError):
    pass


class MiniRedis:
    """只实现 SET / AUTH 的最小 RESP 客户端。"""

    def __init__(self, host: str, port: int, password: str, timeout: float = 2.0):
        self.host = host
        self.port = port
        self.password = password
        self.timeout = timeout
        self.sock: socket.socket | None = None
        self.reader = None
        self.pending = 0

    def connect(self) -> None:
        self.close()
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.sock.settimeout(self.timeout)
        self.reader = self.sock.makefile("rb")

        if self.password:
            reply = self.command("AUTH", self.password)
            if reply not in ("OK",):
                raise RedisError(f"AUTH failed: {reply}")

    def close(self) -> None:
        if self.reader is not None:
            try:
                self.reader.close()
            except Exception:
                pass
            self.reader = None
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _encode(self, args) -> bytes:
        out = [f"*{len(args)}\r\n".encode()]
        for arg in args:
            data = str(arg).encode()
            out.append(f"${len(data)}\r\n".encode())
            out.append(data)
            out.append(b"\r\n")
        return b"".join(out)

    def _read_reply(self):
        line = self.reader.readline()
        if not line:
            raise RedisError("Redis connection closed")
        if len(line) < 3 or not line.endswith(b"\r\n"):
            raise RedisError(f"bad Redis reply: {line!r}")

        prefix, body = line[:1], line[1:-2]
        if prefix in (b"+", b"-", b":"):
            text = body.decode(errors="replace")
            if prefix == b"-":
                raise RedisError(text)
            return text

        if prefix == b"$":
            length = int(body)
            if length == -1:
                return None
            data = self.reader.read(length)
            self.reader.read(2)
            return data.decode(errors="replace")

        if prefix == b"*":
            count = int(body)
            if count == -1:
                return None
            return [self._read_reply() for _ in range(count)]

        raise RedisError(f"unsupported Redis reply: {line!r}")

    def command(self, *args):
        if self.sock is None:
            self.connect()
        self.sock.sendall(self._encode(args))
        return self._read_reply()

    def set(self, key: str, value: str) -> None:
        reply = self.command("SET", key, value)
        if reply != "OK":
            raise RedisError(f"SET {key} failed: {reply}")

    def set_async(self, key: str, value: str) -> None:
        """只发送、不等待应答；用于高频连续控制。"""
        if self.sock is None:
            self.connect()
        self.sock.sendall(self._encode(("SET", key, value)))
        self.pending += 1

    def drain(self) -> None:
        """读取并检查所有未完成的 SET 应答。"""
        while self.pending > 0:
            reply = self._read_reply()
            self.pending -= 1
            if reply != "OK":
                raise RedisError(f"SET failed: {reply}")


def build_payload(task_id: int, arm_id: int, vx: float, vz: float, vtheta: float) -> str:
    return json.dumps(
        {
            "taskID": task_id,
            "armID": arm_id,
            "action": 27,
            "params": {"vx": vx, "vz": vz, "vtheta": vtheta},
        },
        separators=(",", ":"),
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="连续发送 HCR 腰部 action 27（speedL）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--host", default="127.0.0.1", help="Redis host")
    parser.add_argument("--port", type=int, default=6379, help="Redis port")
    parser.add_argument("--password", default="", help="Redis password")
    parser.add_argument("--key", default="body_flex_move", help="控制 key")
    parser.add_argument("--arm-id", type=int, default=3, help="armID")
    parser.add_argument("--vx", type=float, default=0.0, help="x 方向速度，m/s")
    parser.add_argument("--vz", type=float, default=0.0, help="z 方向速度，m/s")
    parser.add_argument("--vtheta", type=float, default=0.0, help="theta 角速度，deg/s")
    parser.add_argument("--rate", type=float, default=100.0, help="发送频率，Hz")
    parser.add_argument("--duration", type=float, default=0.0, help="持续秒数，0 表示直到 Ctrl-C")
    parser.add_argument("--print-every", type=float, default=1.0, help="状态打印间隔，秒")
    parser.add_argument("--warmup", type=float, default=0.2, help="启动前等待秒数")
    args = parser.parse_args()

    if args.rate <= 0:
        print("--rate 必须大于 0", file=sys.stderr)
        return 2
    if args.duration < 0:
        print("--duration 不能为负", file=sys.stderr)
        return 2

    period = 1.0 / args.rate
    # 每条消息执行 10 ms，因此平均速度 = 单条速度 * 0.01 * rate。
    effective = 0.01 * args.rate
    print("连续 speedL 控制")
    print(f"  Redis       : {args.host}:{args.port}  key={args.key}")
    print(f"  指令速度    : vx={args.vx} m/s, vz={args.vz} m/s, vtheta={args.vtheta} deg/s")
    print(f"  发送频率    : {args.rate:.1f} Hz")
    print(f"  平均速度约  : vx={args.vx * effective:.6f} m/s, "
          f"vz={args.vz * effective:.6f} m/s, vtheta={args.vtheta * effective:.6f} deg/s")
    print(f"  持续时间    : {'Ctrl-C 停止' if args.duration == 0 else f'{args.duration:.1f} s'}")
    print()

    client = MiniRedis(args.host, args.port, args.password)
    try:
        client.connect()
    except Exception as exc:
        print(f"连接 Redis 失败: {exc}", file=sys.stderr)
        return 1

    # taskID 必须每条不同；HCR/JD 会按 taskID 去重。
    task_id = int(time.time() * 1000) * 1000
    start = time.monotonic()
    next_send = start + args.warmup
    send_start: float | None = None
    last_print = start
    sent = 0

    print("开始发送，Ctrl-C 停止。")
    try:
        while True:
            now = time.monotonic()

            if now < next_send:
                time.sleep(min(next_send - now, period))
                continue

            if send_start is None:
                send_start = now
                last_print = now

            if args.duration > 0 and now - send_start >= args.duration:
                break

            task_id += 1
            payload = build_payload(task_id, args.arm_id, args.vx, args.vz, args.vtheta)
            try:
                client.set_async(args.key, payload)
                # 每 50 条检查一次应答，兼顾吞吐和错误发现。
                if client.pending >= 50:
                    client.drain()
            except Exception as exc:
                print(f"\n发送失败: {exc}", file=sys.stderr)
                return 1
            sent += 1

            next_send += period
            if now - next_send > period:
                # 已经落后超过一个周期，重新对齐，避免突发补发。
                next_send = now + period

            if now - last_print >= args.print_every:
                elapsed = now - (send_start if send_start is not None else start)
                actual_rate = sent / elapsed if elapsed > 0 else 0.0
                print(
                    f"\r已发送 {sent} 条，实际频率 {actual_rate:.1f} Hz，"
                    f"taskID={task_id}",
                    end="",
                    flush=True,
                )
                last_print = now
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，停止发送。")
    finally:
        try:
            client.drain()
        except Exception as exc:
            print(f"\n检查最后应答失败: {exc}", file=sys.stderr)
        print()
        client.close()

    print(f"共发送 {sent} 条。停止发送后，执行器会停在最后一个 10 ms 步长的目标点。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
