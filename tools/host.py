#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
BLDC 上位机：串口接收遥测帧，实时画母线电压 / 电流 / 转速。

用法：
    python host.py COM3                 # 只监视
    python host.py COM3 --duty 200      # 先发 20% 占空比，再监视
    python host.py COM3 --rpm 1200      # 闭环 1200 rpm
    python host.py COM3 --stop

依赖：
    pip install pyserial matplotlib
"""

import argparse
import struct
from collections import deque

import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation

HEAD0, HEAD1 = 0xAA, 0x55

CMD_START = 0x01
CMD_STOP = 0x02
CMD_SET_DUTY = 0x03
CMD_SET_RPM = 0x04
CMD_SET_DIR = 0x05
CMD_CLEAR_FAULT = 0x06
CMD_TELEMETRY = 0x81

WINDOW = 400          # 显示最近 N 个点（50 Hz 遥测 -> 8 秒）


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def build_frame(cmd: int, payload: bytes = b"") -> bytes:
    body = bytes([cmd]) + payload
    return bytes([HEAD0, HEAD1, len(body)]) + body + bytes([crc8(bytes([len(body)]) + body)])


class Parser:
    """逐字节状态机，自动处理粘包/半包。"""

    def __init__(self):
        self.state = 0          # 0=等AA  1=等55  2=等LEN  3=收BODY
        self.length = 0
        self.buf = bytearray()
        self.frames = []

    def feed(self, data: bytes):
        for byte in data:
            self._feed_byte(byte)

    def _feed_byte(self, byte: int):
        if self.state == 0:
            if byte == HEAD0:
                self.state = 1
        elif self.state == 1:
            if byte == HEAD1:
                self.state = 2
            elif byte != HEAD0:
                self.state = 0
        elif self.state == 2:
            if 1 <= byte <= 24:
                self.length = byte
                self.buf.clear()
                self.state = 3
            else:
                self.state = 0
        else:
            self.buf.append(byte)
            if len(self.buf) == self.length + 1:
                body, crc = bytes(self.buf[:-1]), self.buf[-1]
                if crc8(bytes([self.length]) + body) == crc:
                    self.frames.append((body[0], body[1:]))
                self.state = 0

    def pop(self):
        frames, self.frames = self.frames, []
        return frames


def parse_telemetry(payload: bytes):
    """返回 (vbus_mv, curr_ma, rpm, duty, hall, fault)"""
    if len(payload) < 10:
        return None
    return struct.unpack("<HHhHBB", payload[:10])


def send(ser, cmd, payload=b""):
    ser.write(build_frame(cmd, payload))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", help="串口号，例如 COM3 或 /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duty", type=int, help="发一次占空比 0~1000")
    ap.add_argument("--rpm", type=int, help="闭环目标转速")
    ap.add_argument("--dir", type=int, choices=[0, 1], help="方向 0 正 / 1 反")
    ap.add_argument("--start", action="store_true")
    ap.add_argument("--stop", action="store_true")
    ap.add_argument("--clear", action="store_true", help="清故障")
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except Exception as e:
        print(f"打开串口失败: {e}")
        return 1

    if args.clear:
        send(ser, CMD_CLEAR_FAULT)
    if args.dir is not None:
        send(ser, CMD_SET_DIR, bytes([args.dir]))
    if args.start:
        send(ser, CMD_START)
    if args.stop:
        send(ser, CMD_STOP)
    if args.duty is not None:
        send(ser, CMD_SET_DUTY, struct.pack("<H", args.duty))
    if args.rpm is not None:
        send(ser, CMD_SET_RPM, struct.pack("<h", args.rpm))

    t_buf = deque(maxlen=WINDOW)
    v_buf = deque(maxlen=WINDOW)
    i_buf = deque(maxlen=WINDOW)
    r_buf = deque(maxlen=WINDOW)

    parser = Parser()
    count = 0

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
    fig.suptitle("BLDC 六步换相 - 实时遥测")
    (ln_v,) = axes[0].plot([], [], color="#d0a020", lw=1.2)
    (ln_i,) = axes[1].plot([], [], color="#d04040", lw=1.2)
    (ln_r,) = axes[2].plot([], [], color="#2080d0", lw=1.2)
    axes[0].set_ylabel("母线电压 (V)")
    axes[1].set_ylabel("电流 (A)")
    axes[2].set_ylabel("转速 (rpm)")
    axes[2].set_xlabel("时间 (s)")
    for ax in axes:
        ax.grid(True, alpha=0.3)

    def update(_frame):
        nonlocal count

        try:
            data = ser.read(1024)
        except Exception:
            data = b""

        parser.feed(data)

        for cmd, payload in parser.pop():
            if cmd != CMD_TELEMETRY:
                continue
            tm = parse_telemetry(payload)
            if tm is None:
                continue
            vbus_mv, curr_ma, rpm, duty, hall, fault = tm
            count += 1
            t_buf.append(count * 0.02)
            v_buf.append(vbus_mv / 1000.0)
            i_buf.append(curr_ma / 1000.0)
            r_buf.append(rpm)

        if not t_buf:
            return ln_v, ln_i, ln_r

        ln_v.set_data(t_buf, v_buf)
        ln_i.set_data(t_buf, i_buf)
        ln_r.set_data(t_buf, r_buf)

        axes[0].set_ylim(0, max(30.0, max(v_buf) * 1.2))
        axes[1].set_ylim(0, max(1.0, max(i_buf) * 1.2))
        axes[2].set_ylim(0, max(200, max(r_buf) * 1.2))
        axes[2].set_xlim(max(0, t_buf[-1] - WINDOW * 0.02), t_buf[-1] + 0.1)
        return ln_v, ln_i, ln_r

    ani = animation.FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    try:
        plt.show()
    finally:
        ser.close()
        print(f"共收到 {count} 帧遥测")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
