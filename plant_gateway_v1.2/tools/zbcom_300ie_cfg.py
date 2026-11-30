#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ZBCOM-300IE 现场配置工具（AT/固件控制命令，帧头 DE DF EF）

数据手册 5.4 节：DE DF EF + 功能码 + 参数，成功回 DE DF EF <功能码> 00。

用法（Linux 板子直接用板载 RS485，不需要 USB 转接器）：
    python3 tools/zbcom_300ie_cfg.py --port /dev/ttyS3 info
    python3 tools/zbcom_300ie_cfg.py --port /dev/ttyS3 bcast
    python3 tools/zbcom_300ie_cfg.py --port /dev/ttyS3 channel 25
    python3 tools/zbcom_300ie_cfg.py --port /dev/ttyS3 dst 0x2010
    python3 tools/zbcom_300ie_cfg.py --port /dev/ttyS3 rssi
    python3 tools/zbcom_300ie_cfg.py --port /dev/ttyS3 all      # 广播+通道25+目标0x2010

Windows 用 USB-485/232 时：--port COM5

注意：
  * 同一个串口不能同时被网关占用，先停网关（/opt/plant_gateway/stop_gateway.sh）；
  * 通道范围 0x0B~0x1A，25 = 0x19；越界时模块回显原值即失败；
  * PAN 与"本机地址"不在这套命令里，必须用 WirelessCfg 设。
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:                     # 板子上不一定装 pyserial，退回 termios
    serial = None


class _RawPort:
    """无 pyserial 时的最小实现（Linux termios，115200 8N1，原始模式）。"""

    def __init__(self, path, timeout):
        import os
        import termios
        self._os = os
        self._termios = termios
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0                                        # iflag
        attrs[1] = 0                                        # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                        # lflag
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.timeout = timeout

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self._os.close(self.fd)

    def reset_input_buffer(self):
        self._termios.tcflush(self.fd, self._termios.TCIFLUSH)

    def write(self, data):
        self._os.write(self.fd, data)

    def flush(self):
        pass

    def read(self, n):
        import select
        chunk = b""
        deadline = time.time() + self.timeout
        while time.time() < deadline:
            r, _, _ = select.select([self.fd], [], [], max(0.0, deadline - time.time()))
            if not r:
                break
            try:
                chunk += self._os.read(self.fd, n)
            except BlockingIOError:
                pass
            if chunk:
                break
        return chunk


def open_port(port, baud, timeout):
    if serial is not None:
        return serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1,
                             timeout=timeout)
    return _RawPort(port, timeout)

HDR = b"\xDE\xDF\xEF"
CMD = {"channel": 0xD1, "dst": 0xD2, "show_src": 0xD3, "mode": 0xD9, "rssi": 0xDA}
NAME = {v: k for k, v in CMD.items()}


def talk(port, baud, payload, wait=0.4):
    with open_port(port, baud, wait) as ser:
        ser.reset_input_buffer()
        ser.write(payload)
        ser.flush()
        time.sleep(wait)
        return ser.read(64)



def report(sent, got):
    hexs = " ".join(f"{b:02X}" for b in sent)
    hexg = " ".join(f"{b:02X}" for b in got) or "(无回帧)"
    print(f"  发: {hexs}\n  收: {hexg}")
    if not got:
        print("  !! 无回帧：查 A/B、MODE 拨码、波特率、是否被网关占用")
        return False
    if got[:3] != HDR:
        print("  !! 回帧帧头不对（期望 DE DF EF）")
        return False
    code = got[3]
    param = got[4:]
    if code == 0xDA:
        val = param[0] if param else 0
        print(f"  信号强度: 0x{val:02X}（0xFF 最好，越小越差）")
        return True
    if param and param[0] == 0x00:
        print(f"  OK（{NAME.get(code, hex(code))} 设置成功）")
        return True
    print(f"  !! 失败：回显参数 0x{param[0]:02X}（通道越界或被拒）")
    return False


def main():
    ap = argparse.ArgumentParser(description="ZBCOM-300IE 配置（DE DF EF 命令）")
    ap.add_argument("--port", required=True, help="/dev/ttyS3 或 COM5")
    ap.add_argument("--baud", type=int, default=115200)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("info", help="读信号强度，确认串口通")
    sub.add_parser("bcast", help="通讯模式=广播")
    sub.add_parser("unicast", help="通讯模式=单播")
    sub.add_parser("rssi", help="查询信号强度")
    p = sub.add_parser("channel", help="设置通道 11~26")
    p.add_argument("value", type=int)
    p = sub.add_parser("dst", help="设置目标网络地址，如 0x2010")
    p.add_argument("value", type=lambda s: int(s, 0))
    p = sub.add_parser("show_src", help="包头显示源地址 0/1")
    p.add_argument("value", type=int, choices=(0, 1))
    sub.add_parser("all", help="广播 + 通道25 + 目标0x2010")

    a = ap.parse_args()

    def send(code, *params):
        payload = HDR + bytes([code]) + bytes(params)
        return report(payload, talk(a.port, a.baud, payload))

    ok = True
    if a.cmd in ("info", "rssi"):
        ok &= send(CMD["rssi"], 0x00, 0x00)
    elif a.cmd in ("bcast", "unicast"):
        ok &= send(CMD["mode"], 0x01 if a.cmd == "bcast" else 0x00)
    elif a.cmd == "channel":
        if not 0x0B <= a.value <= 0x1A:
            print("通道必须 11~26（0x0B~0x1A）", file=sys.stderr)
            return 2
        ok &= send(CMD["channel"], a.value)
    elif a.cmd == "dst":
        ok &= send(CMD["dst"], (a.value >> 8) & 0xFF, a.value & 0xFF)
    elif a.cmd == "show_src":
        ok &= send(CMD["show_src"], a.value)
    elif a.cmd == "all":
        print("1) 通讯模式 = 广播")
        ok &= send(CMD["mode"], 0x01)
        print("2) 通道 = 25 (0x19)")
        ok &= send(CMD["channel"], 0x19)
        print("3) 目标地址 = 0x2010")
        ok &= send(CMD["dst"], 0x20, 0x10)
        print("4) 复核信号强度")
        ok &= send(CMD["rssi"], 0x00, 0x00)

    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
