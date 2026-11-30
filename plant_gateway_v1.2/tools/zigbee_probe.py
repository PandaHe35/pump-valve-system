#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
zigbee_probe.py —— ZigBee 模块/四阀联调工具（190905 协议）

依赖：
  pip install pyserial

用途（不经过网关，直接验证 RS485 + ZBCOM-300IE + 四阀）：
  python3 tools/zigbee_probe.py ports
  python3 tools/zigbee_probe.py --port /dev/ttyS3 config     # 仅裸 ZM 模块有效
  python3 tools/zigbee_probe.py --port /dev/ttyS3 listen
  python3 tools/zigbee_probe.py --port /dev/ttyS3 bind
  python3 tools/zigbee_probe.py --port /dev/ttyS3 poll 5
  python3 tools/zigbee_probe.py --port /dev/ttyS3 set inlet 35

台架用 USB-TTL 时把 --port 换成 /dev/ttyUSB0；Windows 示例 --port COM5。
"""

import argparse
import struct
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("缺少 pyserial：pip install pyserial", file=sys.stderr)
    sys.exit(2)

# ---- 190905 网络参数 ----
UNIT_ID = 1
VALVES = {
    "inlet":    (0x2010, 0x10, "进口阀"),
    "outlet":   (0x2020, 0x20, "出口阀"),
    "flow":     (0x2030, 0x30, "流量阀"),
    "pressure": (0x2040, 0x40, "压力阀"),
}
ID_CTL = 0x08010100
ID_CTL_REQ = 0x00010100
ID_CON = 0x08010FFF


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def build_frame(fid: int, device: int, payload: bytes, ts: int = 0) -> bytes:
    # 55 AA | ID(4) | Device(2) | Timestamp(8) | Len(1) | Data | CRC16(2)
    body = bytes([0x55, 0xAA])
    body += struct.pack("<I", fid)
    body += struct.pack("<H", device)
    body += struct.pack("<Q", ts)
    body += bytes([len(payload)]) + payload
    return body + struct.pack("<H", crc16(body))


def parse_frames(buf: bytearray):
    out = []
    while True:
        i = buf.find(b"\x55\xAA")
        if i < 0:
            buf.clear()
            break
        if i > 0:
            del buf[:i]
        if len(buf) < 19:
            break
        plen = buf[16]
        total = 19 + plen
        if len(buf) < total:
            break
        raw = bytes(buf[:total])
        calc = crc16(raw[:-2])
        recv = struct.unpack("<H", raw[-2:])[0]
        if calc != recv:
            del buf[:1]
            continue
        fid, dev = struct.unpack("<IH", raw[2:8])
        payload = raw[17:17 + plen]
        out.append((fid, dev, payload))
        del buf[:total]
    return out


def open_port(args):
    return serial.Serial(args.port, args.baud, timeout=0.1, write_timeout=1.0)


def cmd_ports(_args):
    for p in list_ports.comports():
        print("%-16s %s" % (p.device, p.description))


def cmd_config(args):
    ser = open_port(args)
    ser.reset_input_buffer()
    ser.write(bytes([0xAB, 0xBC, 0xCD, 0xD1, 0x05]))
    rsp = ser.read(69)
    ser.close()
    if len(rsp) < 69:
        print("读配置失败：只收到 %d/69 字节" % len(rsp))
        print("  检查波特率（115200）、TX/RX 是否交叉、模块是否上电")
        return 1
    if rsp[:4] != bytes([0xAB, 0xBC, 0xCD, 0xD1]):
        print("读配置失败：帧头 %s" % rsp[:4].hex())
        return 1
    info = rsp[4:]
    dev_mode, chan = info[32], info[33]
    pan = struct.unpack("<H", info[34:36])[0]
    my = struct.unpack("<H", info[36:38])[0]
    dst = struct.unpack("<H", info[46:48])[0]
    send_mode = info[64]
    print("DevMode    = %d  (0=终端 1=路由)" % dev_mode)
    print("Channel    = 0x%02X" % chan)
    print("PAN ID     = 0x%04X" % pan)
    print("MyAddr     = 0x%04X" % my)
    print("DstAddr    = 0x%04X" % dst)
    print("SendMode   = %d  (0=单播 1=广播)" % send_mode)
    expect = (0, 0x19, 0x1000, 0x2001, 0x2010, 1)
    got = (dev_mode, chan, pan, my, dst, send_mode)
    print("与 190905 泵站配置%s" % ("一致" if got == expect else "不一致；如需网关接管 0x2001，请改配置"))
    return 0


def cmd_bind(args):
    ser = open_port(args)
    for name, (addr, vid, label) in VALVES.items():
        ser.write(build_frame(ID_CON, UNIT_ID, bytes([vid])))
        print("-> %s 连接请求 addr=0x%04X id=0x%02X" % (label, addr, vid))
        time.sleep(0.2)
    _drain(ser, args.seconds)
    ser.close()
    return 0


def cmd_set(args):
    addr, vid, label = VALVES[args.valve]
    ser = open_port(args)
    # 先绑定，再下发
    ser.write(build_frame(ID_CON, UNIT_ID, bytes([vid])))
    time.sleep(0.3)
    payload = bytes([0, 0]) + struct.pack("<h", int(round(args.pct * 10))) + struct.pack("<H", vid)
    ser.write(build_frame(ID_CTL, vid, payload))
    print("-> %s 开度 %.1f%% (addr=0x%04X id=0x%02X)" % (label, args.pct, addr, vid))
    _drain(ser, args.seconds)
    ser.close()
    return 0


def cmd_poll(args):
    print("注意：阀门只有收到控制帧才回状态；poll 会用 %.1f%% 作为保持值下发。" % args.pct)
    print("      确认该开度不会造成工艺风险后再继续（Ctrl+C 取消）。")
    time.sleep(1.0)
    ser = open_port(args)
    payload = bytes([0, 0]) + struct.pack("<h", int(round(args.pct * 10)))
    end = time.time() + args.seconds
    last = {}
    while time.time() < end:
        for name, (addr, vid, label) in VALVES.items():
            if name in last and time.time() - last[name] < args.period:
                continue
            ser.write(build_frame(ID_CON, UNIT_ID, bytes([vid])))
            time.sleep(0.05)
            ser.write(build_frame(ID_CTL, vid, payload + struct.pack("<H", vid)))
            last[name] = time.time()
            time.sleep(0.08)
        _drain(ser, 0.1)
    ser.close()
    return 0


def cmd_listen(args):
    ser = open_port(args)
    print("监听中（Ctrl+C 退出）…")
    try:
        _drain(ser, args.seconds)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
    return 0


def _drain(ser, seconds):
    buf = bytearray()
    end = time.time() + seconds
    while time.time() < end:
        data = ser.read(256)
        if data:
            buf.extend(data)
            for fid, dev, payload in parse_frames(buf):
                t = time.strftime("%H:%M:%S")
                if fid == ID_CTL_REQ and len(payload) >= 8:
                    status, pos, ai1, ai2 = struct.unpack("<Hhhh", payload[:8])
                    print("[%s] 状态 dev=0x%02X 开度=%.1f%% bits=0x%04X AI1=%d AI2=%d" % (
                        t, dev, pos / 10.0, status, ai1, ai2))
                elif fid == ID_CON:
                    print("[%s] 连接应答 dev=0x%02X" % (t, dev))
                else:
                    print("[%s] ID=0x%08X dev=0x%02X len=%d data=%s" % (
                        t, fid, dev, len(payload), payload.hex()))


def main():
    ap = argparse.ArgumentParser(description="ZigBee 模块/四阀联调工具")
    ap.add_argument("--port", default="/dev/ttyS3", help="串口（RS485 tty 或台架 USB-TTL），Windows 如 COM5")
    ap.add_argument("--baud", type=int, default=115200)
    sub = ap.add_subparsers(dest="action", required=True)

    sub.add_parser("ports", help="列出本机串口")
    sub.add_parser("config", help="读取模块 AB BC CD 配置（仅裸 ZM 模块；ZBCOM 不适用）")
    sub.add_parser("bind", help="向四阀发送连接请求")
    sub.add_parser("listen", help="只监听并解码")
    sub.add_parser("poll", help="绑定 + 轮询四阀状态")

    p_set = sub.add_parser("set", help="设置单阀开度")
    p_set.add_argument("valve", choices=sorted(VALVES.keys()))
    p_set.add_argument("pct", type=float)

    for p in (sub.choices["bind"], sub.choices["listen"], sub.choices["poll"], sub.choices["set"]):
        p.add_argument("--seconds", type=float, default=5.0, help="收发观察时长，默认 5 s")

    sub.choices["poll"].add_argument("--pct", type=float, default=50.0,
                                     help="轮询时下发的保持开度，默认 50%%（会真实动作）")
    sub.choices["poll"].add_argument("--period", type=float, default=0.5,
                                     help="每台阀的轮询周期，默认 0.5 s")

    args = ap.parse_args()
    fn = {
        "ports": cmd_ports,
        "config": cmd_config,
        "bind": cmd_bind,
        "listen": cmd_listen,
        "poll": cmd_poll,
        "set": cmd_set,
    }[args.action]
    return fn(args)


if __name__ == "__main__":
    sys.exit(main())
