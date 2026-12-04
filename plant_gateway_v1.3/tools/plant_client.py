#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plant_client.py —— 上位机/终端示例客户端（只依赖 Python 标准库）

用途：
  1) 读取泵的全部状态与四阀开度；
  2) 下发转速给定 / 四阀开度给定；
  3) 轮询观察，验证 v1.1 网关与 ZigBee 四阀联调。

示例：
  python3 tools/plant_client.py frame
  python3 tools/plant_client.py watch 1
  python3 tools/plant_client.py speed 1800
  python3 tools/plant_client.py valve inlet 35
  python3 tools/plant_client.py cmd users.flow_valve.position_setpoint 50 %
  python3 tools/plant_client.py --url http://192.168.24.11:8766 frame

注意：
  - 网关的指令是“绝对给定”，不做限幅；超范围会返回 422。
  - command_id 必须唯一；重复发送同一个 id 且内容相同是幂等的。
"""

import argparse
import json
import sys
import time
import urllib.error
import urllib.request

DEFAULT_URL = "http://127.0.0.1:8766"

VALVE_POINTS = {
    "inlet": ("seawater.inlet_valve.position_setpoint", "进口阀"),
    "outlet": ("seawater.outlet_valve.position_setpoint", "出口阀"),
    "flow": ("users.flow_valve.position_setpoint", "流量阀"),
    "pressure": ("users.pressure_valve.position_setpoint", "压力阀"),
}


def http_get(base, path, timeout=3.0):
    url = base.rstrip("/") + path
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def http_post(base, path, payload, timeout=3.0):
    url = base.rstrip("/") + path
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(
        url, data=data, method="POST",
        headers={"Content-Type": "application/json"},
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as e:
        body = e.read().decode("utf-8", errors="replace")
        try:
            return e.code, json.loads(body)
        except json.JSONDecodeError:
            return e.code, {"raw": body}


def cmd_id():
    return "py-%d" % int(time.time() * 1000)


def print_frame(frame):
    print("time_s=%.2f sequence=%s" % (frame.get("time_s", 0), frame.get("sequence", "-")))
    print("%-58s %12s %-6s %-12s %s" % ("point_id", "value", "unit", "quality", "reason"))
    print("-" * 110)
    for r in frame.get("readings", []):
        print("%-58s %12s %-6s %-12s %s" % (
            r.get("point_id", ""),
            r.get("value", ""),
            r.get("unit", ""),
            r.get("quality", ""),
            r.get("reason", ""),
        ))


def print_health(h):
    keys = [
        "gateway_version", "running", "zigbee_serial_ok", "zigbee_link_ok",
        "zigbee_valves_online", "zigbee_rx", "zigbee_tx", "zigbee_crc_err",
        "blades_online", "cmd_total", "cmd_rejected",
    ]
    for k in keys:
        if k in h:
            print("%-24s %s" % (k, h[k]))


def main():
    ap = argparse.ArgumentParser(description="plant_gateway v1.1 示例客户端")
    ap.add_argument("--url", default=DEFAULT_URL, help="网关地址，默认 %s" % DEFAULT_URL)
    sub = ap.add_subparsers(dest="action", required=True)

    sub.add_parser("manifest", help="打印设备/测点/指令点表")
    sub.add_parser("frame", help="打印一帧测量快照")
    sub.add_parser("health", help="打印链路健康")
    sub.add_parser("state", help="打印设备内部状态（含 ZigBee 统计）")
    sub.add_parser("raw", help="原样打印 JSON 响应")

    p_watch = sub.add_parser("watch", help="按周期轮询 frame")
    p_watch.add_argument("interval", nargs="?", type=float, default=1.0, help="周期秒，默认 1.0")

    p_speed = sub.add_parser("speed", help="下发泵转速给定")
    p_speed.add_argument("rpm", type=float)
    p_speed.add_argument("--id", default=None)

    p_valve = sub.add_parser("valve", help="下发阀门开度给定")
    p_valve.add_argument("valve", choices=sorted(VALVE_POINTS.keys()))
    p_valve.add_argument("pct", type=float)
    p_valve.add_argument("--id", default=None)

    p_cmd = sub.add_parser("cmd", help="按 point_id 下发任意指令")
    p_cmd.add_argument("point_id")
    p_cmd.add_argument("value", type=float)
    p_cmd.add_argument("unit")
    p_cmd.add_argument("--id", default=None)

    args = ap.parse_args()
    base = args.url

    try:
        if args.action == "manifest":
            print(json.dumps(http_get(base, "/plant/manifest"), ensure_ascii=False, indent=2))
        elif args.action == "frame":
            print_frame(http_get(base, "/plant/frame"))
        elif args.action == "health":
            print_health(http_get(base, "/plant/health"))
        elif args.action == "state":
            print(json.dumps(http_get(base, "/plant/state"), ensure_ascii=False, indent=2))
        elif args.action == "raw":
            print(json.dumps(http_get(base, "/plant/frame"), ensure_ascii=False, indent=2))
        elif args.action == "watch":
            while True:
                frame = http_get(base, "/plant/frame")
                speeds = {r["point_id"]: r for r in frame.get("readings", [])}
                v = [speeds.get(k, {}).get("value") for k in (
                    "seawater.inlet_valve.position",
                    "seawater.outlet_valve.position",
                    "users.flow_valve.position",
                    "users.pressure_valve.position",
                )]
                print("t=%7.1fs rpm=%-6s Pin=%-6s Pout=%-6s 阀开度=%s" % (
                    frame.get("time_s", 0),
                    speeds.get("seawater.pump.speed", {}).get("value"),
                    speeds.get("seawater.pump_inlet_pressure.value", {}).get("value"),
                    speeds.get("seawater.pump_outlet_pressure.value", {}).get("value"),
                    "/".join("-" if x is None else "%.1f" % x for x in v),
                ))
                time.sleep(max(0.2, args.interval))
        elif args.action == "speed":
            payload = {
                "point_id": "seawater.pump.speed_setpoint",
                "value": args.rpm,
                "unit": "r/min",
                "command_id": args.id or cmd_id(),
            }
            print(http_post(base, "/plant/commands", payload))
        elif args.action == "valve":
            point, label = VALVE_POINTS[args.valve]
            payload = {
                "point_id": point,
                "value": args.pct,
                "unit": "%",
                "command_id": args.id or cmd_id(),
            }
            print("%s -> %s" % (label, payload))
            print(http_post(base, "/plant/commands", payload))
        elif args.action == "cmd":
            payload = {
                "point_id": args.point_id,
                "value": args.value,
                "unit": args.unit,
                "command_id": args.id or cmd_id(),
            }
            print(http_post(base, "/plant/commands", payload))
    except urllib.error.URLError as e:
        print("连接网关失败：%s" % e, file=sys.stderr)
        print("检查：网关是否启动、端口是否 8766、--url 是否正确", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
