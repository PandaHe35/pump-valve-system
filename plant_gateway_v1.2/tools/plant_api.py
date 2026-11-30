#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plant_api.py —— 可复用的 PlantClient（只依赖标准库）

终端业务代码可以直接：

    from plant_api import PlantClient

    pc = PlantClient("http://127.0.0.1:8766")
    frame = pc.frame()
    pc.set_valve("inlet", 35)
    pc.set_speed(1800)

接口与 v1.0 完全一致；v1.1 只是四阀数据来源变成 ZigBee。
"""

import json
import time
import urllib.error
import urllib.request


class PlantError(RuntimeError):
    pass


class PlantClient:
    def __init__(self, base_url="http://127.0.0.1:8766", timeout=3.0):
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    # ------------------------------------------------------------ HTTP
    def _get(self, path):
        url = self.base_url + path
        try:
            with urllib.request.urlopen(url, timeout=self.timeout) as r:
                return json.loads(r.read().decode("utf-8"))
        except (urllib.error.URLError, json.JSONDecodeError) as e:
            raise PlantError("GET %s failed: %s" % (path, e)) from e

    def _post(self, path, payload):
        url = self.base_url + path
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        req = urllib.request.Request(
            url, data=data, method="POST",
            headers={"Content-Type": "application/json"},
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return r.status, json.loads(r.read().decode("utf-8"))
        except urllib.error.HTTPError as e:
            body = e.read().decode("utf-8", errors="replace")
            try:
                return e.code, json.loads(body)
            except json.JSONDecodeError:
                return e.code, {"raw": body}
        except urllib.error.URLError as e:
            raise PlantError("POST %s failed: %s" % (path, e)) from e

    # ------------------------------------------------------------ 读
    def manifest(self):
        return self._get("/plant/manifest")

    def capabilities(self):
        return self._get("/plant/capabilities")

    def frame(self):
        return self._get("/plant/frame")

    def health(self):
        return self._get("/plant/health")

    def state(self):
        return self._get("/plant/state")

    def topology(self):
        return self._get("/plant/topology")

    def heartbeat(self):
        return self._post("/plant/heartbeat", {})

    # ------------------------------------------------------------ 写
    def command(self, point_id, value, unit, command_id=None):
        """下发绝对给定。返回 (http_status, receipt)。"""
        payload = {
            "point_id": point_id,
            "value": float(value),
            "unit": unit,
            "command_id": command_id or ("py-%d" % int(time.time() * 1000)),
        }
        return self._post("/plant/commands", payload)

    def set_speed(self, rpm, command_id=None):
        return self.command("seawater.pump.speed_setpoint", rpm, "r/min", command_id)

    def set_valve(self, valve, pct, command_id=None):
        points = {
            "inlet": "seawater.inlet_valve.position_setpoint",
            "outlet": "seawater.outlet_valve.position_setpoint",
            "flow": "users.flow_valve.position_setpoint",
            "pressure": "users.pressure_valve.position_setpoint",
        }
        if valve not in points:
            raise ValueError("valve 必须是 %s" % sorted(points))
        return self.command(points[valve], pct, "%", command_id)

    # ------------------------------------------------------------ 便捷读取
    def readings(self):
        """返回 {point_id: reading_dict}，便于按点取值。"""
        return {r["point_id"]: r for r in self.frame().get("readings", [])}

    def value(self, point_id):
        r = self.readings().get(point_id)
        return None if r is None else r.get("value")

    def watch(self, interval=1.0):
        """生成器：持续 yield frame。"""
        while True:
            yield self.frame()
            time.sleep(max(0.05, interval))


if __name__ == "__main__":
    # 简单自检
    import sys
    url = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:8766"
    pc = PlantClient(url)
    print(json.dumps(pc.health(), ensure_ascii=False, indent=2))
