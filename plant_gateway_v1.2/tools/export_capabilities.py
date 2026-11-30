#!/usr/bin/env python3
"""把物理层的 /plant/capabilities 导出成网关的标定文件。

用法：
    python tools/export_capabilities.py \
        --plant http://127.0.0.1:8767 \
        --out deploy/capabilities_pump_rig_thermal.json

为什么要有这个脚本：
    网关 `[capabilities] capabilities_file` 里的文件会被**原样**转发给终端。
    它必须与物理层（或实机标定表）同源，否则终端 ControlModel 会拿错参数算给定，
    表现为闭环静差、误报警。改物理层配置后必须重新导出，否则两边又会对不上。

只依赖标准库；可在 Windows/Linux 上跑。
"""
import argparse
import json
import sys
import urllib.request


def main() -> int:
    ap = argparse.ArgumentParser(description="导出物理层 capabilities 作为网关标定文件")
    ap.add_argument("--plant", default="http://127.0.0.1:8767",
                    help="物理层地址（默认 http://127.0.0.1:8767）")
    ap.add_argument("--out", required=True, help="输出 JSON 路径")
    ap.add_argument("--timeout", type=float, default=5.0)
    ap.add_argument("--keep-thermal", action="store_true",
                    help="保留 thermal 段（默认剔除：网关没有加热器指令点，"
                         "终端会因此进入恒温并在故障时尝试切热，写不存在的点会打断控制循环）")
    args = ap.parse_args()

    url = args.plant.rstrip("/") + "/plant/capabilities"
    try:
        with urllib.request.urlopen(url, timeout=args.timeout) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except Exception as exc:                       # noqa: BLE001 - 命令行工具
        print(f"读取失败：{url}：{exc}", file=sys.stderr)
        return 1

    required = ("pump", "tank", "valves", "pipes", "efficiency",
                "density_kg_m3")
    missing = [k for k in required if k not in data]
    if missing:
        print(f"物理层返回的 capabilities 缺少必需字段：{missing}", file=sys.stderr)
        return 1
    if not isinstance(data.get("pipes"), list) or not data["pipes"]:
        print("物理层返回的 pipes 为空；网关会退化成无损失的理想管段", file=sys.stderr)
        return 1

    if not args.keep_thermal:
        if data.pop("thermal", None) is not None:
            print("已剔除 thermal：网关没有 thermal.heater.power_setpoint，"
                  "终端一旦进入恒温会在故障时写这个点，导致控制循环停摆。"
                  "接入加热器执行通道后再用 --keep-thermal 重新导出。", file=sys.stderr)

    # 原样保存，不添加任何额外键：网关会把这份内容逐字节转发给终端，
    # 与“改造前终端直连物理层”拿到的对象完全一致。
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.write("\n")

    comps = sum(len(p.get("components") or []) for p in data["pipes"])
    print(f"已导出 {args.out}：{len(data['pipes'])} 段管段 / {comps} 个元件")
    print(f"  plant_id={data.get('plant_id')} version={data.get('version')} "
          f"thermal={'有' if data.get('thermal') else '无'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
