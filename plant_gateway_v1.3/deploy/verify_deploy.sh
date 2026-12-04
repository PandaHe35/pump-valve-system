#!/bin/sh
# ============================================================================
#  verify_deploy.sh —— 部署自检（L1 进程级 + L2 数据级）
#
#  用法（在设备上，root）：
#      sh deploy/verify_deploy.sh                 # 默认检查 127.0.0.1:8766
#      sh deploy/verify_deploy.sh 192.168.10.11 8766
#
#  退出码：0 全部通过；1 有 FAIL；2 前置条件不满足（没装/没起）
#
#  只读：不发任何控制指令，不动泵和阀。
# ============================================================================
set -u

HOST="${1:-127.0.0.1}"
PORT="${2:-8766}"
BASE="http://$HOST:$PORT"
PREFIX=/opt/plant_gateway
BIN="$PREFIX/plant_gateway"
LOG="$PREFIX/gateway.log"

PASS=0
FAIL=0
WARN=0

ok()   { PASS=$((PASS + 1)); printf '  [PASS] %s\n' "$1"; }
bad()  { FAIL=$((FAIL + 1)); printf '  [FAIL] %s\n' "$1"; [ -n "${2:-}" ] && printf '         → %s\n' "$2"; }
warn() { WARN=$((WARN + 1)); printf '  [WARN] %s\n' "$1"; }

need_curl() {
    command -v curl >/dev/null 2>&1 || { echo "缺少 curl，无法自检"; exit 2; }
}

# 取 JSON 字段：get <url> <python 表达式，d 为已解析对象>
fetch() { curl -s --max-time 5 "$1"; }

echo "==============================================================="
echo " plant_gateway 部署自检   $BASE"
echo "==============================================================="

need_curl

# ---------------------------------------------------------------- L1 进程
echo
echo "--- L1 进程与端口 ---"

if [ -x "$BIN" ]; then ok "二进制存在：$BIN"; else bad "二进制不存在：$BIN" "先执行 sh deploy/install_gateway.sh"; fi

if pgrep -f "$BIN" >/dev/null 2>&1; then   # 用完整路径匹配，避免误判
    PID=$(pgrep -f "$BIN" | head -n 1)
    ok "进程在运行（PID=$PID）"
else
    bad "进程未运行" "sh deploy/start_gateway.sh 或前台跑一次看日志"
fi

if curl -s --max-time 3 -o /dev/null "$BASE/plant/health"; then
    ok "HTTP 端口 $PORT 可访问"
else
    bad "HTTP 端口 $PORT 不可访问" "是否已启动？端口是否被改？ss -lntp | grep $PORT"
fi

if [ -f "$LOG" ]; then
    ERRS=$(grep -c '\[ERROR\]' "$LOG" 2>/dev/null || echo 0)
    if [ "$ERRS" -eq 0 ]; then
        ok "日志无 ERROR"
    else
        warn "日志里有 $ERRS 条 ERROR（可能是历史记录）：tail -n 50 $LOG"
    fi
else
    warn "未找到日志文件 $LOG"
fi

# ---------------------------------------------------------------- L2 数据
echo
echo "--- L2 数据面 ---"

HEALTH=$(fetch "$BASE/plant/health")
if [ -n "$HEALTH" ]; then
    echo "$HEALTH" | grep -q '"plc_connected":true' \
        && ok "health.plc_connected = true" \
        || bad "health.plc_connected 不为 true" "BladeDaemon 是否在跑？ipcs -m | grep 0x1234"

    echo "$HEALTH" | grep -q '"error":null' \
        && ok "health.error = null" \
        || warn "health 里仍有 error 字段（看具体内容）"

    echo "$HEALTH" | grep -q '"zigbee_serial_ok":true' \
        && ok "health.zigbee_serial_ok = true" \
        || bad "ZigBee 串口未打开" "ls -l /dev/ttyS*；核对 serial_device（RS485A 对应 tty）与权限"

    VON=$(echo "$HEALTH" | sed -n 's/.*"zigbee_valves_online":\([0-9]*\).*/\1/p')
    if [ "${VON:-0}" -ge 4 ]; then
        ok "四阀均已绑定（zigbee_valves_online=$VON）"
    else
        warn "已绑定阀门数=$VON/4（新装或阀门未上电时正常；下发一次开度后再看）"
    fi
else
    bad "GET /plant/health 无响应"
fi

# 点表：应有 7 个设备（泵组 / 温度组 / 流量计 / 四阀）、若干测点
MAN=$(fetch "$BASE/plant/manifest")
if [ -n "$MAN" ]; then
    if echo "$MAN" | grep -q '"version":"1.0"'; then
        ok "manifest.version = 1.0"
    else
        bad "manifest 缺 version 或不为 1.0"
    fi
    if echo "$MAN" | grep -q 'seawater.pump.speed'; then
        ok "manifest 含 seawater.pump.speed"
    else
        bad "manifest 不含 seawater.pump.speed" "点表可能被改坏"
    fi
    if echo "$MAN" | grep -q 'seawater.flow_meter.value'; then
        ok "manifest 含 seawater.flow_meter.value（v1.3 流量计）"
    else
        bad "manifest 不含 seawater.flow_meter.value" "查 [io] aiw_flow_meter 是否 >= 0"
    fi
else
    bad "GET /plant/manifest 无响应"
fi

# 帧：取两次，比较 sequence 是否前进
F1=$(fetch "$BASE/plant/frame")
sleep 1
F2=$(fetch "$BASE/plant/frame")
if [ -n "$F1" ] && [ -n "$F2" ]; then
    S1=$(echo "$F1" | sed -n 's/.*"sequence":\([0-9]*\).*/\1/p')
    S2=$(echo "$F2" | sed -n 's/.*"sequence":\([0-9]*\).*/\1/p')
    if [ -n "$S1" ] && [ -n "$S2" ] && [ "$S2" -gt "$S1" ]; then
        ok "frame.sequence 在递增（$S1 → $S2）"
    else
        bad "frame.sequence 没有递增（$S1 / $S2）" "采集线程或服务线程卡住了"
    fi

    # v1.3 现场接线的 4 个 IO 点必须 good（油压未接线，故不在其中）
    for pid in seawater.pump_inlet_pressure.value seawater.pump_outlet_pressure.value \
               seawater.flow_meter.value seawater.pump.motor_winding_temperature; do
        Q=$(echo "$F2" | tr '}' '\n' | grep "\"point_id\":\"$pid\"" | sed -n 's/.*"quality":"\([a-z_]*\)".*/\1/p')
        if [ "$Q" = "good" ]; then
            ok "$pid quality=good"
        else
            bad "$pid quality=${Q:-缺失}" "查 aiw_* 通道号、ai_unit_ua、量程配置"
        fi
    done

    # 泵转速与四个阀位：允许暂时不可用，但要能读到点
    for pid in seawater.pump.speed seawater.inlet_valve.position \
               seawater.outlet_valve.position users.flow_valve.position \
               users.pressure_valve.position; do
        echo "$F2" | grep -q "\"point_id\":\"$pid\"" \
            && ok "$pid 在帧里" \
            || bad "$pid 不在帧里" "manifest 与 frame 不一致"
    done
else
    bad "GET /plant/frame 无响应"
fi

# 状态与拓扑
ST=$(fetch "$BASE/plant/state")
if [ -n "$ST" ]; then
    echo "$ST" | grep -q '"devices"' && ok "state 含 devices（HMI 快照可用）" \
        || bad "state 不含 devices" "HMI 设备视图会是空的"
    echo "$ST" | grep -q '"config"' && ok "state 含 config（工程页可用）" \
        || bad "state 不含 config" "HMI 工程页会 KeyError"
else
    bad "GET /plant/state 无响应"
fi

TOP=$(fetch "$BASE/plant/topology")
if [ -n "$TOP" ]; then
    echo "$TOP" | grep -q '"can_pump"' && ok "topology 含 can_pump" || bad "topology 缺 can_pump"
    echo "$TOP" | grep -q '"zigbee"' && ok "topology 含 zigbee" || bad "topology 缺 zigbee"
else
    bad "GET /plant/topology 无响应"
fi

# ---------------------------------------------------------------- 汇总
echo
echo "==============================================================="
printf ' 结果：%d 项通过，%d 项失败，%d 项警告\n' "$PASS" "$FAIL" "$WARN"
echo "==============================================================="

if [ "$FAIL" -gt 0 ]; then
    echo
    echo "未通过项按上面的 → 提示处理；仍不行请看 README 第 12 章故障排查表。"
    exit 1
fi

echo "L1/L2 全部通过。下一步请与上位机同事做 L3 联调："
echo "  1) 对方 GET /plant/manifest 能解析、GET /plant/frame 持续更新"
echo "  2) 对方 POST /plant/commands 回执 accepted=true"
echo "  3) 1~2 秒内 /plant/frame 对应反馈值开始变化"
exit 0
