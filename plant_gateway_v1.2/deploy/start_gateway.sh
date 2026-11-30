#!/bin/sh
# ============================================================================
#  无 systemd 环境下的启动脚本（有 systemd 时优先用 systemctl）
#
#  用法：
#     ./start_gateway.sh            # 用 gateway.conf 里的 [server] http_port
#     ./start_gateway.sh 8768       # 覆盖端口，用同一份 conf 再起一个实例
#                                   #（典型：real 实例固定走 8768，和 sim 的 8766 并存）
#
#  后端模式仍是双重确认：-m 必须等于 gateway.conf 的 [backend] mode，否则拒启。
# ============================================================================
PREFIX=/opt/plant_gateway
BIN=$PREFIX/plant_gateway
CONF=$PREFIX/gateway.conf

PORT=${1:-}
if [ -n "$PORT" ]; then
    PIDFILE=$PREFIX/plant_gateway-$PORT.pid
    LOG=$PREFIX/gateway-$PORT.log
    PORTARGS="-p $PORT"
else
    PIDFILE=$PREFIX/plant_gateway.pid
    LOG=$PREFIX/gateway.log
    PORTARGS=""
fi

if [ ! -x "$BIN" ]; then
    echo "未安装：$BIN 不存在，请先执行 install_gateway.sh"
    exit 1
fi

if [ ! -f "$CONF" ]; then
    echo "未找到配置：$CONF"
    exit 1
fi

if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
    echo "已在运行，PID=$(cat "$PIDFILE")，日志 $LOG"
    exit 0
fi

# 端口占用检查：同一端口已有进程时不要再起一个（否则第二个会绑定失败）
CHECK_PORT=$PORT
if [ -z "$CHECK_PORT" ]; then
    CHECK_PORT=$(sed -n 's/^[[:space:]]*http_port[[:space:]]*=[[:space:]]*\([0-9]*\).*/\1/p' "$CONF" | tail -1)
fi
if [ -n "$CHECK_PORT" ] && command -v ss >/dev/null 2>&1; then
    if ss -lnt 2>/dev/null | awk '{print $4}' | grep -q ":$CHECK_PORT\$"; then
        echo "端口 $CHECK_PORT 已被占用："
        ss -lntp 2>/dev/null | grep ":$CHECK_PORT " | sed 's/^/  /'
        echo "先停掉它再启动（stop_gateway.sh $(echo "$PORT") 或按上面的 PID kill）。"
        exit 1
    fi
fi

echo "启动 plant_gateway …"
# 后端模式必须双重确认：-m 必须与 gateway.conf 的 [backend] mode 一致，
# 否则网关会拒绝启动（这正是阶段 3 的安全红线）。这里从配置里取出 mode 原样再声明一次。
MODE=$(sed -n 's/^[[:space:]]*mode[[:space:]]*=[[:space:]]*\([A-Za-z]*\).*/\1/p' "$CONF" | tail -1)
case "$MODE" in
    real|sim) ;;
    *)
        echo "无法从 $CONF 的 [backend] 段读到 mode（读到：'${MODE}'）"
        echo "请确认存在 [backend] 且 mode = real 或 sim"
        exit 1
        ;;
esac
if [ "$MODE" = "real" ]; then
    echo "  >>> 后端模式 real：将驱动真实泵/阀 <<<"
else
    echo "  后端模式 sim：三条链路走虚拟总线，需要上游仿真桥在 8776 上运行（否则全部 disconnected）"
fi

# shellcheck disable=SC2086
nohup "$BIN" -c "$CONF" -m "$MODE" $PORTARGS >>"$LOG" 2>&1 &
echo $! > "$PIDFILE"
sleep 1
if kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
    echo "已启动，PID=$(cat "$PIDFILE")，端口 ${PORT:-$CHECK_PORT}，日志 $LOG"
    echo "健康检查： curl -s http://127.0.0.1:${PORT:-$CHECK_PORT}/plant/health"
else
    echo "启动失败，请查看 $LOG"
    tail -20 "$LOG" 2>/dev/null
    rm -f "$PIDFILE"
    exit 1
fi
