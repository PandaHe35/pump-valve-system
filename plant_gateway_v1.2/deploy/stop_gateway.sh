#!/bin/sh
# ============================================================================
#  无 systemd 环境下的停止脚本
#
#  用法：
#     ./stop_gateway.sh            # 停默认实例（gateway.conf 的 http_port）
#     ./stop_gateway.sh 8768       # 停 -p 8768 起的那个实例
# ============================================================================
PREFIX=/opt/plant_gateway

PORT=${1:-}
if [ -n "$PORT" ]; then
    PIDFILE=$PREFIX/plant_gateway-$PORT.pid
else
    PIDFILE=$PREFIX/plant_gateway.pid
fi

if [ ! -f "$PIDFILE" ]; then
    echo "没有 PID 文件（${PIDFILE}），尝试按进程名停止"
    if [ -n "$PORT" ]; then
        pkill -TERM -f "$PREFIX/plant_gateway .* -p $PORT" && echo "已发送 TERM" || echo "未发现进程"
    else
        pkill -TERM -f "$PREFIX/plant_gateway" && echo "已发送 TERM" || echo "未发现进程"
    fi
    exit 0
fi

PID=$(cat "$PIDFILE")
if kill -0 "$PID" 2>/dev/null; then
    echo "停止 PID=$PID …"
    kill -TERM "$PID"
    n=0
    while kill -0 "$PID" 2>/dev/null && [ $n -lt 50 ]; do
        sleep 0.2
        n=$((n + 1))
    done
    if kill -0 "$PID" 2>/dev/null; then
        echo "优雅退出超时，强制结束"
        kill -9 "$PID"
    fi
    echo "已停止"
else
    echo "进程不存在"
fi
rm -f "$PIDFILE"
