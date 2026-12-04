#!/bin/sh
# ============================================================================
#  plant_gateway 卸载脚本
#    sh uninstall_gateway.sh           仅停止并移除服务与二进制，保留配置和日志
#    sh uninstall_gateway.sh --purge   连配置和日志一起删除
# ============================================================================
set -e

PREFIX=/opt/plant_gateway

if [ "$(id -u)" != "0" ]; then
    echo "错误：请用 root 执行"
    exit 1
fi

echo "== 1/3 停止服务 =="
if command -v systemctl >/dev/null 2>&1; then
    systemctl stop plant-gateway.service 2>/dev/null || true
    systemctl disable plant-gateway.service 2>/dev/null || true
    rm -f /etc/systemd/system/plant-gateway.service
    systemctl daemon-reload
    echo "   服务已停止并禁用"
else
    sh "$(dirname "$0")/stop_gateway.sh" 2>/dev/null || true
fi

echo "== 2/3 备份配置 =="
if [ -f "$PREFIX/gateway.conf" ]; then
    cp -f "$PREFIX/gateway.conf" "$PREFIX/gateway.conf.bak.$(date +%Y%m%d%H%M%S)"
    echo "   配置已备份"
fi

echo "== 3/3 移除文件 =="
rm -f "$PREFIX/plant_gateway"
if [ "$1" = "--purge" ]; then
    rm -rf "$PREFIX"
    echo "   已删除 $PREFIX（含配置和日志）"
else
    echo "   已删除二进制；配置与日志保留在 $PREFIX"
fi

echo "卸载完成。BladeDaemon 未受影响。"
