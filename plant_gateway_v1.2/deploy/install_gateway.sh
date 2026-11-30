#!/bin/sh
# ============================================================================
#  plant_gateway 安装脚本（在目标机 root 下执行）
#
#  用法：
#     sh install_gateway.sh [二进制路径] [配置文件路径]
#  默认：
#     二进制   ../build/plant_gateway
#     配置     ./plant-gateway.conf
#
#  安装内容：
#     /opt/plant_gateway/plant_gateway      可执行文件
#     /opt/plant_gateway/gateway.conf       配置（已存在时不覆盖）
#     /etc/systemd/system/plant-gateway.service
#
#  注意：不会自动启动服务，最后一步由你决定是否 systemctl start。
# ============================================================================
set -e

PREFIX=/opt/plant_gateway
HERE=$(cd "$(dirname "$0")" && pwd)

BIN="${1:-$HERE/../build/plant_gateway}"
CONF="${2:-$HERE/plant-gateway.conf}"

if [ "$(id -u)" != "0" ]; then
    echo "错误：请用 root 执行（sudo sh install_gateway.sh）"
    exit 1
fi

if [ ! -f "$BIN" ]; then
    echo "错误：找不到可执行文件 $BIN"
    echo "      请先在源码目录执行 make（目标机原生编译）"
    exit 1
fi

if [ ! -f "$CONF" ]; then
    echo "错误：找不到配置文件 $CONF"
    exit 1
fi

echo "== 1/6 检查依赖库 =="
for lib in libpcie_mcdev.so libbsp_lib.so; do
    if ldconfig -p 2>/dev/null | grep -q "$lib"; then
        echo "   OK  $lib"
    else
        echo "   警告：未找到 $lib，运行时会报缺少共享库"
    fi
done

echo "== 2/6 创建目录 $PREFIX =="
mkdir -p "$PREFIX"
# 阀门保持值文件：首次安装给空文件，避免首次启动无给定却误发 0%
[ -f "$PREFIX/valve_state.conf" ] || : > "$PREFIX/valve_state.conf"

echo "== 2b/6 检查 ZigBee 串口 =="
if ls /dev/ttyS* /dev/ttyUSB* /dev/ttyACM* >/dev/null 2>&1; then
    ls -l /dev/ttyS* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | sed 's/^/   /'
else
    echo "   警告：未发现 /dev/ttyS* /dev/ttyUSB* /dev/ttyACM*"
    echo "   本方案走 RS485A：请确认 RS485 已接好，并在 gateway.conf 的"
    echo "   [zigbee] serial_device 指定正确的 /dev/ttyS* 节点"
fi

echo "== 3/6 安装可执行文件 =="
install -m 0755 "$BIN" "$PREFIX/plant_gateway"
echo "   $PREFIX/plant_gateway"

echo "== 4/6 安装配置 =="
if [ -f "$PREFIX/gateway.conf" ]; then
    install -m 0644 "$CONF" "$PREFIX/gateway.conf.new"
    echo "   已存在 gateway.conf，保留原文件；新配置写到 gateway.conf.new"
    echo "   确认差异后再手工替换：diff -u $PREFIX/gateway.conf $PREFIX/gateway.conf.new"
else
    install -m 0644 "$CONF" "$PREFIX/gateway.conf"
    echo "   $PREFIX/gateway.conf"
fi

# 能力参数标定：终端 ControlModel 用它反算转速↔流量；
# 网关原样转发这块内容，缺失会让终端拿默认值算，闭环静差/误报警
if [ -f "$HERE/capabilities_pump_rig_thermal.json" ]; then
    install -m 0644 "$HERE/capabilities_pump_rig_thermal.json" "$PREFIX/capabilities.json"
    echo "   $PREFIX/capabilities.json（能力参数标定，原样转发）"
else
    echo "   警告：未找到 deploy/capabilities_pump_rig_thermal.json"
    echo "   若 gateway.conf 里配了 [capabilities] capabilities_file，网关将拒绝启动"
fi

# 只标定管段时的窄口径文件（capabilities_file 为空才有意义）
if [ -f "$HERE/pipes_pump_rig_thermal.json" ]; then
    install -m 0644 "$HERE/pipes_pump_rig_thermal.json" "$PREFIX/pipes.json"
    echo "   $PREFIX/pipes.json（管段标定，兜底用）"
fi

# 无 systemd 的板子靠这两个脚本启停；之前漏装它们，导致 /opt 下没有启动入口
echo "== 4b/6 安装启停脚本 =="
for s in start_gateway.sh stop_gateway.sh; do
    if [ -f "$HERE/$s" ]; then
        install -m 0755 "$HERE/$s" "$PREFIX/$s"
        echo "   $PREFIX/$s"
    else
        echo "   警告：未找到 deploy/$s"
    fi
done

echo "== 5/6 安装 systemd 服务 =="
if [ -d /etc/systemd/system ]; then
    install -m 0644 "$HERE/plant-gateway.service" /etc/systemd/system/plant-gateway.service
    systemctl daemon-reload
    systemctl enable plant-gateway.service >/dev/null 2>&1 || true
    echo "   /etc/systemd/system/plant-gateway.service（已设置开机自启）"
else
    echo "   未检测到 systemd，可改用 start_gateway.sh / stop_gateway.sh"
fi

cat <<EOF

安装完成。建议按以下顺序启动与验证：

  1) 先确认 BladeDaemon 已运行（内部 CAN-FD 数据源）
       ps aux | grep -i blade
       ipcs -m | grep 0x00001234

  2) 前台试运行，看日志是否正常（-m 必须与 gateway.conf 的 [backend] mode 一致）：
       $PREFIX/plant_gateway -c $PREFIX/gateway.conf -m real -d
       仿真联调时改成 -m sim，同时把 gateway.conf 的 [backend] mode 改成 sim

  3) 另开终端验证北向接口：
       curl -s http://127.0.0.1:8766/plant/health | head -c 400
       curl -s http://127.0.0.1:8766/plant/frame  | head -c 800
       curl -s http://127.0.0.1:8766/plant/state  | head -c 800

  3b) 验证 ZigBee 四阀（RS485 串口 + 绑定 + 状态）：
       ls -l /dev/ttyS*        # 按 gateway.conf 的 serial_device 核对
       curl -s http://127.0.0.1:8766/plant/health | grep -o '"zigbee[^,]*'
       curl -s http://127.0.0.1:8766/plant/state  | grep -o '"valves".*'

  4) 确认无误后再挂后台：
       有 systemd： systemctl start plant-gateway
                   systemctl status plant-gateway
       无 systemd： $PREFIX/start_gateway.sh            # 用 gateway.conf 的 http_port
                   $PREFIX/start_gateway.sh 8768       # 另起一个实例（如 real 走 8768）
                   $PREFIX/stop_gateway.sh [port]

EOF
