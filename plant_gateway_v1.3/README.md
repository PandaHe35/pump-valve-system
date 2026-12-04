# 海水泵阀系统 边缘终端通讯网关（plant_gateway）v1.3

> 版本 1.3.0 ｜ 目标机：RK3588 / Linux 5.10 PREEMPT_RT / aarch64
> v1.1 的变化：**泵仍走经典 CAN，四阀由 CAN 改为 190905 工程的 ZigBee 协议**。
> 北向 HTTP/JSON 的点 ID、字段、指令语义与 v1.0 完全兼容，终端业务代码无需修改。
> v1.2 的变化：**合入 PT100 两路扩展**（水罐出口温度 `AIW17`、热源表面温度 `AIW18`），
> 并把 PT100 换算抽成统一的 `pt100_to_eng()`（增加超限判据）。北向接口**向后兼容**：
> 新增点默认 `-1` 不接线，不进 manifest；配置通道后才出现在点表里。
> v1.3 的变化：**接入 AI4 流量计**（4~20 mA ↔ 0~500 m³/h，`Q = 31.25×(I−4)`），
> 新增 `seawater.flow_meter.value` 实测点，`seawater.flow.value` **优先取实测**、断线时退回泵曲线反算；
> 同时按本机实际接线重排 AI 通道（AI1 进口压力 / AI2 出口压力 / AI4 流量计，油压未接线置 `-1`），
> 配置校验新增“同一路 AIW 不得被两个测点占用”。北向点 ID 与指令语义不变，终端无需改代码。

---

## 1. 三条链路

| 链路 | 物理层 | 谁在管 | 本网关怎么访问 |
|---|---|---|---|
| 内部 IO 总线 | CAN-FD 1 M/2 M，`/dev/pcie_canfd*` | **BladeDaemon** | 只读写共享内存（`shm 0x1234` / `sem 0x5678`） |
| 泵（变频器） | 经典 CAN 500 kbps，`/dev/pcie_can0` | 本网关 | `CANM*`（`libpcie_mcdev`），ID `0x1804xxxx/0x1004xxxx` |
| 四阀 | **ZigBee 2.4 GHz 透传**，ZLG **ZBCOM-300IE**（内置 AW5161P2），RS485 115200 | 本网关 | 终端 RS485A（`/dev/ttyS*`，1=A/2=B/3=GND）↔ ZBCOM-300IE，190905 的 `55 AA` 帧 |

内部 IO 仍然是：**PT100、4~20 mA（进口压力/出口压力/流量计）、DI（轴承磨损）**，
由共享内存读取并换算。v1.3 按本机实际接线：AI1=进口压力、AI2=出口压力、AI4=流量计，
电机油压未接线（`aiw_oil_pressure = -1`，该点不进 manifest）。

---

## 2. 架构

![plant_gateway v1.3 架构图](docs/整体架构.png)

> 三条链路的字节级细节（帧布局、时序、超时、状态位）见
> [`docs/南向协议接口_v1.3.md`](docs/南向协议接口_v1.3.md)。

线程模型：

| 线程 | 周期 | 职责 |
|---|---|---|
| `main` | 5 s | 状态日志、等待退出信号 |
| `http` | 事件驱动 | 监听 + 每连接一个 detach 线程（上限 32） |
| `io_thread` | 100 ms | 读共享内存 → 换算 → 写模型 |
| `svc_thread` | 50 ms | 变频器/四阀状态机，1 s 做一次总线诊断 |
| `rx_thread × N` | 阻塞 | 每个 CAN 通道一个接收线程 |
| ZigBee RX | poll 100 ms | 串口收帧、重同步、串口断开重连 |

---

## 3. 目录结构

```
plant_gateway_v1.3/
├── Makefile                     构建（目标机原生或交叉）
├── README.md                    本文件
├── inc/
│   ├── gw_common.h              时间/日志/质量码/小端读写
│   ├── gw_json.h                极简 JSON 写入器
│   ├── gw_config.h              配置结构（含 [zigbee]）
│   ├── gw_model.h               点表模型、指令点、系统状态
│   ├── gw_io.h                  内部 CAN-FD 采集
│   ├── gw_can.h                 经典 CAN 通道层（v1.1 只跑泵）
│   ├── gw_vfd.h                 变频器协议
│   ├── gw_valve.h               四阀 ZigBee 业务
│   ├── gw_zb_proto.h            190905 帧编解码（纯逻辑）
│   ├── gw_zigbee.h              串口 + 模块配置 + 接收线程
│   ├── gw_caps.h                能力参数标定（capabilities_file）
│   ├── gw_pipes.h               管段解析（pipes_file）
│   ├── gw_simbus.h              虚拟总线：sim 后端行协议
│   ├── gw_http.h / gw_api.h     北向 HTTP
│   ├── shared_memory.h          【厂商】共享内存结构
│   ├── error_codes.h            【厂商】
│   ├── global.h                 【厂商】模块类型枚举
│   └── ietCanLib.h              【厂商】CANM* 接口
├── src/
│   ├── main.c                   装配与线程编排
│   ├── gw_util.c                时间/日志/枚举名
│   ├── gw_json.c                JSON 写入器
│   ├── gw_config.c              配置文件解析
│   ├── gw_model.c               点表/质量码/指令幂等
│   ├── gw_io.c                  共享内存采集与 4~20 mA 换算
│   ├── gw_can.c                 CAN 通道：初始化/收线程/发送/恢复
│   ├── gw_vfd.c                 变频器状态机
│   ├── gw_valve.c               四阀 ZigBee 状态机
│   ├── gw_zb_proto.c            帧格式与 CRC-16/MODBUS
│   ├── gw_zigbee.c              串口、AB BC CD 模块配置、收线程
│   ├── gw_caps.c                标定文件：读取/校验/原样转发
│   ├── gw_pipes.c               管段解析（state.pipe_segments）
│   ├── gw_simbus.c              虚拟总线：CAN/ZigBee/AIW 行协议
│   ├── gw_http.c                HTTP 服务
│   ├── gw_api.c                 路由与请求体解析
│   ├── start_aarch64.S          仅 NOCTR=1 时的 _start 兜底（普通工具链不用）
│   └── shared_memory.c          【厂商·已打补丁】SHM_CLIENT_MODE 客户端版
├── tools/
│   ├── plant_api.py             可复用的 PlantClient 类
│   ├── plant_client.py          上位机命令行示例（标准库）
│   ├── zigbee_probe.py          ZigBee/四阀联调工具（pyserial）
│   ├── zbcom_300ie_cfg.py       ZBCOM-300IE 配置工具
│   ├── export_capabilities.py   从物理层导出 capabilities 标定文件
│   ├── requirements.txt         pyserial
│   └── can_monitor.c            泵 CAN 只读监视
├── docs/
│   ├── 北向接口与点表_v1.3.md   接口契约、点表、帧/健康/状态视图
│   ├── 南向协议接口_v1.3.md     共享内存、泵 CAN、四阀 ZigBee 字节级约定
│   └── 整体架构.png              第 2 节架构图（PNG）
├── deploy/
│   ├── plant-gateway.conf       配置样例（含 [zigbee]/[backend]/[capabilities]）
│   ├── capabilities_pump_rig_thermal.json  capabilities 导出（整份透传）
│   ├── pipes_pump_rig_thermal.json         仅管段的兜底标定
│   ├── plant-gateway.service    systemd 单元
│   ├── install_gateway.sh       安装
│   ├── start_gateway.sh / stop_gateway.sh  多实例启停（支持 [port]）
│   └── ...
```

---

## 4. 编译

### 4.1 目标机原生编译（推荐）

```bash
make clean && make                  # 生成 build/plant_gateway
make install-tool                   # 可选：build/can_monitor
```

### 4.2 交叉编译

```bash
make CROSS=aarch64-linux-gnu-
```

### 4.3 目标机 `crt1.o` 残缺时的兜底（`NOCTR=1`）

部分 Buildroot 镜像在裁剪时把 `/usr/lib/crt1.o` 的**符号表**也 strip 掉了，
链接会出现：

```text
ld: error in .../lib64/crt1.o(.eh_frame); no .eh_frame_hdr table will be created
ld: warning: cannot find entry symbol _start; defaulting to 0000000000402040
```

危险之处在于**它仍然会生成一个“看起来正常”的二进制**：入口点是链接器猜的，
`main` 返回后不会 `exit()`，而是跳回开头反复执行。实测现象：

- `int main(void){return 0;}` 也跑不完，`timeout 2` 被杀（exit 124）；
- 网关卡住时屏幕疯狂刷、`/tmp` 里输出文件长到几百 MB；
- `-v` / `-t` 之类的参数**完全不生效**（`argc/argv` 是垃圾值，`getopt` 解析不到）。

判别方法（30 秒）：

```bash
gcc -print-file-name=crt1.o          # 看链接器用哪个
readelf -s "$(gcc -print-file-name=crt1.o)" | grep -w _start
# 没有输出 = crt1.o 的符号表被剥了，必须用下面的兜底
printf 'int main(void){return 0;}\n' > /tmp/h.c
gcc /tmp/h.c -o /tmp/h && timeout 2 /tmp/h; echo "exit=$?"   # 124 即中招
```

兜底编译：

```bash
make clean && make NOCTR=1           # 启用 src/start_aarch64.S，-nostartfiles
./build/plant_gateway -v             # 应只打印一行版本号后正常退出
```

代价：`.init_array` 里的构造函数不再自动执行。本工程无 C++ 全局对象、
无 `__attribute__((constructor))`，不依赖该机制；日后若引入此类依赖，
必须换正常工具链或在 `src/start_aarch64.S` 里显式调用 `__libc_csu_init`。

> 这属于**工具链问题**，与本工程代码无关。正常工具链请勿加 `NOCTR=1`。

---

## 5. 部署

```bash
# 1) 拷工程到设备并编译
make

# 2) 安装（会创建 /opt/plant_gateway/valve_state.conf）
sudo sh deploy/install_gateway.sh build/plant_gateway deploy/plant-gateway.conf

# 3) 确认 RS485 串口节点（按 gateway.conf 的 serial_device）
ls -l /dev/ttyS*

# 4) 前台试跑
/opt/plant_gateway/plant_gateway -c /opt/plant_gateway/gateway.conf -d

# 5) 验证
curl -s http://127.0.0.1:8766/plant/health
curl -s http://127.0.0.1:8766/plant/frame
python3 tools/plant_client.py watch 1
```

**前置条件**：BladeDaemon 已运行；ZBCOM-300IE 已接终端 RS485A（24 V 供电，天线在
金属柜外）；原泵控板已断电/其 ZigBee 已停用（新模块占用 `0x2001`）。
接线：终端 RS485A 针 1/2/3 → ZBCOM 的 `485+/485−/GND`，屏蔽层只在终端侧接地。

---

## 5.1 后端模式双重确认（v1.2）

网关的南向后端（三条链路指向哪里）由**两个来源共同决定**，缺一或冲突都拒绝启动：

| 来源 | 写法 |
|---|---|
| 配置文件 | `[backend] mode = real` / `sim` |
| 启动参数 | `-m real` / `-m sim`（或环境变量 `GW_BACKEND_MODE`） |

```bash
# 实机
/opt/plant_gateway/plant_gateway -c /opt/plant_gateway/gateway.conf -m real

# 仿真：复制一份配置、把 [backend] mode 改成 sim，再用 -m sim 启动
#（三条链路走虚拟总线，不驱动真实设备，需上游仿真桥在 sim_host:sim_port 应答）
cp /opt/plant_gateway/gateway.conf /opt/plant_gateway/gateway-sim.conf
sed -i 's/^mode = real/mode = sim/' /opt/plant_gateway/gateway-sim.conf
/opt/plant_gateway/plant_gateway -c /opt/plant_gateway/gateway-sim.conf -m sim
```

- 缺 `-m` → 拒绝启动并提示；
- `-m` 与配置不一致 → 拒绝启动并打印两边取值；
- 启动横幅与 `/plant/health` 的 `backend_mode` 都会标明当前模式；
- systemd 单元里写死了 `-m real`，切仿真时必须同时改单元文件和配置文件——
  这正是“双重确认”的目的：单改一处不会悄悄生效。

`-t`（只做配置检查）不拦截，但会打印告警。

---

## 6. 配置

默认 `/opt/plant_gateway/gateway.conf`，完整样例见 `deploy/plant-gateway.conf`。
关键项（v1.3 现状）：

| 键 | 含义 | 默认 |
|---|---|---|
| `[zigbee] enable` | 四阀 ZigBee 总开关 | `1` |
| `serial_device` | RS485 对应的 tty 节点 | `/dev/ttyS3`（按现场改） |
| `baud` | 模块串口速率 | `115200` |
| `channel` / `pan_id` | 190905 网络参数 | `0x19` / `0x1000` |
| `local_addr` | 网关在 ZigBee 网内的地址 | `0x2001` |
| `dst_addr` / `send_mode` | 模块目标地址/广播 | `0x2010` / `1` |
| `dev_mode` | 0=终端 1=路由 | `0` |
| `configure_on_start` | 网关是否改写模块配置：ZBCOM-300IE 必须 `0`（只读校验）；仅裸 ZM 模块用 `1` | `0` |
| `poll_ms` / `slot_ms` | 每阀轮询周期 / 相邻帧间隔 | `500` / `125` |
| `status_timeout_ms` | 状态帧超时 | `3000` |
| `valve_addrs` | 四阀短地址 | `0x2010,0x2020,0x2030,0x2040` |
| `valve_ids` | 四阀应用层 ID | `0x10,0x20,0x30,0x40` |
| `valve_state_file` | 最近给定持久化文件 | `/opt/plant_gateway/valve_state.conf` |
| `[can] ch_pump` | 泵所在 CAN 通道 | `0` |
| `[internal] liveness_enable` | 是否检查 BladeDaemon 进程存活（v1.3 修正） | `1` |
| `[internal] liveness_timeout_s` | 进程消失多久判内总失联（秒） | `5` |
| `[internal] data_timeout_s` | AIW 多久无变化判数据停更（秒，进程名不匹配时的兜底） | `30` |
| `[internal] daemon_proc_name` | BladeDaemon 进程名；空 = 跳过进程检查 | `ecu_daemon` |
| `[can] speed_deadband_rpm` | 转速死区；一档 = `rpm_per_hz`（60 rpm），应取 `半档+1` | `31` |
| `[io] aiw_oil_pressure` | 电机油压 AIW 通道号（v1.3 本机未接线） | `-1` |
| `[io] aiw_inlet_pressure` / `aiw_outlet_pressure` | 进口/出口压力 AIW 通道号（v1.3 起 AI1/AI2） | `0` / `1` |
| `[io] aiw_flow_meter` | 流量计 4~20 mA 通道号（v1.3 新增，AI4） | `3`（`-1` = 未接线） |
| `[io] flow_min` / `flow_max` | 流量计量程（m³/h @4 mA / @20 mA，v1.3 新增） | `0` / `500` |
| `[io] flow_filter` | 流量滤波方式：`none` / `median` / `ema` / `median_ema`（v1.3 增补） | `median_ema` |
| `[io] flow_filter_window` | 中值窗口点数（3 或 5） | `3` |
| `[io] flow_filter_tau_ms` | EMA 时间常数（ms，0 = 关闭），滞后 ≈ τ | `300` |
| `[io] flow_zero_deadband` | 近零死区：`|Q| ≤` 该值归零（m³/h，0 = 关闭） | `1.0` |
| `[io] aiw_winding_temp` | 电机绕组 PT100 通道号 | `16` |
| `[io] aiw_tank_temp` | 水罐温度 PT100 通道号 | `-1`（未接线） |
| `[io] aiw_tank_outlet_temp` | 水罐出口 PT100 通道号（v1.2 新增） | `-1`（未接线，示例 `17`） |
| `[io] aiw_heater_surface_temp` | 热源表面 PT100 通道号（v1.2 新增） | `-1`（未接线，示例 `18`） |
| `[backend] mode` | 南向后端：real / sim（须与 `-m` 一致） | `real` |
| `[backend] sim_host/sim_port` | 仿真桥地址（仅 sim） | `127.0.0.1:8776` |
| `[capabilities] capabilities_file` | 整份能力参数标定（物理层 `/plant/capabilities` 的导出）；网关**原样转发**，配了就必须能读 | 空 = 网关自拼 |
| `[capabilities] pipes_file` | 只标定管段时的窄口径入口（`capabilities_file` 为空才有意义） | 空 = 内置理想管段 |

> `capabilities_file` 由 `tools/export_capabilities.py` 生成。默认**剔除 `thermal`**：
> 网关没有加热器指令点，终端若看到 thermal 会进入恒温并在故障时尝试切热，
> 写一个不存在的点会抛异常并打断终端的采集/控制循环。接入加热器通道后加 `--keep-thermal`。

`[can]` 段不再有 `ch_valves`；四阀通道全部由 `[zigbee]` 管。

---

## 7. 北向接口

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/plant/manifest` | 设备、测点、指令点表（严格 9/5 字段） |
| GET | `/plant/capabilities` | 泵/阀能力参数 |
| GET | `/plant/frame` | 最新测量快照，含 `quality` / `sampled_at_s` |
| POST | `/plant/commands` | 下发绝对给定，幂等 |
| GET | `/plant/health` | 链路健康、ZigBee 统计、命令计数 |
| GET | `/plant/state` | 设备内部状态（含 `zigbee` / `valves` 详情） |
| GET | `/plant/topology` | 通道映射（泵 CAN + 四阀 ZigBee） |
| POST | `/plant/heartbeat` | 终端存活心跳（可选） |
| POST | `/plant/control` | HMI 仿真时钟盘；实机恒返回 `applied=false` |
| POST | `/plant/config` | 工程页参数写入；运行期不可改，返回当前值 |

指令示例：

```bash
# 泵转速
curl -s -X POST http://127.0.0.1:8766/plant/commands \
  -H 'Content-Type: application/json' \
  -d '{"point_id":"seawater.pump.speed_setpoint","value":2320,"unit":"r/min","command_id":"edge-000001"}'

# 进口阀开度
curl -s -X POST http://127.0.0.1:8766/plant/commands \
  -H 'Content-Type: application/json' \
  -d '{"point_id":"seawater.inlet_valve.position_setpoint","value":35,"unit":"%","command_id":"edge-000002"}'
```

错误码：`400` 字段缺失、`404` 未知点、`409` 同 ID 不同内容、`422` 单位不符或超范围。
**不静默限幅**：超范围直接拒绝。

完整点表、各端点字段与 `state` 视图见 [`docs/北向接口与点表_v1.3.md`](docs/北向接口与点表_v1.3.md)；
南向字节级协议见 [`docs/南向协议接口_v1.3.md`](docs/南向协议接口_v1.3.md)。

---

## 8. 点位与通道映射

| 物理量 | 点 ID | 单位 | 来源 |
|---|---|---|---|
| 电机绕组温度 | `seawater.pump.motor_winding_temperature` | ℃ | PT100 / `AIW16` |
| 水罐出口温度 | `seawater.tank_outlet_temperature.value` | ℃ | PT100 / `aiw_tank_outlet_temp`（v1.2，默认未接线） |
| 热源表面温度 | `seawater.surface_temperature.value` | ℃ | PT100 / `aiw_heater_surface_temp`（v1.2，默认未接线） |
| 电机油压 | `seawater.pump.oil_pressure.value` | MPa | AI 4~20 mA / `aiw_oil_pressure=-1`（v1.3 本机未接线，不进点表） |
| 泵进口压力 | `seawater.pump_inlet_pressure.value` | MPa | AI 4~20 mA / `AIW0`（AI1，101/102） |
| 泵出口压力 | `seawater.pump_outlet_pressure.value` | MPa | AI 4~20 mA / `AIW1`（AI2，103/104） |
| 流量计实测流量 | `seawater.flow_meter.value` | m³/h | AI 4~20 mA / `AIW3`（AI4，107/108，v1.3 新增） |
| 轴承磨损 | `seawater.pump.bearing_wear` | bool | DI / `I0.0` |
| 泵转速/电压/电流/功率 | `seawater.pump.*` | r/min、V、A、kW | 变频器 `0x10040100` |
| 进口阀开度 | `seawater.inlet_valve.position` | % | ZigBee `0x00010100` |
| 出口阀开度 | `seawater.outlet_valve.position` | % | ZigBee `0x00010100` |
| 流量阀开度 | `users.flow_valve.position` | % | ZigBee `0x00010100` |
| 压力阀开度 | `users.pressure_valve.position` | % | ZigBee `0x00010100` |
| 流量阀压差 | `users.flow_valve.differential_pressure` | kPa | 状态帧 AI1−AI2 |
| 压力阀压差 | `users.pressure_valve.differential_pressure` | kPa | 状态帧 AI1−AI2 |
| 泵总流量 | `seawater.flow.value` | m³/h | 有流量计实测时取实测，否则泵曲线反算 |

> 压力量程：v1.1 默认沿用 v1.0 的进口 `-0.1~0.3 MPa`、出口 `0~0.6 MPa`。
> 若现场按 190905 的 211103 版统一为 `0~0.6 MPa`，只改 `gateway.conf` 的
> `inlet_p_min/inlet_p_max`，不要改代码。
>
> 流量滤波（v1.3 增补）：`seawater.flow_meter.value` 默认做
> **中值(3 点) → EMA(τ=300 ms) → 零死区(1 m³/h)**，参数为 `[io] flow_filter*`；
> 断线/超量程仍按瞬时值判断，判无效时清空滤波状态。详见南向文档 §1.9。

---

## 9. 协议实现要点

> 字节级细节（帧布局、状态机时序、超时、状态位、模块配置偏移）见
> [`docs/南向协议接口_v1.3.md`](docs/南向协议接口_v1.3.md)，本节只给概要。

### 9.1 变频器（can0）

保持 v1.0：`0x18040000 SET` / `0x10040000 SETREQ` / `0x18040200 START` /
`0x18040201 STOP` / `0x18040100/101 ADD/DEC` / `0x10040100 DATA` / `0x10040500 FAULT`。
网关只给绝对转速，启停顺序与保护仍由现场 PLC/变频器负责。

### 9.2 四阀 ZigBee（v1.1 新增）

模块：**ZLG ZBCOM-300IE**（成品 RS485 透传猫，内置 AW5161P2，与 190905 泵控板
同源）。终端 RS485A 直接接它的 `485+/485−/GND`，24 V 供电，天线必须伸到金属柜外。

配置方式：**`AB BC CD` 那套只对裸 ZM5161P2-2 有效**，ZBCOM 会把它当业务数据发到空中，
所以 `[zigbee] configure_on_start` 必须为 **0**（网关只读校验，不改写模块）。
信道/目标/RSSI 用 `tools/zbcom_300ie_cfg.py` 改，PAN 与本机地址用 ZLG WirelessCfg 设。

应用帧：

```
55 AA | ID(4 LE) | Device(2 LE) | Timestamp(8 LE) | Len(1) | Data | CRC16(2 LE)
```

| 报文 | ID | Device | Data |
|---|---|---|---|
| 连接 | `0x08010FFF` | 1（主站） | 阀门 ID |
| 控制 | `0x08010100` | 阀门 ID | `{0,0, 开度×10(i16), 阀门ID(i16)}` |
| 状态 | `0x00010100` | 阀门 ID | `{状态(u16), 开度×10(i16), AI1(i16), AI2(i16)}` |

- CRC-16/MODBUS（初值 `0xFFFF`、多项式 `0xA001`），低字节先发；
- 阀门只在下发控制帧后回状态帧，网关按 `slot_ms` 轮询四阀；
- 四阀共用广播信道，`Device` 字段用于区分；
- **首次上电若从未给定，不会用 0% 去读状态**（会关阀）。网关把最近一次给定写入
  `valve_state_file`，重启后用该值保持；没有历史值时等待上位机下发。

---

## 10. 质量码与超时

| quality | 触发条件 | value |
|---|---|---|
| `good` | 正常 | 数值 |
| `invalid` | 4~20 mA 断线、PT100 无信号 | `null` |
| `out_of_range` | 电流 >21 mA、温度超限、阀门自报故障 | 保留换算值 |
| `stale` | 超过 `stale_after_s` 未更新 | 保留最后值 |
| `disconnected` | CAN 数据超时、ZigBee 状态超时、共享内存不可用 | `null` |

默认超时：变频器 DATA `1500 ms`；阀门状态 `3000 ms`；ZigBee 串口 2 s 重连。

---

## 11. 现场联调顺序

1. **泵 CAN**：`./can_monitor -c 0 -b 500 -t 30`，应看到 `0x10040100` / `0x10040500`。
2. **IO**：起网关，`/plant/frame` 看进口/出口压力、**流量计**、绕组、轴承是否 `good`；
   对不上改 `gateway.conf` 的 `aiw_*` 与量程。流量计校验点：**6.61 mA ≈ 81.6 m³/h**
   （`Q = 31.25×(I−4)`），零流量应为 4.00 mA。
3. **ZigBee 链路**：`python3 tools/zbcom_300ie_cfg.py --port /dev/ttyS3 info`，
   确认 `Chan=0x19`、目标 `0x2010`、广播；PAN/本机地址用 WirelessCfg 读回核对
   （`PAN=0x1000 My=0x2001`）。tty 按现场 `serial_device` 改。
4. **四阀绑定**：`python3 tools/zigbee_probe.py --port /dev/ttyS3 bind --seconds 5`，
   应看到 4 条连接应答。
5. **单阀动作**：`zigbee_probe.py set inlet 35 --seconds 5`，确认方向、限位、反馈。
6. **网关联调**：`/plant/state` 看 `zigbee.valves[].bound=true`；
   `plant_client.py valve inlet 35` 后观察 `frame` 的开度变化。
7. **断链试验**：断开 RS485 / 断电阀，`frame` 对应点变 `disconnected`；恢复后自动重连。

---

## 12. 故障排查

| 现象 | 检查点 |
|---|---|
| 启动即退出 | 端口占用、配置校验失败（看日志 `-d`） |
| IO 全部 `disconnected` | BladeDaemon 是否运行、`ipcs -m` 是否有 0x1234 |
| 泵 CAN 无数据 | 波特率、120 Ω 终端、`can_monitor` 先验 |
| ZigBee 串口打不开 | `/dev/ttyS*` 是否存在、`serial_device` 是否写对、RS485 A/B 是否接反、ZBCOM 是否上电（POWER 灯） |
| 启动时 `[WARN] ZigBee 模块配置：读取失败` | ZBCOM 不响应 `AB BC CD`，属正常；确认 `configure_on_start = 0` 即可，链路是否通看 `zigbee_tx` 是否增长 |
| 四阀全部无状态 | 原泵板 ZigBee 是否仍占用 0x2001；信道/PAN 是否一致；是否收到连接应答 |
| 某阀无状态 | `valve_addrs`/`valve_ids` 是否匹配；该阀是否上电；广播距离/天线 |
| `zigbee_crc_err` 持续增长 | 波特率不对、A/B 接反、线太长/干扰、终端电阻未加 |
| 指令 422 | 单位必须完全一致（`r/min`、`%`）、值在范围内 |

---

## 13. 安全约定

- 本网关**不是**安全仪表系统：急停、超压、最小流量、电机过载必须由 PLC/硬接线/本地控制柜完成。
- 网关退出时**不主动停机**（保持最后给定）。
- `speed_setpoint=0` 视为停机属于“方案 B”，需安全评审后启用（`zero_means_stop`）。
- **首次上电、无历史给定时，网关不会主动给阀门任何开度**；需要上位机先下发。
- 原泵控制板的 ZigBee 模块必须停用，避免 0x2001 地址冲突。

---

## 14. 现场待确认项

1. PT100 的 AIW 序号与模块地址（AI 16 路是否从 `AIW0` 起、PT100 是否从 `AIW16` 起）；
   AI 侧 v1.3 已按航插定义固定为 AI1/AI2/AI4 → `AIW0/AIW1/AIW3`；
2. 进口压力量程最终按 `-0.1~0.3` 还是 `0~0.6 MPa`；
3. RS485A 对应的实际 tty 节点（`/dev/ttyS*`）与 7 芯针脚定义；
4. 四阀 ZigBee 地址/ID 是否仍为 `0x2010/0x2020/0x2030/0x2040` 与 `0x10/0x20/0x30/0x40`；
5. 阀门状态帧的 `Vo_req` 是否就是实际阀位（190905 把它当反馈用）；
6. 泵 `SET` 的启动转速/启动时间是否与现场变频器参数一致。


