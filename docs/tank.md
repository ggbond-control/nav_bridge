# TANK HTTP 底盘接入说明

TANK 是四轮巡检车的 HTTP 接入后端（`nav_bridge_tank`）。首期接入运动控制、软件急停、工作状态、电池与断线恢复；不发布 IMU、里程计、关节或虚构的充电状态。

## 构建与启动

依赖：ROS 2、`libcurl`、`JsonCpp`、`pkg-config`（Ubuntu 可安装 `libcurl4-openssl-dev libjsoncpp-dev pkg-config`）。

```bash
colcon build --packages-up-to nav_bridge_tank nav_bridge
source install/setup.bash
ros2 launch nav_bridge nav_bridge.launch.py robot_type:=tank
```

- 默认地址为 `49.235.44.225:10050`，部署前请在 `nav_bridge_tank/config/tank_params.yaml` 中修改实际地址或通过 `params_file` 传入自定义 YAML。
- 所有参数均为只读（启动时读取，修改后重启生效）。
- 仅诊断真实设备且禁止任何速度输出时，可使用 `nav_bridge_tank/config/tank_readonly_params.yaml`（`enable_motion_output:=false`）。

## 关键参数（`tank_params.yaml`）

| 参数 | 默认值 | 含义 |
|---|---|---|
| `host_ip` / `host_port` | `49.235.44.225` / `10050` | HTTP 主机与端口 |
| `connect_timeout_ms` / `http_timeout_ms` | `500` / `3000` | TCP 连接超时 / 常规请求总超时 |
| `move_timeout_ms` / `reconnect_interval_ms` | `1000` / `2000` | 单次运动请求超时 / 断线重连间隔 |
| `cmd_vel_rate_hz` / `cmd_vel_timeout_ms` | `10.0` / `500` | 速度发送频率（3..100 Hz）/ 输入超时归零 |
| `max_linear_speed` / `max_angular_speed` | `1.2` / `1.0` | 线速度上限（m/s，≤ 1.2）/ 角速度上限（rad/s） |
| `state_poll_interval_ms` / `battery_poll_interval_ms` | `1000` / `3000` | 状态与急停轮询 / 电量轮询间隔 |
| `raw_vel_poll_rate_hz` / `raw_vel_timeout_ms` | `10.0` / `500` | 底盘原始速度轮询频率 / 单次超时 |
| `telemetry_timeout_ms` / `state_publish_rate_hz` | `10000` / `10.0` | 状态失效判定时间 / ROS 发布频率 |
| `startup_acquire_control` | `true` | 启动确认 Idle 且未急停时开始发零速 |
| `enable_motion_output` | `true` | `false` 时完全只读，不发任何控制或速度请求 |

## 控制与服务

- `/cmd_vel` 使用 ROS 标准坐标：前进 `x` 为正、左转 `z` 为正，映射为 `linearSpeed=vx`、`angularSpeed=vyaw`（忽略 `vy`），直接透传角速度符号；拒绝 NaN/Inf，仅缓存最新指令。
- 运动指令通过 HTTP `/robot/cmd/move` 发送（协议要求 ≥ 3 Hz）；连续运动失败达 `move_failure_limit`（默认 3）或超时 `move_failure_timeout_ms`（默认 2000 ms）判定运动链路断开。

| 服务 | 类型 | 行为 |
|---|---|---|
| `~/ready` / `~/stand` | `std_srvs/srv/Trigger` | 切换并确认 Idle，若软件急停开启则解除并确认，发送零速度 |
| `~/lie` | `std_srvs/srv/Trigger` | 本地禁止运动并发送零速度；需再次 `ready/stand` 恢复 |
| `~/soft_estop` | `std_srvs/srv/Trigger` | 本地禁止运动，发送 `brake=true` 并查询确认 |
| `~/release_control` | `std_srvs/srv/Trigger` | 本地禁止运动、清空指令、发零速度并停止周期发送 |
| `~/set_gait` / `~/set_speed` / `~/set_body_height` / `~/charge_command` | `rcl_interfaces/srv/SetParameters` | 返回不支持 |

> 注意：`Idle` 仅表示模块状态，`control_owned`（`bridge_output_enabled`）仅表示本桥允许发送，底盘不提供独占租约或控制权仲裁。断线重连后不会自动恢复运动输出，需显式调用 `ready/stand`。

## 状态反馈

- `/robot_basic_state`：`0 UNKNOWN`、`3 STANDING`、`4 MOVING`、`5 LOCKED`、`6 ESTOP`（`STANDING`/`MOVING` 按已应答指令分类）。
- `/robot_gait_state`：恒 `0`（Idle 模式）。
- `/battery/level`：0..100 有效电量，失败时不发布伪造值。
- `/raw_vel`（`geometry_msgs/msg/Twist`）：来自 `/robot/sensor_data/raw_velocity`（只读模式下照常查询），缺失或无效时不发布。
- `~/backend_status`：JSON 诊断，包含连接、本地许可、设备模式、急停状态、`actual_move_rate_hz`、各通道最近耗时与错误等。
- `/robot_fault`：HTTP 失败、业务拒绝或无效反馈说明。

## 实机测试记录（2026-10-27）

- **实机速度参考**：前进最大 `1.2 m/s`、后退最大 `0.6 m/s`、转弯最大 `0.6 rad/s`（当前驱动使用对称 `max_linear_speed` 与 `max_angular_speed`，尚未区分前后限幅）。
- **云台只读测试**：`/robot/sensor_data/ptz_state` 返回 `successed=false, errorCode=103, msg="not recived msg"`，暂未确认云台反馈接入与控制单位。

## 自动验证

```bash
colcon test --packages-select nav_bridge --ctest-args -R tank_protocol_integration --output-on-failure
colcon test-result --verbose
```

集成测试使用本机回环模拟 HTTP 设备与独立 ROS domain；实机仍需确认实际最大角速度、链路频率与制动距离。
