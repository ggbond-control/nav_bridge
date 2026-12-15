# Nav Bridge

ROS 2 多平台机器人导航桥接框架：由通用节点 `nav_bridge_core` 通过 `pluginlib` 按 `robot_type` 动态加载各型号后端插件，将标准 `/cmd_vel` 与动作服务桥接到底层协议，并统一发布机器人状态、传感器与诊断话题。

## 支持型号

| `robot_type` | 插件包 | 通信方式 | 特殊依赖 | 详细文档 |
|---|---|---|---|---|
| `x30` | `nav_bridge_x30` | UDP（运动/感知主机） | `rviz_2d_overlay_msgs` | [docs/x30.md](docs/x30.md) |
| `d1_max` | `nav_bridge_d1_max` | 内嵌 `robot_sdk` | 无（自带 SDK） | [docs/d1_max.md](docs/d1_max.md) |
| `cyvet` | `nav_bridge_cyvet` | CycloneDDS / `uniubi_motion_client` | `rmw_cyclonedds_cpp`, `cyclonedds` | [docs/cyvet.md](docs/cyvet.md) |
| `tank` | `nav_bridge_tank` | HTTP JSON | `libcurl`, `jsoncpp` | [docs/tank.md](docs/tank.md) |
| `r750` | `nav_bridge_r750` | 串口（X-Protocol） | 无（POSIX termios） | [docs/r750.md](docs/r750.md) |

## 目录结构

```text
nav_bridge/
├── README.md            # 总览、通用接口与构建启动入口
├── docs/                # 各型号独立接入说明
├── nav_bridge/          # 统一 launch 与默认型号配置 (config/nav_bridge.yaml)
├── nav_bridge_core/     # RobotBackend 插件接口与通用节点 nav_bridge_node
├── nav_bridge_x30/      # 绝影 X30 插件
├── nav_bridge_d1_max/   # D1 Max 插件
├── nav_bridge_cyvet/    # 宇泛 Cyvet 插件
├── nav_bridge_tank/     # TANK HTTP 底盘插件
├── nav_bridge_r750/     # R750 串口底盘插件
├── nav_bridge_relay/    # 跨版本 ROS 2 传感器 CDR TCP 转发桥（含发送端/接收端与安装脚本）
└── d1_max/              # D1M-A / D1M-B 机载运维配置备份
```

## 构建与启动

以下命令在 ROS 2 工作区根目录执行（已验证 Ubuntu 24.04 / ROS 2 Jazzy）：

### 按型号构建并启动（推荐）

将 `<model>` 替换为 `x30`、`d1_max`、`cyvet`、`tank` 或 `r750`：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to nav_bridge_<model> nav_bridge
source install/setup.bash
ros2 launch nav_bridge nav_bridge.launch.py robot_type:=<model>
```

- 不传 `robot_type` 时，读取 `nav_bridge/config/nav_bridge.yaml` 中的默认配置。
- 可通过 `params_file:=/path/to/custom.yaml` 覆盖各型号默认的 `config/<model>_params.yaml`。

### 全量构建与测试

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
colcon test && colcon test-result --all
```

未安装 CycloneDDS 时可跳过 Cyvet：`--packages-skip nav_bridge_cyvet uniubi_motion_client`（`rosdep` 追加 `--skip-keys "cyclonedds rmw_cyclonedds_cpp"`）。

## 通用 ROS 2 接口

具体各型号的支持情况、状态码映射与额外参数以对应 `docs/<model>.md` 为准。

### 订阅话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 线速度（`linear.x` / `linear.y`）与角速度（`angular.z`）控制输入 |

### 发布话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/robot_basic_state` | `std_msgs/msg/Int32` | 机器人基础运动状态 |
| `/robot_gait_state` | `std_msgs/msg/Int32` | 当前步态 / 模式编码 |
| `/battery/level` | `std_msgs/msg/UInt8` | 电池电量百分比（`0..100`） |
| `/robot_fault` | `std_msgs/msg/String` | 通信或控制故障信息（部分后端发布） |
| `~/backend_status` | `std_msgs/msg/String` | JSON 诊断信息（连接、控制权、耗时、错误等） |
| `/imu/data`、`/leg_odom`、`/raw_vel` 等 | — | 视具体平台能力发布，详见各型号文档 |

### 提供服务（`/nav_bridge_node/*`）

| 服务 | 类型 | 说明 |
|---|---|---|
| `~/stand` / `~/ready` | `std_srvs/srv/Trigger` | 接管或恢复站立/就绪态，允许 `/cmd_vel` 下发 |
| `~/lie` | `std_srvs/srv/Trigger` | 退回趴下或停止输出 |
| `~/soft_estop` | `std_srvs/srv/Trigger` | 软件急停 |
| `~/release_control` | `std_srvs/srv/Trigger` | 停止输出并释放控制权 |
| `~/set_gait` | `rcl_interfaces/srv/SetParameters` | 切换步态或速度模型（参数名 `gait`） |
| `~/set_body_height` | `rcl_interfaces/srv/SetParameters` | 切换机体高度（参数名 `body_height`，X30 支持） |
| `~/charge_command` | `rcl_interfaces/srv/SetParameters` | 自主充电控制（参数名 `charge_command`，X30 支持） |
