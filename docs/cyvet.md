# 宇泛 Cyvet 接入说明

`nav_bridge_cyvet` 通过 `uniubi_motion_client`（位于 `nav_bridge_cyvet/third_party/uniubi`）接入宇泛 Cyvet `robotServer`。

## 构建与启动

已验证环境：Ubuntu 24.04、ROS 2 Jazzy（x86_64 / ARM64）。依赖 CycloneDDS：

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-cyclonedds
colcon build --packages-up-to nav_bridge_cyvet nav_bridge \
  --symlink-install --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 launch nav_bridge nav_bridge.launch.py robot_type:=cyvet
```

- 首次构建或清理工作区时，建议从仅加载系统 ROS 的新 shell 构建。
- launch 支持 `params_file:=/absolute/params.yaml` 和 `cyclonedds_config:=/absolute/cyclonedds.xml`（未设置时默认使用包内 `config/cyvet_cyclonedds.xml`）。
- 机器人独立 DDS context 固定使用 **Domain 42**，业务节点沿用调用者的 `ROS_DOMAIN_ID`。

## 网络与双机隔离

- 机器人业务/事件域为 **Domain 42**（`robotServer`），业务域建议按机器隔离（如 A=81、B=82），开发板有线网口 `eth1` 静态连接机器人且设为 `never-default`，保留 Wi-Fi 管理默认路由。
- 若机器人仍广播 Wi-Fi locator，需确保发包经 `eth1` 路由直达或通过 CycloneDDS `<Domain Id="42">` 显式 `<Peers>` 与接口绑定进行有线隔离（不要把单台机器的纯单播/`DontRoute=true` 配置盲目复制到存在非直连 locator 的机器上）。
- 修改 CycloneDDS XML 后需重启读取该文件的进程方可生效。

## 控制语义与 ROS 接口

- **只读启动**：节点启动仅建立连接、查询能力与观测，不自动取权；重连后也仅恢复观测，需显式调用 `~/stand` 或 `~/ready` 才取权并进入可导航态。
- **串行处理**：所有 SDK 调用与内部 executor 由单工作线程串行处理；停止请求优先。
- **`/cmd_vel`**：`linear.x` / `linear.y` / `angular.z` 三轴完整发送（`lateral_sign=+1`：正 X 前进、正 Y 左移、正 yaw 左转），拒绝 NaN/Inf；超时（部署配置 500 ms）未收到新输入时执行停止动作并确认，不仅发送零速。
- **手柄接管恢复**：遥控器抢权或收到业务错误 `16` (`operatorInvalid`) / `28` (`noOperationPerm`) / `29` (`controlWasSeized`) 时，桥接自动清除缓存速度、停止续租并保留只读连接。恢复时先确保机器人静止并断开遥控器（听到断开提示），再调用 `~/ready` 即可，无需重启节点。
- **重复 `stand/ready`**：同一已持权会话内重复调用只更新零速与默认 `slow` 参数，不重启动作（适用于导航重复 start）；完整重启、主动 `release_control` 或手柄接管后的新会话仍执行完整取权流程。

### 服务

| 服务 | 类型 | Cyvet 行为 |
|---|---|---|
| `~/stand` / `~/ready` | `std_srvs/srv/Trigger` | 显式取权，选择默认 `slow`，确认零速 `walking` |
| `~/lie` | `std_srvs/srv/Trigger` | 确认 `laying` 后释放控制权 |
| `~/soft_estop` | `std_srvs/srv/Trigger` | 立即封锁本地输入并请求 `emergencyStop`；仅 `stand/ready` 可恢复 |
| `~/release_control` | `std_srvs/srv/Trigger` | `stopAction` 确认停止后释放控制权 |
| `~/set_gait` | `rcl_interfaces/srv/SetParameters` | 参数名 `gait`，切换厂商 `slow`/`fast` 模型（见下表） |
| `~/set_speed` | `rcl_interfaces/srv/SetParameters` | 兼容入口：`speed=1` → `slow`，`3` → `fast`，不支持 `2` |
| `~/set_body_height` / `~/charge_command` | `rcl_interfaces/srv/SetParameters` | 返回不支持 |

### 厂商模型切换（`~/set_gait`）

| `set_gait` 输入 | 厂商参数 | `/robot_gait_state` | 官方范围（`vx`, `vy`, `yaw`） |
|---|---|---|---|
| `WALK` / `SLOW` / `0` | `controlProfile="slow"` | `0` | `[-1.5, 1.5]`, `[-1, 1]`, `[-2.5, 2.5]` |
| `RUN` / `FAST` / `3` | `controlProfile="fast"` | `3` | `[-2.5, 3]`, `[-1, 1]`, `[-3, 3]` |

- 不区分大小写；`MEDIUM`、`SILENT/34` 等其余步态拒绝。每次 `stand/ready` 默认恢复 `slow`。
- 切档前不取权也不解除急停；会先停止并清旧速度、确认 `walking`/零速和目标档位后再恢复输入。

## 状态与传感器话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/battery/level` | `std_msgs/msg/UInt8` | 真实电量；未知或过期不发布 |
| `/robot_basic_state` | `std_msgs/msg/Int32` | 通用状态：`0 UNKNOWN`, `1 LYING_DOWN`, `2 STANDING_UP`, `3 STANDING`, `4 MOVING`, `5 LOCKED`, `6 ESTOP` |
| `/robot_gait_state` | `std_msgs/msg/Int32` | 最近成功选择的 `0=slow` / `3=fast` |
| `/leg_odom` | `nav_msgs/msg/Odometry` | 有效 Walk 里程计，epoch/重连经 SE(2) 偏移衔接（不推算断连期间位移） |
| `/imu/data` | `sensor_msgs/msg/Imu` | 有效有限值与归一化四元数（通过 native DDS `BrainMotionState` 读取） |
| `/joint_states` | `sensor_msgs/msg/JointState` | 完整在线无错误时发布 |
| `/robot_fault` | `std_msgs/msg/String` | 连接、控制与 RPC 故障 |
| `~/backend_status` | `std_msgs/msg/String` | JSON 诊断（连接、持权、就绪、停止确认、profile、超时重试计数等） |

默认 frame：`odom`、`base_link`、`imu_link`，不发布 `odom -> base_link` TF；`motion_valid=false` 时 `/robot_basic_state` 发布 `UNKNOWN`。

## 测试与验收

开启 `-DBUILD_TESTING=ON` 后可运行离线隔离单测：

```bash
colcon test --packages-select nav_bridge_cyvet --ctest-args -R '^cyvet_' --output-on-failure
colcon test --packages-select uniubi_motion_client --ctest-args --output-on-failure
colcon test-result --verbose
```

常用实机脚本（位于 `nav_bridge_cyvet/nav_bridge_cyvet/test/`，不注册到默认 launch）：

- `read_only_smoke.py`：只读启动并确认电量/IMU（默认推荐先跑）
- `network_probe.py` / `observe_channels.py`：Domain 42 只读探测与通道观测
- `motion_smoke.py`：现场清空区域后执行姿态/六方向/profile 切换检查（如 `--stage profiles`、`--stage axes`）
