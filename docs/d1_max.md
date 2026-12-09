# D1 Max 接入说明

`nav_bridge_d1_max` 通过内嵌的 `robot_sdk` 接入 D1 Max 机器人，由 `nav_bridge_core` 统一节点加载。

## 构建与启动

D1 Max SDK 随 `nav_bridge_d1_max/third_party/robot_sdk` 交付，构建时按目标架构自动选择 `lib/aarch64` 或 `lib/x86_64`；也可通过 `-DD1_MAX_SDK_ROOT=/absolute/path/to/robot_sdk` 指定自定义 SDK 目录。

```bash
colcon build --packages-up-to nav_bridge_d1_max nav_bridge
source install/setup.bash
ros2 launch nav_bridge nav_bridge.launch.py robot_type:=d1_max
```

默认参数位于 `nav_bridge_d1_max/config/d1_max_params.yaml`。

## 姿态与步态映射（`~/set_gait`）

### 1. D1 专用姿态

字符串名称不区分大小写（`CrawlWalk` 与 `CRAWL_WALK` 均可）。整数编号为桥接扩展编号（与 SDK `MotionStatus` 无关），成功后发布到 `/robot_gait_state`。

| 名称 | 桥接编号 | SDK 指令 | 用途 |
|---|---|---|---|
| `CRAWL_WALK` / `CrawlWalk` | `100` | `CrawlWalk()` | 匍匐行走（`/robot_body_height_state` 为 `-1`） |
| `CLIMB` | `101` | `Climb()` | 爬高台 |
| `SLIM` | `102` | `Slim()` | 过窄门 |
| `DSB` | `103` | `DSB()` | 过挡鼠板 |

- 切换时先发送零速，再发送姿态指令并等待匹配的 SDK 姿态反馈。
- 以上四种专用姿态允许 `/cmd_vel` 转发 `Move()`；不发送 `SetSpeed()`，固定按低速尺度换算速度（前后 `1 m/s`、横向 `0.5 m/s`、旋转 `1.5 rad/s` 对应 SDK 输入绝对值 `1`）。

```bash
ros2 service call /nav_bridge_node/set_gait rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: gait, value: {type: 4, string_value: CrawlWalk}}]}"
```

### 2. 通用步态与速度档位

- **通用模式**：`WALK` / `RUN` / `SILENT` 分别使用低 / 高 / 中速档。若当前不是 `MOTION_STATUS_WALK`，先发送零速并调用 `StandUp()` 等待 `WALK` 反馈，再发送 `SetSpeed()` 并等待 `RobotState` 同时确认 `WALK` 和目标速度档位。
- **Gait 模式**：`MOUNTAIN(33)` 使用 `Gait()` + `SetSpeed(HIGH)`；`L_WALK(32)` 使用 `Gait()` + `SetSpeed(MEDIUM)`。
- **楼梯模式**：`STAIR_SOLID(6)` / `STAIR_ACC(7)` / `STAIR45_ACC(8)` / `L_STAIR(36)` 只调用 `Stair()`，不调用 `SetSpeed()`。

## `/cmd_vel` 速度换算

所有模式均将 SDK `Move()` 参数限幅到 `[-1, 1]`，实际限速由底层完成。

### 通用 / Gait / 专用姿态

- **前后 `vx`**：按低 / 中 / 高速分别除以 `1` / `2` / `3` m/s（专用姿态固定按低速 `1 m/s`）。
- **横向 `vy`**：固定除以 `0.5` m/s。
- **旋转 `wz`**：按当前有效速度档位与前后限幅后速度绝对值 `v` 分段换算（边界 `1` / `2` m/s 取较高速度段）：

| 有效速度档位 | 前后速度 `v` | 旋转尺度（rad/s） |
|---|---|---|
| 低速（含专用姿态） | 任意 | `1.5` |
| 中速 | `v < 1` / `v >= 1` | `1.5` / `1.0` |
| 高速 | `v < 1` / `1 <= v < 2` / `v >= 2` | `1.5` / `1.0` / `0.5` |

### 楼梯模式（Stair）

依据 D1M-A（SDK 0.2.1、固件 0.3.3）平地实测的近似比例，不受 `SetSpeed()` 影响：

| ROS 输入 | SDK `Move()` 参数 |
|---|---|
| 前后 `vx`（m/s） | `forward_back = clamp(vx / 2.0, -1, 1)` |
| 横向 `vy`（m/s） | `left_right = clamp(vy / 0.5, -1, 1)` |
| 转向 `wz`（rad/s） | `yaw = clamp(wz / 1.5, -1, 1)` |

> 实测前后约 `±1 m/s`、横向约 `±0.5 m/s`、转向约 `±1 rad/s` 已接近饱和；楼梯场景实际表现需单独现场验证。

## 实机测试与运维文档索引

- **登阶测速工具**：[nav_bridge_d1_max/test/README.md](../nav_bridge_d1_max/test/README.md)（独立 SDK 实机程序 `d1_max_stair_speed_probe` 与离线测试）
- **机载运维配置备份（D1M-A / D1M-B）**：[d1_max/README.md](../d1_max/README.md)
  - Zenoh 路由与会话配置：[d1_max/zenoh/inspection_zenoh_d1m_b/README.md](../d1_max/zenoh/inspection_zenoh_d1m_b/README.md)
  - NX `robot-launch` 快照：[d1_max/robot_launch/README.md](../d1_max/robot_launch/README.md)
  - CV 服务启动脚本：[d1_max/robot_launch/cv_services/README.md](../d1_max/robot_launch/cv_services/README.md)
  - NX 网络代理：[d1_max/nx-net-proxy/README.md](../d1_max/nx-net-proxy/README.md)
  - 充电交接记录：[d1_max/charge_handoff.md](../d1_max/charge_handoff.md)
