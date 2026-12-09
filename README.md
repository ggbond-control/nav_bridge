# Nav Bridge — ROS2 ↔ 绝影 X30 UDP 导航桥接节点

项目也支持按平台选择的 D1 Max、Cyvet 和 TANK 后端。
TANK 四轮巡检车的 HTTP 控制、参数、服务语义与验证方式见 [TANK.md](TANK.md)，
通过 `robot_type:=tank` 启动；以下章节主要描述 X30。

`nav_bridge` 是一个基于 C++ 的 ROS2 节点，用来把上层导航系统的标准接口桥接到绝影 X30 的 UDP 控制协议上。

它主要完成两件事：

1. 把 ROS2 的 `/cmd_vel` 与动作服务转换成 X30 底层可识别的 UDP 控制报文
2. 把机器人底层回传的高频状态、IMU、电池和足式里程计转换为标准 ROS2 话题

当前实现基于 **《绝影X30接口规格书（对外）ros+udp V1.0.5.pdf》** 中的 X30 UDP 接口规格，并针对实际控制接管时序做了额外的业务封装。

## 1. 系统架构

本项目现在不是一个“大类包办所有事情”的实现，而是按职责拆成了几层：

1. **网络层：`UdpTransport`**
   - 纯 Linux UDP socket 封装
   - 负责打开端口、发送报文、带超时接收
   - 不依赖 ROS2

2. **协议层：`x30_protocol.hpp`**
   - 定义 X30 指令码、状态枚举、结构体和速度映射工具
   - 包含 `CommandHead`、`RcsData`、`MotionStateData`、`ControllerSensorData`、`BatterySensorData`
   - 包含各步态的速度上限表

3. **状态仓库：`RobotStateStore`**
   - 统一保存当前连接状态、基本状态、步态状态
   - 提供基于 `condition_variable` 的状态等待能力
   - 替代旧版本里 scattered 的原子变量和轮询等待

4. **控制权层：`X30NavBridge` 内部 heartbeat ownership**
   - 控制权由节点内部显式持有
   - heartbeat 与 query 由统一控制定时器直接管理
   - 只会在 `~/release_control` 时显式释放，不再按 `/cmd_vel` 超时自动停心跳

5. **动作执行层：`ActionExecutor`**
   - 封装 `stand`、`lie`，以及内部力控站立收敛流程
   - 负责冷启动接管预热、必要时的重复发令、状态等待和超时判定
   - 是当前所有动作业务逻辑的核心

6. **ROS 装配层：`X30NavBridge`**
   - 创建 ROS2 订阅、发布器、服务
   - 启动接收线程和控制定时器
   - 将底层状态转换为 ROS2 消息
   - 自己不再承担大段动作状态机逻辑

```mermaid
graph TD;
    A[ROS2 Nav / SLAM / Control] -->|/cmd_vel / services| B[X30NavBridge]
    B -->|topics / tf| A

    subgraph nav_bridge
        B --> C[ActionExecutor]
        B --> D[Heartbeat / Ownership]
        B --> E[RobotStateStore]
        B --> F[UdpTransport]
        G[x30_protocol]
        C --> E
        B --> G
    end

    F -->|UDP 43893| H[X30 运动主机]
    H -->|状态上报| F
```

## 2. 核心控制逻辑

### 2.1 控制接管

X30 并不是“发一条动作指令就一定立刻执行”的设备。对于长时间静默后第一次发指令的场景，必须先建立稳定的控制会话。

当前实现中的控制接管逻辑如下：

- 控制权由 `X30NavBridge` 内部显式持有
- 持有控制权期间，统一控制定时器会持续发送：
  - `CMD_HEARTBEAT` (`0x21040001`)
  - 首次接管时附带 `CMD_QUERY_103` (`0x21020001`)
- `/cmd_vel` 和动作服务共享同一份 ownership
- `/cmd_vel` 超时后只会归零速度，不会自动释放控制权
- 只有调用 `~/release_control` 才会停止心跳并释放控制权

### 2.2 统一接管预热

当前实现不再区分“冷启动接管”和“热会话接管”两套策略，而是统一采用一个较短的控制预热窗口：

- 动作服务发关键指令前，会先做一次 heartbeat/query 预热
- 预热结束后再发送对应控制命令
- 这样可以在不引入复杂冷热状态机的情况下，保持服务调用的稳定性

### 2.3 持续接管窗口

当前代码中，`stand` 的起立步骤以及 `lie` 中的关键阶段不再简单依赖“一次发令 + 一次等待”。

对于 `CMD_STAND_UP_DOWN`、`CMD_MOTION` 这类 toggle 型命令，系统会进入一个**持续接管窗口**：

- 先做接管预热
- 发送一次控制命令
- 在一个总超时窗口内持续保活
- 若长时间仍无目标状态变化，则按固定间隔重发命令
- 直到出现目标状态或整体超时

这个机制的作用不是抽象所有命令，而是针对容易受时序影响的 toggle 型阶段做保守重试。

## 3. 主要服务语义

### 3.1 `~/stand`

`stand` 是当前最核心的业务服务，用于把机器人从静态或异常态拉到可导航工作态。

当前实现的目标不是“机械地执行固定脚本”，而是把机器人**收敛到 `RL_MODE + stand_target_gait`**。默认目标步态为 `MOUNTAIN(33)`，可在 `config/x30_params.yaml` 中改为 `L_STAIR(36)` 等受支持的 RL 类目标步态。
在当前代码和实机表现下，主要流程通常是：

1. 如果在 `SOFT_ESTOP`，先恢复到 `LYING_DOWN`
2. 若在 `LYING_DOWN / GOING_DOWN`，执行起立
3. 若起立后处于 `INITIAL_STAND`，切入力控站立
4. 若处于 `FORCE_STAND`，先发送 `CMD_MOTION` 进入踏步
5. 切换配置指定的最终步态，默认山地步态 `CMD_GAIT_MOUNTAIN`
6. 等待进入 `RL_MODE + stand_target_gait`

需要注意的是：

- `stand` 内部仍然保留了针对 toggle 型命令的接管预热和重试逻辑
- 若底层状态反馈比预期更慢，服务会按当前状态继续等待或重试，而不是假定机器人一定线性流转
- 切换目标步态时底层可能短暂经过普通步态或力控站立等中间状态，`stand` 只以最终 `RL_MODE + stand_target_gait` 作为成功条件
- 文档中描述的是当前代码下的主路径，真正行为仍以实机状态反馈为准

成功后，机器人应当处于：

- 基本状态：`RL_MODE`
- 步态状态：`stand_target_gait`，默认 `MOUNTAIN`

此时可以接受 `/cmd_vel` 导航速度输入。

### 3.2 `~/lie`

让机器人安全回到趴下状态。

当前实现同样是“目标态收敛”，不是一条固定长度的命令链。  
它会根据机器人从运动态退出后实际落到哪个状态，决定是否继续补发趴下命令。

当前策略按业务场景分段处理：

- 若已经趴下，直接成功
- 若正在趴下，只等待最终进入 `LYING_DOWN`
- 若处于软急停，先恢复趴下
- 若处于 `RL_MODE`，先发送一次 `CMD_STAND_UP_DOWN` 退出 RL
- 若退出后或调用时仍处于 `STEPPING`，先发送 `CMD_MOTION` 停止运动并回到站立态
- 如果已经进入 `GOING_DOWN / LYING_DOWN`，则直接等待最终趴下
- 如果退出运动态后落在 `FORCE_STAND / INITIAL_STAND`，会先等待站立态稳定
- 只有在站立态稳定后，才补发 `CMD_STAND_UP_DOWN` 进入最终趴下阶段

`lie` 当前也复用了持续接管窗口，以提高首次接管或刚释放控制权后再次服务调用的稳定性。

### 3.4 `~/set_gait`

用于在踏步状态（`STEPPING`）、力控站立状态（`FORCE_STAND`）或 RL 模式（`RL_MODE`）下切换步态模型。从 `FORCE_STAND` 启动时，服务会先发送开始运动指令进入踏步状态，再发送目标步态指令。

> **注意：** 切换到 RL 类步态（`L_WALK`/`MOUNTAIN`/`SILENT`/`L_STAIR`）后，机器人将进入 `RL_MODE`；
> 切换到普通步态（`WALK`/`SLOPE`/`OBSTACLE`/`STAIR*`）后，机器人处于 `STEPPING` 状态。
> 两种情况下均支持 `/cmd_vel` 速度转发。

接口类型已更改为 ROS2 标准 `rcl_interfaces/srv/SetParameters`，通过设置参数名 `gait` 来指定目标步态。虽然接口类型来自 `SetParameters`，但本服务是一个有副作用的步态切换动作，一次请求只接受一个 `gait` 参数；空参数、多个参数或非 `gait` 参数都会被拒绝，不会执行步态切换。

支持全部 11 种步态：

| 整数值 | 字符串名称 | 步态 |
| --- | --- | --- |
| `0` | `WALK` | 行走 |
| `1` | `OBSTACLE` | 越障 |
| `2` | `SLOPE` | 斜坡 |
| `3` | `RUN` | 跑步 |
| `6` | `STAIR_SOLID` | 楼梯（实心/镂空/无踢面） |
| `7` | `STAIR_ACC` | 楼梯（累积帧） |
| `8` | `STAIR45_ACC` | 45°楼梯（累积帧） |
| `32` | `L_WALK` | L 行走 |
| `33` | `MOUNTAIN` | 山地 |
| `34` | `SILENT` | 静音 |
| `36` | `L_STAIR` | L 楼梯 |

调用示例：

```bash
# 整数方式切换到山地步态 (MOUNTAIN=33, type=2 表示 INTEGER)
ros2 service call /nav_bridge_node/set_gait rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'gait', value: {type: 2, integer_value: 33}}]}"

# 字符串方式切换到楼梯步态 (不区分大小写, type=4 表示 STRING)
ros2 service call /nav_bridge_node/set_gait rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'gait', value: {type: 4, string_value: 'STAIR_SOLID'}}]}"
```

服务执行时会：

1. 检查请求中恰好包含一个 `gait` 参数
2. 解析 `gait` 参数（整数值或字符串值）
3. 检查当前是否处于 `RL_MODE`、`STEPPING` 或 `FORCE_STAND`
4. 做一次控制接管预热
5. 若从 `FORCE_STAND` 起步，先重试发送 `CMD_MOTION` 进入 `STEPPING`
6. 发送目标步态控制指令
7. 等待 `/robot_gait_state` 进入目标步态
8. 等待机器人进入目标最终状态：RL 类步态为 `RL_MODE + 目标步态`，普通步态为 `STEPPING + 目标步态`
   - 如果观察到机器人停在 `FORCE_STAND`，会在等待窗口内重试发送 `CMD_MOTION`，触发进入踏步状态

这样可以保证"切步态后仍可继续导航发速度"，同时以结构化参数报文替代裸数字透传。

补充限制：

- 当机体高度为 `CRAWL` 时，`~/set_gait` 只允许切到 `WALK` 或 `SLOPE`

### 3.5 `~/set_body_height`

用于切换机体高度到匍匐或正常，接口类型同样为 `rcl_interfaces/srv/SetParameters`，参数名固定为 `body_height`。

支持输入：

- 整数：`0=CRAWL`，`2=NORMAL`
- 字符串：`CRAWL`，`NORMAL`

调用示例：

```bash
# 整数方式切换到匍匐高度
ros2 service call /nav_bridge_node/set_body_height rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'body_height', value: {type: 2, integer_value: 0}}]}"

# 字符串方式恢复正常高度
ros2 service call /nav_bridge_node/set_body_height rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: 'body_height', value: {type: 4, string_value: 'NORMAL'}}]}"
```

服务执行时会：

1. 检查请求中恰好包含一个 `body_height` 参数
2. 解析 `body_height` 参数（整数值或字符串值）
3. 检查机器人当前连接状态
4. 如果已经处于目标高度，直接成功返回
5. 若目标是 `CRAWL`，校验当前步态必须为 `WALK` 或 `SLOPE`
6. 若当前为 RL 类步态（`L_WALK/MOUNTAIN/SILENT/L_STAIR`），拒绝切换机体高度
7. 发送机体高度切换指令 `CMD_HEIGHT_SWITCH`
8. 等待 `/robot_body_height_state` 进入目标状态

## 4. `/cmd_vel` 速度控制

`/cmd_vel` 并不会直接在回调里发 UDP，而是走统一控制定时器。

数据流如下：

1. `cmdVelCallback()` 缓存最新的 `vx / vy / vyaw`
2. `onControlInputUpdated()` 记录新的速度输入时间
3. 统一控制定时器按固定频率运行
4. 若当前持有控制权：
   - 发送心跳和连接确认查询
   - 只有当前处于允许导航速度转发的状态窗口时，才会发送 `/cmd_vel` 对应 UDP 轴指令
   - 若 `/cmd_vel` 仍在保鲜时间内，则将速度映射为轴值并发送三条轴控制指令
   - 若 `/cmd_vel` 已超时，则持续发送零速度
5. 只有收到 `~/release_control`：
   - 才停止心跳
   - 释放控制权

当前允许 `/cmd_vel` 转发的状态窗口为（与手册 1.2.3.2 一致）：

- `STEPPING + 任意受支持步态`（WALK/OBSTACLE/SLOPE/RUN/STAIR*/L_WALK/MOUNTAIN/SILENT/L_STAIR）
- `RL_MODE + RL 类步态`（L_WALK/MOUNTAIN/SILENT/L_STAIR）

同时，在以下服务执行期间会临时暂停 `/cmd_vel` UDP 转发，以避免动作控制链和速度控制链互相打架：

- `~/stand`
- `~/lie`
- `~/set_gait`
- `~/set_body_height`

### 4.1 速度映射

当前速度映射基于 `x30_protocol.hpp` 中的步态速度上限表：

- 前进速度：依据当前步态的 `max_forward / max_backward`
- 侧移速度：依据 `max_lateral`
- 角速度：依据 `max_yaw`

之后通过 `velocityToAxisValue()` 映射到 `[-32767, 32767]`。

额外处理：

- 速度超限时自动限幅
- 小于底层死区阈值时强制归零
- 侧移和偏航会根据 ROS 坐标系与 X30 遥杆定义差异进行符号变换

## 5. 上行数据解析

当前节点在后台启动一个接收线程 `receiveLoop()`，持续从运动主机接收状态上报。

主要处理以下报文：

- **`0x1008 RcsData`**
  - 机器人运行状态
  - 用于日志打印和错误告警
  - 首次收到时打印机器人名称、控制模式、累计里程与运行时间
  - 发布累计里程 `/robot_sum_odom`，单位 km

- **`0x1009 MotionStateData`**
  - 当前最关键的状态反馈
  - 更新 `RobotStateStore`
  - 更新内部 `RobotState`
  - 发布 `/robot_basic_state` 与 `/robot_gait_state`
  - 发布 `/leg_odom`
  - 发布前向移动速度 `/robot_speed`，单位 m/s
  - 可选发布 `odom -> base_link` TF

- **`0x11050F08 BodyHeightState`**
  - 机体高度状态反馈
  - 更新 `RobotStateStore`
  - 发布 `/robot_body_height_state`

- **`0x100A ControllerSensorData`**
  - 解析 IMU 欧拉角、角速度、加速度
  - 转换为标准 `sensor_msgs/Imu`
  - 发布 `/imu/data`

- **`0x21050F0A BatterySensorData`**
  - 发布电池电量百分比 `/battery/level`
  - 发布电池循环次数 `/battery/cycles`

## 6. ROS2 接口

### 6.1 订阅的话题

- `/cmd_vel` (`geometry_msgs/msg/Twist`)
  - 标准速度控制接口

### 6.2 发布的话题

- `/imu/data` (`sensor_msgs/msg/Imu`)
- `/leg_odom` (`nav_msgs/msg/Odometry`)
- `/robot_basic_state` (`std_msgs/msg/Int32`)
- `/robot_gait_state` (`std_msgs/msg/Int32`)
- `/robot_body_height_state` (`std_msgs/msg/Int32`)
- `/robot_sum_odom` (`std_msgs/msg/Float32`)
- `/robot_speed` (`std_msgs/msg/Float32`)
- `/battery/level` (`std_msgs/msg/UInt8`)
- `/battery/cycles` (`std_msgs/msg/Int32`)

### 6.3 提供的服务

- `~/stand` (`std_srvs/srv/Trigger`)
- `~/lie` (`std_srvs/srv/Trigger`)
- `~/soft_estop` (`std_srvs/srv/Trigger`)
- `~/release_control` (`std_srvs/srv/Trigger`)
- `~/set_gait` (`rcl_interfaces/srv/SetParameters`)
- `~/set_body_height` (`rcl_interfaces/srv/SetParameters`)

说明：

- 当前业务上只保留两个目标态服务：`stand / lie`
- `~/soft_estop` 会直接发送软急停指令 `0x21010C0E`，用于让机器人立刻趴下并进入关节保护状态
- `~/release_control` 用于显式停止 heartbeat 并交还控制权
- `~/set_gait` 用于步态切换，支持全部 11 种步态（整数或字符串方式），参数名 `gait`
- `~/set_body_height` 用于机体高度切换，支持 `0/2` 或 `CRAWL/NORMAL`，参数名 `body_height`
- 旧版本里存在的 `motion` 与 `force_stand` 对外服务链路已移除
- `stand` 会收敛到 `RL_MODE + stand_target_gait`，默认 `MOUNTAIN`

## 7. 配置参数

默认参数位于 `config/x30_params.yaml`。

主要参数包括：

- `motion_host_ip`
- `motion_host_port`
- `local_recv_port`
- `heartbeat_interval_ms`
- `cmd_vel_rate_hz`
- `cmd_vel_timeout_ms`
- `startup_acquire_control`
- `stand_target_gait`
- `imu_frame_id`
- `odom_frame_id`
- `base_frame_id`
- `publish_tf`

## 8. 编译与运行

仓库内的 `nav_bridge/` 和 `nav_bridge_core/` 是同级 ROS 2 包。已有型号的构建选项和
`ros2 launch nav_bridge nav_bridge.launch.py` 入口继续由 `nav_bridge` 提供。
从旧目录布局升级时，使用新的 colcon 构建目录，避免复用指向旧源码路径的 CMake 缓存。

可单独编译和验收通用插件节点：

```bash
colcon build --packages-select nav_bridge_core
colcon test --packages-select nav_bridge_core
colcon test-result --verbose
```

### 8.1 选择性编译 X30 与 D1 Max

两个机器人型号对应独立可执行文件，由 CMake 选项控制是否构建：

| CMake 选项 | 默认值 | 构建产物 | 说明 |
| --- | --- | --- | --- |
| `NAV_BRIDGE_BUILD_X30` | `ON` | `x30_nav_bridge_node` | X30 UDP 桥接节点；构建时需要 `rviz_2d_overlay_msgs`。 |
| `NAV_BRIDGE_BUILD_D1_MAX` | `OFF` | `d1_max_nav_bridge_node` | D1 Max RobotSDK 桥接节点。启用后才检查并链接 D1 SDK。 |

默认构建仅包含 X30，适合未安装或不需要 D1 SDK 的开发机：

```bash
colcon build --packages-select nav_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release -Wno-dev -DCMAKE_EXPORT_COMPILE_COMMANDS=1 --symlink-install
```

仅构建 D1 Max：

```bash
colcon build --packages-select nav_bridge --cmake-clean-cache --symlink-install \
  --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DNAV_BRIDGE_BUILD_X30=OFF \
  -DNAV_BRIDGE_BUILD_D1_MAX=ON
```

同时构建两个型号：

```bash
colcon build --packages-select nav_bridge --cmake-clean-cache --symlink-install \
  --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DNAV_BRIDGE_BUILD_X30=ON \
  -DNAV_BRIDGE_BUILD_D1_MAX=ON
```

仅构建 X30（显式指定，便于 CI 或部署脚本）：

```bash
colcon build --packages-select nav_bridge --cmake-clean-cache --symlink-install \
  --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DNAV_BRIDGE_BUILD_X30=ON \
  -DNAV_BRIDGE_BUILD_D1_MAX=OFF
```

D1 Max SDK 默认从仓库内的 `third_party/robot_sdk` 读取，不依赖
`RobotSDK-0.2.1` 的本地路径。构建时会根据编译目标自动选择：

- ARM64/aarch64：`third_party/robot_sdk/lib/aarch64/librobot_sdk.so.0.2.1`
- x86_64：`third_party/robot_sdk/lib/x86_64/librobot_sdk.so.0.2.1`

如 SDK 被放到其他已复制的目录，可通过 CMake 覆盖根目录：

```bash
colcon build --packages-select nav_bridge --cmake-clean-cache --symlink-install \
  --cmake-args \
  -DNAV_BRIDGE_BUILD_X30=OFF \
  -DNAV_BRIDGE_BUILD_D1_MAX=ON \
  -DD1_MAX_SDK_ROOT=/absolute/path/to/robot_sdk
```

切换任一 `NAV_BRIDGE_BUILD_*` 选项时必须重新配置 CMake；上述命令中的
`--cmake-clean-cache` 会清除旧缓存。若省略它，历史配置可能导致未预期的
可执行文件仍被保留或缺失。

### 8.2 D1 Max 姿态映射

D1 Max 的 `~/set_gait` 支持以下 D1 专用姿态。字符串名称不区分大小写；
`CrawlWalk` 和 `CRAWL_WALK` 均可使用。整数编号为桥接扩展编号，
与 SDK 的 `MotionStatus` 数值无关，成功后发布到 `/robot_gait_state`。

| 名称 | 桥接编号 | SDK 指令 | 用途 |
| --- | --- | --- | --- |
| `CRAWL_WALK` / `CrawlWalk` | `100` | `CrawlWalk()` | 匍匐行走 |
| `CLIMB` | `101` | `Climb()` | 爬高台 |
| `SLIM` | `102` | `Slim()` | 过窄门 |
| `DSB` | `103` | `DSB()` | 过挡鼠板 |

从行走、楼梯或上述专用姿态切换时，先发送零速，再发送姿态指令并等待匹配的 SDK 姿态反馈。
上述四种专用姿态均允许通过 `/cmd_vel` 转发 `Move()`；不发送 `SetSpeed()`，
固定按低速尺度换算速度，不沿用之前的中/高速换算。
`CRAWL_WALK` 下 `/robot_body_height_state` 为 `-1`。

```bash
ros2 service call /nav_bridge_node/set_gait rcl_interfaces/srv/SetParameters \
  "{parameters: [{name: gait, value: {type: 4, string_value: CrawlWalk}}]}"
```

`MOUNTAIN(33)` 使用 `Gait()` + `SetSpeed(HIGH)`，`L_WALK(32)` 使用
`Gait()` + `SetSpeed(MEDIUM)`。`SetSpeed()` 仅影响 `Gait()` 和通用模式；
楼梯类步态只调用 `Stair()`，上述特殊姿态也不调用 `SetSpeed()`。

普通 `WALK/RUN/SILENT` 分别使用低/高/中速档。切换时先发送零速；
若当前不是 SDK 的 `MOTION_STATUS_WALK`，调用 `StandUp()` 并等待新的
`WALK` 反馈，以退出 `Gait()`、楼梯等姿态。随后发送 `SetSpeed()`，
等待新的 `RobotState` 同时确认 `WALK` 和目标速度档位，才保存目标步态并返回成功。
姿态或速度未确认时返回失败，不把命令发送成功视为切换完成。
`/cmd_vel` 继续通过已有 `Move()` 链路执行。前后按低/中/高速的 `1/2/3 m/s`
归一化，横向保持按 `0.5 m/s` 归一化，不额外禁用横向输入。
旋转角速度按下表的尺度归一化，并限制 SDK 输入到 `[-1, 1]`；
`v` 是经过前后限幅的指令速度绝对值，前进和后退使用相同规则。

| 有效速度档位 | 前后速度 `v` | 旋转尺度（rad/s） |
| --- | --- | --- |
| 低速 | 任意 | `1.5` |
| 中速 | `v < 1 m/s` / `v >= 1 m/s` | `1.5` / `1.0` |
| 高速 | `v < 1 m/s` / `1 <= v < 2 m/s` / `v >= 2 m/s` | `1.5` / `1.0` / `0.5` |

SDK 说明未定义阈值恰好相等时的行为；桥接在 `1/2 m/s` 边界采用较高速度段。
选择 `L_WALK` 后设置中速档，`Move()` 换算跟随设置的档位；
`CrawlWalk/Climb/Slim/DSB` 固定按低速尺度换算：前后 `1 m/s`、横向
`0.5 m/s`、旋转 `1.5 rad/s` 分别对应 SDK 输入绝对值 `1`。

楼梯类 `STAIR_SOLID(6)/STAIR_ACC(7)/STAIR45_ACC(8)/L_STAIR(36)` 使用独立的
Stair 速度换算，依据 D1M-A（SDK 0.2.1、固件 0.3.3）平地实测选择以下近似比例，
不受 `SetSpeed()` 档位影响，也不套用通用中/高速的转向分段：

| ROS 输入 | SDK Move 参数 |
| --- | --- |
| 前后 `vx`（m/s） | `forward_back = clamp(vx / 2.0, -1, 1)` |
| 横向 `vy`（m/s） | `left_right = clamp(vy / 0.5, -1, 1)` |
| 转向 `wz`（rad/s） | `yaw = clamp(wz / 1.5, -1, 1)` |

例如前进 `0.4 m/s` 换算为 SDK 前后输入 `0.2`，转向 `0.6 rad/s` 换算为
SDK yaw 输入 `0.4`。换算比例不等于实际速度上限：实测前后约 `±1 m/s`、
横向约 `±0.5 m/s`、转向约 `±1 rad/s` 已接近饱和。桥接只约束 SDK 参数到
`[-1, 1]`，不额外按上述实测上限截断 ROS 速度，实际限速由底层完成。
当前不补偿死区或左右、前后差异；这些比例不保证全速度区间精确跟随，
实际楼梯上的速度表现仍需另行验证。

### 8.3 按 YAML 启动

编译完成后，统一 launch 从 `config/nav_bridge.yaml` 的 `robot_type` 选择
可执行文件：`x30` 对应 `x30_nav_bridge_node`，`d1_max` 对应
`d1_max_nav_bridge_node`。因此 YAML 选择的型号必须已经被编译；例如只构建
D1 Max 后将 `robot_type` 设置为 `x30` 会因找不到 X30 可执行文件而启动失败。

```bash
source install/setup.bash

ros2 launch nav_bridge nav_bridge.launch.py
```

## 9. 目录结构

```text
nav_bridge/
├── CMakeLists.txt
├── package.xml
├── README.md
├── config/
│   └── x30_params.yaml                    # 默认运行参数
├── launch/
│   └── nav_bridge.launch.py               # 按 YAML 选择并启动 X30/D1 节点
├── srv/
├── include/nav_bridge/
│   ├── action_executor.hpp                # 动作执行器接口，封装 stand/lie 业务流程
│   ├── nav_bridge_base.hpp                # 桥接节点抽象基类与通用 ROS 接口定义
│   ├── robot_state_store.hpp              # 机器人状态缓存与条件变量等待接口
│   ├── udp_transport.hpp                  # UDP 传输封装接口
│   ├── x30_nav_bridge.hpp                 # X30 桥接节点类定义
│   └── x30_protocol.hpp                   # X30 协议常量、状态枚举、报文结构与工具函数
└── src/
    ├── action_executor.cpp                # 动作执行器实现
    ├── x30_nav_bridge_node.cpp            # X30 ROS2 节点入口
    ├── udp_transport.cpp                  # UDP 传输封装实现
    └── x30_nav_bridge.cpp                 # X30 桥接节点主实现
```

## 10. 实现特性

当前实现的主要工程特性如下：

- 状态等待已改为事件驱动，而不是显式轮询 sleep
- 心跳与速度发送统一到同一个控制时基
- heartbeat ownership 已并回 `X30NavBridge`，不再通过独立 session manager 管理
- 动作状态机从节点类中拆出，集中到 `ActionExecutor`
- 控制预热与动作逻辑已收敛，不再保留冷热接管两套显式状态
- `README` 以当前代码为准，不再描述已经删除或废弃的旧行为

## 11. 服务状态流转

下面这张图描述的是当前最常用的几个服务在业务层面的主要状态流转。

```mermaid
stateDiagram-v2
    [*] --> LYING_DOWN

    LYING_DOWN --> INITIAL_STAND: ~/stand
    INITIAL_STAND --> FORCE_STAND: ~/stand
    FORCE_STAND --> STEPPING: ~/stand 先开始运动
    STEPPING --> RL_MODE: ~/stand + 配置目标步态

    RL_MODE --> GOING_DOWN: ~/lie 可直接进入趴下链
    FORCE_STAND --> GOING_DOWN: ~/lie
    GOING_DOWN --> LYING_DOWN: 趴下完成

    SOFT_ESTOP --> LYING_DOWN: 恢复阶段
```

如果按 `stand` 的完整顺序理解，可以简化为：

`SOFT_ESTOP/LYING_DOWN -> INITIAL_STAND -> FORCE_STAND -> STEPPING -> RL_MODE + stand_target_gait`

如果按 `lie` 的完整顺序理解，可以简化为：

`RL_MODE/STEPPING -> (退出运动态) -> GOING_DOWN/LYING_DOWN`

## 12. 运行与调试建议

当前实现已经能在实机上工作，但从控制时序角度，仍然建议按下面的方式调试和使用：

- 第一次上电或节点刚启动后，如果启用了 `startup_acquire_control`，节点会立即持有控制权
- 如果刚释放控制权又立刻调用动作服务，允许系统先完成接管预热，不要连续高频猛点服务
- `~/stand` 的目标不是“仅仅站起来”，而是最终进入 `RL_MODE + stand_target_gait`
- `~/lie` 在 `RL_MODE` 下不简单复用 `stand` 的停止运动逻辑，而是优先进入“趴下链”
- 如果启动时已接管控制权，`/cmd_vel` 长时间静默只会归零速度，不会自动释放控制权
- 若日志中看到“保持接管并继续重发命令”，说明系统正在处理 toggle 型命令阶段的保守重试，不一定代表逻辑故障
- 若协议图、手册描述与当前实机行为不一致，排查时应优先以当前状态反馈和实测路径为准

建议的最小回归顺序：

1. 启动节点，确认已收到状态包
2. 调用一次 `~/stand`
3. 在 `RL_MODE + stand_target_gait` 下发送少量 `/cmd_vel`
4. 停止 `/cmd_vel`，确认速度归零但控制权仍保持
5. 调用 `~/lie`
6. 再次调用 `~/stand`
7. 调用一次 `~/set_gait`，将步态切到 `L_WALK`（例: `{name: 'gait', value: {type: 4, string_value: 'L_WALK'}}`）
8. 在 `RL_MODE + L_WALK` 下发送少量 `/cmd_vel`，确认仍可转发
9. 调用一次 `~/set_gait`，将步态切回 `MOUNTAIN`（例: `{name: 'gait', value: {type: 4, string_value: 'MOUNTAIN'}}`）
10. 调用一次 `~/set_body_height`，切到 `CRAWL`，确认仅在 `WALK/SLOPE` 下成功
11. 调用一次 `~/set_body_height`，恢复到 `NORMAL`
12. 调用 `~/release_control`，确认 heartbeat 停止并交还控制权

默认日志策略以安静运行为主：正常流程尽量不输出，只保留故障、异常等待和少数关键状态确认。

默认可见的关键 `INFO` 主要包括：

- `UDP socket 已打开`
- `Nav Bridge 初始化完成`
- `已连接到机器狗`
- `Stand 完成`
- `Lie 完成`
- `步态切换完成`
- `身体高度切换完成`
- `...后已切回手动模式`
- `控制权已释放，心跳已停止`
- `STOP完成后已切换到手动模式`
- `充电服务 ... 完成`

如果现场需要分析动作细节、状态跳变、周期诊断或心跳接管过程，请临时把节点日志等级调到 `debug`。

## 13. 实现边界与说明

当前版本有一些明确的工程边界，文档中一并说明如下：

- 当前只桥接运动主机 `192.168.1.103:43893`，`percept_udp_` 仍未接入业务流程
- 控制接管依然是工程策略，不是依赖底层显式 ack
- 动作执行器对 `CMD_STAND_UP_DOWN`、`CMD_MOTION` 这类 toggle 型命令仍保留了分阶段保活与重发机制
- `~/set_gait` 现已改用标准 `rcl_interfaces/srv/SetParameters` 接口，支持全部 11 种步态，参数名 `gait`，支持整数或字符串输入
- `~/set_body_height` 使用标准 `rcl_interfaces/srv/SetParameters` 接口，参数名 `body_height`，支持 `CRAWL/NORMAL` 或整数 `0/2`
- `~/charge_command` 使用标准 `rcl_interfaces/srv/SetParameters` 接口，参数名 `charge_command`，支持 `start/stop/reset/query` 或整数 `0..3`
- `stand / lie` 的若干阶段路径是根据当前 X30 实机状态反馈逐步收敛出来的，未来若底层固件行为变化，业务路径也可能需要同步调整
- 机器人名称字段当前常见为空字符串，这不影响主控制链路
- 接收线程可能看到一部分未处理指令码，只要核心状态包正常即可先不视为故障

## 14. 速查表

### 14.1 服务

| 服务名 | 类型 | 作用 |
| --- | --- | --- |
| `~/stand` | `std_srvs/srv/Trigger` | 一键进入 `RL_MODE + stand_target_gait` |
| `~/lie` | `std_srvs/srv/Trigger` | 安全退回趴下状态 |
| `~/soft_estop` | `std_srvs/srv/Trigger` | 发送软急停指令，让机器人进入关节保护状态 |
| `~/set_gait` | `rcl_interfaces/srv/SetParameters` | 切换步态，支持全部 11 种步态，参数名 `gait`（整数或字符串） |
| `~/set_body_height` | `rcl_interfaces/srv/SetParameters` | 切换机体高度，参数名 `body_height`（`CRAWL/NORMAL` 或 `0/2`） |
| `~/charge_command` | `rcl_interfaces/srv/SetParameters` | 自主充电控制，参数名 `charge_command`（`start/stop/reset/query` 或整数 `0..3`） |
| `~/release_control` | `std_srvs/srv/Trigger` | 显式停止 heartbeat 并释放控制权 |

### 14.2 订阅话题

| 话题名 | 类型 | 说明 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 线速度与角速度控制输入 |

### 14.3 发布话题

| 话题名 | 类型 | 说明 |
| --- | --- | --- |
| `/imu/data` | `sensor_msgs/msg/Imu` | IMU 数据 |
| `/leg_odom` | `nav_msgs/msg/Odometry` | 足式里程计 |
| `/robot_basic_state` | `std_msgs/msg/Int32` | 基本状态码 |
| `/robot_gait_state` | `std_msgs/msg/Int32` | 步态状态码 |
| `/robot_body_height_state` | `std_msgs/msg/Int32` | 机体高度状态码（`-1=CRAWL`, `0=NORMAL`） |
| `/robot_sum_odom` | `std_msgs/msg/Float32` | 累计里程，单位 km |
| `/robot_speed` | `std_msgs/msg/Float32` | 机器人前向移动速度，单位 m/s |
| `/battery/level` | `std_msgs/msg/UInt8` | 电池百分比 |
| `/battery/cycles` | `std_msgs/msg/Int32` | 电池当前循环次数 |

### 14.4 状态码对照

`/robot_basic_state` 当前使用的数值定义如下：

| 数值 | 枚举名 | 含义 |
| --- | --- | --- |
| `0` | `LYING_DOWN` | 趴下 |
| `1` | `STANDING_UP` | 正在起立 |
| `2` | `INITIAL_STAND` | 初始站立 |
| `3` | `FORCE_STAND` | 力控站立 |
| `4` | `STEPPING` | 踏步/运动中 |
| `5` | `GOING_DOWN` | 正在趴下 |
| `6` | `SOFT_ESTOP` | 软急停/摔倒 |
| `16` | `RL_MODE` | RL 状态 |

`/robot_gait_state` 当前使用的数值定义如下：

| 数值 | 枚举名 | 含义 |
| --- | --- | --- |
| `0` | `WALK` | 行走 |
| `1` | `OBSTACLE` | 越障 |
| `2` | `SLOPE` | 斜坡 |
| `3` | `RUN` | 跑步 |
| `6` | `STAIR_SOLID` | 楼梯（实心/镂空/无踢面） |
| `7` | `STAIR_ACC` | 楼梯（累积帧） |
| `8` | `STAIR45_ACC` | 45°楼梯（累积帧） |
| `32` | `L_WALK` | L 行走 |
| `33` | `MOUNTAIN` | 山地 |
| `34` | `SILENT` | 静音 |
| `36` | `L_STAIR` | L 楼梯 |

`/robot_body_height_state` 当前使用的数值定义如下：

| 数值 | 枚举名   | 含义 |
| ---- | -------- | ---- |
| `-1` | `CRAWL`  | 匍匐 |
| `0`  | `NORMAL` | 正常 |

### 14.5 关键参数

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `motion_host_ip` | `192.168.1.103` | 运动主机 IP |
| `motion_host_port` | `43893` | 运动主机端口 |
| `local_recv_port` | `43897` | 本地 UDP 绑定端口 |
| `heartbeat_interval_ms` | `200` | 持有控制权期间的心跳发送周期 |
| `cmd_vel_rate_hz` | `50` | 速度轴指令发送频率 |
| `cmd_vel_timeout_ms` | `5000` | `/cmd_vel` 速度输入保鲜时间，超时后自动发零速度 |
| `startup_acquire_control` | `true` | 节点启动后是否立即接管并持续保持 heartbeat |
| `stand_target_gait` | `33` | `~/stand` 最终目标步态，`32=L_WALK`，`33=MOUNTAIN`，`34=SILENT`，`36=L_STAIR` |
| `imu_frame_id` | `imu_link` | IMU frame |
| `odom_frame_id` | `odom` | 里程计 frame |
| `base_frame_id` | `base_link` | 机器人本体 frame |
| `publish_tf` | `false` | 是否发布 `odom -> base_link` TF |
