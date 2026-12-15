# nav_bridge_relay

跨 ROS 2 发行版（如 Humble 22.04 / Foxy 20.04 <-> Jazzy 24.04）的轻量级传感器原始 CDR 转发模块。

通过将机器人本体侧需要跨版本消费的话题（如 IMU、激光雷达点云）以**原始 CDR 字节流**透传到端侧算力板卡并重新发布为本地 ROS 2 话题，使端侧可以保持官方原版 `rmw_zenoh_cpp` 隔离运行，避免跨版本图缓存污染与类型哈希不兼容问题。

## 架构组成

发送端与接收端打包在同一个 ROS 2 包 `nav_bridge_relay` 中（仅依赖 `rclcpp`、`pluginlib`、`launch`、`launch_ros`、`ament_index_python`），在两端分别编译安装即可：

- **发送端 (`cdr_tcp_sender`)**：部署在机器人本体侧（如 NX-B / Ubuntu 22.04 Humble）。通过 `create_generic_subscription` 订阅本地话题原始 CDR 字节，按有界丢旧队列通过 TCP（`TCP_NODELAY=1`）发送。
- **接收端 (`nav_bridge_relay_node`)**：部署在端侧算力板卡（如 D1M-B / Ubuntu 24.04 Jazzy）。通过 `pluginlib` 加载输入后端插件（默认 `nav_bridge_relay::CdrTcpInput`），解析帧头后使用 `rclcpp::GenericPublisher` 发布到本地 ROS 2 域。
- **抽象扩展接口 (`RelayInputBackend`)**：定义在 `include/nav_bridge_relay/relay_input_backend.hpp`，后续可按需扩展 UDP、串口或 ROS 1 桥接输入插件。

## 分别安装与编译

### 1. 发送端（机器人本体侧，例如 NX-B）

在发送端工作空间（如 `/home/robot/Workspace/relay_ws`）放入 `nav_bridge_relay` 后编译：

```bash
source /opt/runtime/env.bash   # 或 source /opt/ros/humble/setup.bash
cd /home/robot/Workspace/relay_ws
colcon build --packages-select nav_bridge_relay
```

### 2. 接收端（端侧板卡，例如 D1M-B）

在接收端工作空间（如 `/home/cat/Workspace/driver_ws`）包含 `nav_bridge` 仓库后编译：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/cat/Workspace/driver_ws
colcon build --packages-select nav_bridge_relay
```

> 若端侧此前配置过 `rmw_zenoh_cpp` 直连机器人本体的 `router_config.json5`，请移除对应的跨机 `connect.endpoints`，保持端侧本地 Zenoh 隔离。

## 交互式安装与管理服务脚本

提供类似 `inspection_bringup` 的中文交互式安装向导脚本 [scripts/install_relay_service.sh](scripts/install_relay_service.sh)：

```bash
# 在发送端或接收端机器上直接运行进入交互式向导（默认命令 go）
./scripts/install_relay_service.sh
```

向导支持：
1. 安装 / 更新发送端服务（默认 `nx-sensor-relay.service`，运行 `cdr_tcp_sender`）
2. 安装 / 更新接收端服务（默认 `inspection-sensor-relay.service`，运行 `nav_bridge_relay_node`）
3. 查看服务状态与最近日志
4. 卸载已安装的服务

### 非交互命令行模式

也支持通过命令行参数直接渲染、安装或卸载（例如用于自动化部署或校验）：

```bash
# 仅预览将生成的 systemd unit 内容（不写入系统）
./scripts/install_relay_service.sh render --role sender --workspace /home/robot/Workspace/relay_ws
./scripts/install_relay_service.sh render --role receiver --workspace /home/cat/Workspace/driver_ws

# 非交互编译并安装启动服务（若运行用户为 cat 需先确认并追加 --force）
./scripts/install_relay_service.sh install --role sender --build
./scripts/install_relay_service.sh install --role receiver --build --force

# 查看状态 / 卸载
./scripts/install_relay_service.sh status
./scripts/install_relay_service.sh uninstall --role receiver
```

## 配置文件说明

- 发送端示例配置：[config/d1m_sender.yaml](config/d1m_sender.yaml)
  - `listen_host` / `listen_port`：TCP 监听地址与端口（默认 `0.0.0.0:18888`）
  - `topic_ids` 与 `topics.id_<N>.*`：配置需要转发的 `remote_topic`、`msg_type`、`qos`（`sensor_data` / `reliable`）及 `max_queue`
- 接收端示例配置：[config/d1m_relay.yaml](config/d1m_relay.yaml)
  - `backend_plugin`：输入插件名（默认 `nav_bridge_relay::CdrTcpInput`）
  - `remote_host` / `remote_port`：发送端 IP 与端口（D1M-B 连 NX-B 为 `192.168.168.100:18888`）
  - `topics.id_<N>.local_topic`：支持在接收端重映射为不同的本地话题名

## 手动运行与测试

```bash
# 运行集成测试（含 CDR 透传、丢旧队列、TCP 断线重连）
colcon test --packages-select nav_bridge_relay --event-handlers console_direct+

# 手动启动发送端
ros2 run nav_bridge_relay cdr_tcp_sender --ros-args --params-file config/d1m_sender.yaml

# 手动启动接收端
ros2 launch nav_bridge_relay relay.launch.py
```
