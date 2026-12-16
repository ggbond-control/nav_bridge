# D1M-B CycloneDDS 运行配置记录

本文档记录 D1M-B 端侧切换至 `rmw_cyclonedds_cpp` 后的相关环境与系统配置。

## 1. CycloneDDS XML 配置

- 端侧路径：`/etc/inspection/cyclonedds.xml`
- 仓库备份：[cyclonedds.xml](./cyclonedds.xml)
- 核心配置项说明：
  - `<NetworkInterface name="lo" />`：仅绑定本地回环接口 `lo`（本地单机通信，禁用跨网口 multicast）。
  - `<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>`：放宽同域下可创建的 ROS 2 Participant 上限，避免多节点并发启动时出现 `rmw_create_node: failed to create domain, error Error`。
  - `<SocketReceiveBufferSize min="10MB"/>`：接收缓冲区下限 10MB（D1M-B 当前内核 `net.core.rmem_max = 16777216`）。

## 2. 交互终端环境变量（`/home/cat/.zshrc`）

```zsh
export ROS_DOMAIN_ID=24
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/inspection/cyclonedds.xml

# 原 Zenoh / 其他 RMW 配置已注释：
# export RMW_IMPLEMENTATION=rmw_zenoh_cpp
# export ZENOH_SESSION_CONFIG_URI=/home/cat/Workspace/zenoh_ws/session_config.json5
# export ZENOH_ROUTER_CONFIG_URI=/home/cat/Workspace/zenoh_ws/router_config.json5
```

## 3. systemd 服务包装脚本（`/var/lib/inspection/wrappers/`）

以下 5 个脚本中均设置相同环境变量，且移除了 `ZENOH_*` 相关变量：
- `/var/lib/inspection/wrappers/run_inspection_cooperation.sh`
- `/var/lib/inspection/wrappers/run_inspection_hardware.sh`
- `/var/lib/inspection/wrappers/run_inspection_health.sh`
- `/var/lib/inspection/wrappers/run_inspection_system.sh`
- `/var/lib/inspection/wrappers/run_navigation.sh`

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=24
export CYCLONEDDS_URI=file:///etc/inspection/cyclonedds.xml
```

## 4. 中继服务（`/etc/systemd/system/inspection-sensor-relay.service`）

移除了对 `inspection-zenoh.service` 的依赖及 `ZENOH_*` 环境变量，在 `[Service]` 中配置：

```ini
Environment=ROS_DOMAIN_ID=24
Environment=RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
Environment=CYCLONEDDS_URI=file:///etc/inspection/cyclonedds.xml
```

## 5. `inspection-zenoh.service` 状态

已停止并禁用（不随系统启动）：

```bash
sudo systemctl disable --now inspection-zenoh.service
# 状态：disabled / inactive
```
