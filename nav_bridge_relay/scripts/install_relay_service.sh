#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

DEFAULT_SENDER_SERVICE="nx-sensor-relay.service"
DEFAULT_RECEIVER_SERVICE="inspection-sensor-relay.service"

usage() {
  cat <<'EOF'
用法: install_relay_service.sh [命令] [选项]

交互式向导（默认）:
  直接运行脚本（或传入 go）将启动中文交互式安装/管理向导。

子命令:
  go                      启动中文交互式向导（默认）
  install                 非交互安装服务（需配合 --role）
  uninstall               卸载服务（需配合 --role 或 --service）
  status                  查看服务状态
  render                  仅生成并打印 systemd unit 内容，不写入系统

选项:
  --role <sender|receiver>  角色：sender(发送端 cdr_tcp_sender) / receiver(接收端 nav_bridge_relay_node)
  --service <name>          自定义 systemd 服务名
  --workspace <path>        ROS 2 工作空间路径
  --params <path>           ROS 2 参数 YAML 文件路径
  --user <name>             服务运行用户（默认当前用户）
  --ros-setup <path>        ROS 环境初始化脚本（如 /opt/ros/jazzy/setup.bash 或 /opt/runtime/env.bash）
  --domain-id <id>          receiver 模式 ROS_DOMAIN_ID（默认 24）
  --rmw <impl>              receiver 模式 RMW_IMPLEMENTATION（默认 rmw_zenoh_cpp）
  --zenoh-uri <path>        receiver 模式 ZENOH_SESSION_CONFIG_URI（默认 /etc/inspection/zenoh-session.json5）
  --build                   安装前执行 colcon build --packages-select nav_bridge_relay
  --no-start                安装并 enable，但不立即 restart
  --force                   非交互 install 时跳过 cat 用户安全确认直接安装
  -h, --help                显示帮助
EOF
}

detect_workspace() {
  if [[ "${PKG_DIR}" == */src/* ]]; then
    echo "${PKG_DIR%%/src/*}"
  elif [[ -d "${HOME}/Workspace/driver_ws" ]]; then
    echo "${HOME}/Workspace/driver_ws"
  elif [[ -d "${HOME}/Workspace/relay_ws" ]]; then
    echo "${HOME}/Workspace/relay_ws"
  else
    echo "${HOME}/Workspace/relay_ws"
  fi
}

detect_ros_setup() {
  local role="$1"
  if [[ "${role}" == "sender" && -f "/opt/runtime/env.bash" ]]; then
    echo "/opt/runtime/env.bash"
    return
  fi
  for distro in jazzy humble iron foxy; do
    if [[ -f "/opt/ros/${distro}/setup.bash" ]]; then
      echo "/opt/ros/${distro}/setup.bash"
      return
    fi
  done
  echo "/opt/ros/jazzy/setup.bash"
}

default_params_for_role() {
  local role="$1"
  local ws="$2"
  local filename="d1m_relay.yaml"
  if [[ "${role}" == "sender" ]]; then
    filename="d1m_sender.yaml"
  fi
  for candidate in \
    "${ws}/src/nav_bridge/nav_bridge_relay/config/${filename}" \
    "${ws}/src/nav_bridge_relay/config/${filename}" \
    "${ws}/install/nav_bridge_relay/share/nav_bridge_relay/config/${filename}" \
    "${PKG_DIR}/config/${filename}"; do
    if [[ -f "${candidate}" ]]; then
      echo "${candidate}"
      return
    fi
  done
  echo "${ws}/install/nav_bridge_relay/share/nav_bridge_relay/config/${filename}"
}

prompt_default() {
  local prompt_text="$1"
  local default_val="$2"
  local answer=""
  read -r -p "${prompt_text} [${default_val}]: " answer
  if [[ -z "${answer}" ]]; then
    echo "${default_val}"
  else
    echo "${answer}"
  fi
}

prompt_yes_no() {
  local prompt_text="$1"
  local default_yn="$2"
  local hint="[Y/n]"
  if [[ "${default_yn}" == "n" ]]; then
    hint="[y/N]"
  fi
  local answer=""
  read -r -p "${prompt_text} ${hint}: " answer
  answer="${answer:-${default_yn}}"
  [[ "${answer}" =~ ^[Yy]$ ]]
}

sudo_run() {
  if [[ "${EUID}" -eq 0 ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

render_unit() {
  local role="$1"
  local service_name="$2"
  local run_user="$3"
  local ws="$4"
  local params="$5"
  local ros_setup="$6"
  local domain_id="$7"
  local rmw_impl="$8"
  local zenoh_uri="$9"

  local run_group
  run_group="$(id -gn "${run_user}" 2>/dev/null || echo "${run_user}")"

  if [[ "${role}" == "sender" ]]; then
    local setup_cmd="source ${ros_setup} && export ZENOH_CONFIG_OVERRIDE=transport/shared_memory/enabled=false && source ${ws}/install/setup.bash"
    cat <<EOF
[Unit]
Description=NX Sensor CDR TCP Relay Sender (${service_name})
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${run_user}
Group=${run_group}
WorkingDirectory=${ws}
ExecStart=/usr/bin/bash -lc '${setup_cmd} && exec ros2 run nav_bridge_relay cdr_tcp_sender --ros-args --params-file ${params}'
Restart=always
RestartSec=2
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
EOF
  else
    local zenoh_ws_setup="/home/${run_user}/Workspace/zenoh_ws/install/local_setup.bash"
    local setup_cmd="source ${ros_setup}"
    if [[ -f "${zenoh_ws_setup}" ]]; then
      setup_cmd="${setup_cmd} && source ${zenoh_ws_setup}"
    fi
    setup_cmd="${setup_cmd} && source ${ws}/install/local_setup.bash"
    cat <<EOF
[Unit]
Description=Inspection Sensor CDR TCP Relay (${service_name})
After=network-online.target inspection-zenoh.service
Wants=network-online.target

[Service]
Type=simple
User=${run_user}
Group=${run_group}
WorkingDirectory=${ws}
Environment=HOME=/home/${run_user}
Environment=ROS_DOMAIN_ID=${domain_id}
Environment=RMW_IMPLEMENTATION=${rmw_impl}
Environment=ZENOH_SESSION_CONFIG_URI=${zenoh_uri}
ExecStart=/usr/bin/bash -c '${setup_cmd} && exec ros2 run nav_bridge_relay nav_bridge_relay_node --ros-args --params-file ${params}'
Restart=always
RestartSec=2
KillSignal=SIGINT
TimeoutStopSec=15

[Install]
WantedBy=multi-user.target
EOF
  fi
}

build_package() {
  local ws="$1"
  local ros_setup="$2"
  echo ">>> 开始编译 nav_bridge_relay (工作空间: ${ws})..."
  if [[ ! -d "${ws}/src" ]]; then
    echo "错误: 工作空间下未找到 src 目录: ${ws}/src" >&2
    exit 1
  fi
  /usr/bin/bash -lc "source '${ros_setup}' && cd '${ws}' && colcon build --packages-select nav_bridge_relay"
  echo ">>> 编译完成。"
}

install_service_unit() {
  local role="$1"
  local service_name="$2"
  local run_user="$3"
  local ws="$4"
  local params="$5"
  local ros_setup="$6"
  local domain_id="$7"
  local rmw_impl="$8"
  local zenoh_uri="$9"
  local do_build="${10}"
  local do_start="${11}"

  if [[ "${do_build}" == "1" ]]; then
    build_package "${ws}" "${ros_setup}"
  fi

  if [[ ! -f "${ws}/install/setup.bash" ]]; then
    echo "警告: 未检测到 ${ws}/install/setup.bash，请确保已编译 nav_bridge_relay。" >&2
  fi
  if [[ ! -f "${params}" ]]; then
    echo "错误: 参数文件不存在: ${params}" >&2
    exit 1
  fi

  local tmp_unit
  tmp_unit="$(mktemp --suffix=".service")"
  trap 'rm -f "${tmp_unit}"' RETURN
  render_unit "${role}" "${service_name}" "${run_user}" "${ws}" "${params}" "${ros_setup}" "${domain_id}" "${rmw_impl}" "${zenoh_uri}" > "${tmp_unit}"

  echo ">>> 校验 systemd unit..."
  if command -v systemd-analyze >/dev/null 2>&1; then
    systemd-analyze verify "${tmp_unit}" || true
  fi

  local target_unit="/etc/systemd/system/${service_name}"
  echo ">>> 安装服务到 ${target_unit}"
  sudo_run install -m 644 "${tmp_unit}" "${target_unit}"
  sudo_run systemctl daemon-reload
  sudo_run systemctl enable "${service_name}"
  if [[ "${do_start}" == "1" ]]; then
    sudo_run systemctl restart "${service_name}"
    echo ">>> 服务状态:"
    systemctl --no-pager -l status "${service_name}" || true
  else
    echo ">>> 已安装并设置开机自启（未启动）。可使用: sudo systemctl start ${service_name}"
  fi
}

uninstall_service_unit() {
  local service_name="$1"
  local target_unit="/etc/systemd/system/${service_name}"
  echo ">>> 卸载服务 ${service_name}..."
  if systemctl list-unit-files "${service_name}" >/dev/null 2>&1; then
    sudo_run systemctl stop "${service_name}" || true
    sudo_run systemctl disable "${service_name}" || true
  fi
  if [[ -f "${target_unit}" ]]; then
    sudo_run rm -f "${target_unit}"
    sudo_run systemctl daemon-reload
    echo ">>> 已移除 ${target_unit}"
  else
    echo ">>> 未找到 ${target_unit}，跳过删除。"
  fi
}

show_status() {
  echo "=== 当前 Relay 服务状态 ==="
  for svc in "${DEFAULT_SENDER_SERVICE}" "${DEFAULT_RECEIVER_SERVICE}"; do
    local state="未安装"
    if [[ -f "/etc/systemd/system/${svc}" ]]; then
      state="$(systemctl is-active "${svc}" 2>/dev/null || true) / $(systemctl is-enabled "${svc}" 2>/dev/null || true)"
    fi
    printf "  %-34s %s\n" "${svc}" "${state}"
  done
}

interactive_wizard() {
  local default_ws
  default_ws="$(detect_workspace)"

  while true; do
    echo ""
    echo "=============================================="
    echo "  nav_bridge_relay 交互式服务安装向导"
    echo "=============================================="
    show_status
    echo ""
    echo "请选择操作:"
    echo "  1) 安装 / 更新发送端服务 (NX / 机器人本体侧: cdr_tcp_sender)"
    echo "  2) 安装 / 更新接收端服务 (D1M / 端侧板卡: nav_bridge_relay_node)"
    echo "  3) 查看详细状态与最近日志"
    echo "  4) 卸载发送端或接收端服务"
    echo "  0) 退出"
    echo ""
    local choice
    read -r -p "请输入选项 [0-4]: " choice

    case "${choice}" in
      1|2)
        local role="receiver"
        local service_name="${DEFAULT_RECEIVER_SERVICE}"
        if [[ "${choice}" == "1" ]]; then
          role="sender"
          service_name="${DEFAULT_SENDER_SERVICE}"
          if [[ "$(id -un)" == "cat" ]]; then
            echo ""
            echo "警告: 当前用户为 cat（通常为 D1M 接收端板卡，而非 NX 发送端）。"
            if ! prompt_yes_no "确认仍要继续配置发送端服务 (${service_name})?" "n"; then
              echo "已取消安装发送端服务。"
              continue
            fi
          fi
        fi
        echo ""
        echo "--- 配置 ${role} 服务 (${service_name}) ---"
        local ws run_user ros_setup params domain_id rmw_impl zenoh_uri do_build do_start
        ws="$(prompt_default "ROS 2 工作空间路径" "${default_ws}")"
        run_user="$(prompt_default "运行用户" "$(id -un)")"
        ros_setup="$(prompt_default "ROS 环境脚本路径" "$(detect_ros_setup "${role}")")"
        params="$(prompt_default "参数 YAML 文件路径" "$(default_params_for_role "${role}" "${ws}")")"
        service_name="$(prompt_default "systemd 服务名" "${service_name}")"

        domain_id="24"
        rmw_impl="rmw_zenoh_cpp"
        zenoh_uri="/etc/inspection/zenoh-session.json5"
        if [[ "${role}" == "receiver" ]]; then
          domain_id="$(prompt_default "ROS_DOMAIN_ID" "${domain_id}")"
          rmw_impl="$(prompt_default "RMW_IMPLEMENTATION" "${rmw_impl}")"
          zenoh_uri="$(prompt_default "ZENOH_SESSION_CONFIG_URI" "${zenoh_uri}")"
        fi

        local default_build="n"
        if [[ ! -f "${ws}/install/nav_bridge_relay/share/nav_bridge_relay/package.xml" ]]; then
          default_build="y"
        fi
        do_build="0"
        if prompt_yes_no "安装前是否编译 nav_bridge_relay?" "${default_build}"; then
          do_build="1"
        fi

        echo ""
        echo "--- 将生成的 ${service_name} 内容预览 ---"
        render_unit "${role}" "${service_name}" "${run_user}" "${ws}" "${params}" "${ros_setup}" "${domain_id}" "${rmw_impl}" "${zenoh_uri}"
        echo "----------------------------------------"
        local confirm_default="y"
        if [[ "$(id -un)" == "cat" || "${run_user}" == "cat" ]]; then
          confirm_default="n"
          echo "提示: 当前/运行用户为 cat，请仔细核对以上服务名称与配置后再确认安装。"
        fi
        if prompt_yes_no "确认安装以上服务?" "${confirm_default}"; then
          do_start="0"
          if prompt_yes_no "安装后立即启动/重启服务?" "y"; then
            do_start="1"
          fi
          install_service_unit "${role}" "${service_name}" "${run_user}" "${ws}" "${params}" "${ros_setup}" "${domain_id}" "${rmw_impl}" "${zenoh_uri}" "${do_build}" "${do_start}"
        else
          echo "已取消安装。"
        fi
        ;;
      3)
        echo ""
        for svc in "${DEFAULT_SENDER_SERVICE}" "${DEFAULT_RECEIVER_SERVICE}"; do
          if [[ -f "/etc/systemd/system/${svc}" ]]; then
            systemctl --no-pager -l status "${svc}" || true
            echo "--- 最近 20 条日志 (${svc}) ---"
            journalctl -u "${svc}" -n 20 --no-pager || true
          fi
        done
        ;;
      4)
        echo ""
        echo "请选择要卸载的服务:"
        echo "  1) 卸载发送端 (${DEFAULT_SENDER_SERVICE})"
        echo "  2) 卸载接收端 (${DEFAULT_RECEIVER_SERVICE})"
        echo "  3) 卸载自定义服务名"
        echo "  0) 返回"
        local u_choice
        read -r -p "请选择 [0-3]: " u_choice
        if [[ "${u_choice}" == "1" ]]; then
          if prompt_yes_no "确认卸载 ${DEFAULT_SENDER_SERVICE}?" "n"; then
            uninstall_service_unit "${DEFAULT_SENDER_SERVICE}"
          fi
        elif [[ "${u_choice}" == "2" ]]; then
          if prompt_yes_no "确认卸载 ${DEFAULT_RECEIVER_SERVICE}?" "n"; then
            uninstall_service_unit "${DEFAULT_RECEIVER_SERVICE}"
          fi
        elif [[ "${u_choice}" == "3" ]]; then
          local custom_svc
          read -r -p "请输入要卸载的 systemd 服务名 (如 foo.service): " custom_svc
          if [[ -n "${custom_svc}" ]] && prompt_yes_no "确认卸载 ${custom_svc}?" "n"; then
            uninstall_service_unit "${custom_svc}"
          fi
        fi
        ;;
      0|"")
        echo "退出向导。"
        exit 0
        ;;
      *)
        echo "无效选项: ${choice}"
        ;;
    esac
  done
}

COMMAND="go"
if [[ $# -gt 0 && ! "$1" =~ ^- ]]; then
  COMMAND="$1"
  shift
fi

ROLE=""
SERVICE_NAME=""
WORKSPACE="$(detect_workspace)"
PARAMS_FILE=""
RUN_USER="$(id -un)"
ROS_SETUP=""
DOMAIN_ID="24"
RMW_IMPL="rmw_zenoh_cpp"
ZENOH_URI="/etc/inspection/zenoh-session.json5"
DO_BUILD="0"
DO_START="1"
FORCE_INSTALL="0"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --role) ROLE="$2"; shift 2 ;;
    --service) SERVICE_NAME="$2"; shift 2 ;;
    --workspace) WORKSPACE="$2"; shift 2 ;;
    --params) PARAMS_FILE="$2"; shift 2 ;;
    --user) RUN_USER="$2"; shift 2 ;;
    --ros-setup) ROS_SETUP="$2"; shift 2 ;;
    --domain-id) DOMAIN_ID="$2"; shift 2 ;;
    --rmw) RMW_IMPL="$2"; shift 2 ;;
    --zenoh-uri) ZENOH_URI="$2"; shift 2 ;;
    --build) DO_BUILD="1"; shift ;;
    --no-start) DO_START="0"; shift ;;
    --force) FORCE_INSTALL="1"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
done

case "${COMMAND}" in
  go)
    interactive_wizard
    ;;
  status)
    show_status
    ;;
  render|install)
    if [[ "${ROLE}" != "sender" && "${ROLE}" != "receiver" ]]; then
      echo "错误: ${COMMAND} 需要指定 --role sender 或 --role receiver" >&2
      exit 2
    fi
    if [[ -z "${SERVICE_NAME}" ]]; then
      SERVICE_NAME="${DEFAULT_RECEIVER_SERVICE}"
      [[ "${ROLE}" == "sender" ]] && SERVICE_NAME="${DEFAULT_SENDER_SERVICE}"
    fi
    [[ -z "${ROS_SETUP}" ]] && ROS_SETUP="$(detect_ros_setup "${ROLE}")"
    [[ -z "${PARAMS_FILE}" ]] && PARAMS_FILE="$(default_params_for_role "${ROLE}" "${WORKSPACE}")"
    if [[ "${COMMAND}" == "render" ]]; then
      render_unit "${ROLE}" "${SERVICE_NAME}" "${RUN_USER}" "${WORKSPACE}" "${PARAMS_FILE}" "${ROS_SETUP}" "${DOMAIN_ID}" "${RMW_IMPL}" "${ZENOH_URI}"
    else
      if [[ ( "$(id -un)" == "cat" || "${RUN_USER}" == "cat" ) && "${FORCE_INSTALL}" != "1" ]]; then
        echo "提醒: 当前/运行用户为 cat，为防止误装，非交互 install 默认不直接安装 (${SERVICE_NAME})。" >&2
        echo "请先确认角色与参数；若确认无误，请追加 --force 后重试，或使用交互向导 (go)。" >&2
        exit 2
      fi
      install_service_unit "${ROLE}" "${SERVICE_NAME}" "${RUN_USER}" "${WORKSPACE}" "${PARAMS_FILE}" "${ROS_SETUP}" "${DOMAIN_ID}" "${RMW_IMPL}" "${ZENOH_URI}" "${DO_BUILD}" "${DO_START}"
    fi
    ;;
  uninstall)
    if [[ -z "${SERVICE_NAME}" ]]; then
      if [[ "${ROLE}" == "sender" ]]; then
        SERVICE_NAME="${DEFAULT_SENDER_SERVICE}"
      elif [[ "${ROLE}" == "receiver" ]]; then
        SERVICE_NAME="${DEFAULT_RECEIVER_SERVICE}"
      else
        echo "错误: uninstall 需要指定 --role 或 --service" >&2
        exit 2
      fi
    fi
    uninstall_service_unit "${SERVICE_NAME}"
    ;;
  *)
    echo "未知命令: ${COMMAND}" >&2
    usage >&2
    exit 2
    ;;
esac
