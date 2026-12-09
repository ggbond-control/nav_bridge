#include "nav_bridge/d1_max/d1_max_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <map>
#include <system_error>
#include <thread>
#include <chrono>
#include <cstdio>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/int32.hpp"

#include "robot_sdk/sdk_callback.hpp"
#include "robot_sdk/sdk_client.hpp"

namespace nav_bridge
{
namespace
{

BackendMotionState mapMotionState(robot_sdk::MotionStatus status)
{
  using robot_sdk::MotionStatus;
  switch (status) {
    case MotionStatus::MOTION_STATUS_LIE_DOWN: return BackendMotionState::LYING_DOWN;
    case MotionStatus::MOTION_STATUS_STAND_UP: return BackendMotionState::STANDING_UP;
    case MotionStatus::MOTION_STATUS_LOCKED: return BackendMotionState::LOCKED;
    case MotionStatus::MOTION_STATUS_WALK:
    case MotionStatus::MOTION_STATUS_BALANCE_STAND:
    case MotionStatus::MOTION_STATUS_STAIR:
    case MotionStatus::MOTION_STATUS_CRAWL:
    case MotionStatus::MOTION_STATUS_CRAWL_WALK:
    case MotionStatus::MOTION_STATUS_CLIMB:
    case MotionStatus::MOTION_STATUS_SLIM:
    case MotionStatus::MOTION_STATUS_GAIT:
    case MotionStatus::MOTION_STATUS_DSB:
    case MotionStatus::MOTION_STATUS_POS_CONTROL:
    case MotionStatus::MOTION_STATUS_SK_WALK:
    case MotionStatus::MOTION_STATUS_SAND: return BackendMotionState::MOVING;
    default: return BackendMotionState::UNKNOWN;
  }
}

}  // namespace

class D1MaxBackend::DataCallback final : public robot_sdk::IDataCallback {
public:
  explicit DataCallback(D1MaxBackend & owner)
  : owner_(owner) {}

  void OnRobotStateData(const robot_sdk::RobotState & data) override
  {
    BackendState state;
    state.connected = true;
    state.motion_state = mapMotionState(data.motion_status);
    {
      std::lock_guard<std::mutex> lock(owner_.mutex_);
      state.mode = owner_.navigation_gait_;
      owner_.motion_status_ = static_cast<int>(data.motion_status);
      owner_.reported_speed_level_ = static_cast<int>(data.speed_level);
      ++owner_.robot_state_sequence_;
      owner_.machine_status_ = static_cast<int>(data.machine_status);
      owner_.charging_pile_connected_ = data.charging_pile_connected;
      owner_.last_basic_state_time_ = std::chrono::steady_clock::now();
      owner_.battery1_present_ = data.battery.present1;
      owner_.battery2_present_ = data.battery.present2;
      owner_.battery1_power_supply_status_ =
        static_cast<int>(data.battery.power_supply_status1);
      owner_.battery2_power_supply_status_ =
        static_cast<int>(data.battery.power_supply_status2);
      if (!owner_.chargeExitStateConfirmedLocked()) {owner_.charge_exit_confirmed_ = false;}
      if (!owner_.charge_exit_confirmed_ &&
        (owner_.isChargingLocked() || data.machine_status == robot_sdk::MachineStatus::RECHARGE))
      {
        owner_.undock_required_ = true;
      }
    }
    state.control_owned = data.control_source == robot_sdk::CtrlSource::CTRL_SOURCE_SDK;
    state.vx = data.speed.line;
    state.vy = data.speed.translation;
    state.vyaw = data.speed.angle;
    owner_.motion_cv_.notify_all();
    const bool p1 = data.battery.present1;
    const bool p2 = data.battery.present2;
    if (p1 && p2) {
      state.battery_percent = (data.battery.power1 + data.battery.power2) * 0.5;
    } else if (p1) {state.battery_percent = data.battery.power1;} else if (p2) {
      state.battery_percent = data.battery.power2;
    }
    owner_.updateState(state);
  }

  void OnTaskStateData(const robot_sdk::TaskStateInfo & data) override
  {
    {
      std::lock_guard<std::mutex> lock(owner_.mutex_);
      if (owner_.task_type_ != static_cast<int>(data.task_type) ||
        owner_.task_status_ != static_cast<int>(data.task_status) ||
        owner_.task_error_code_ != data.error_code)
      {
        std::fprintf(stderr, "[D1 charge] SDK task update: type=%d status=%d error=%u\n",
                             static_cast<int>(data.task_type), static_cast<int>(data.task_status),
                             static_cast<unsigned>(data.error_code));
      }
      owner_.task_type_ = static_cast<int>(data.task_type);
      owner_.task_status_ = static_cast<int>(data.task_status);
      owner_.task_error_code_ = data.error_code;
      const uint64_t sequence = ++owner_.task_state_sequence_;
      if ((data.task_type == robot_sdk::TaskType::RECHARGING ||
        data.task_type == robot_sdk::TaskType::UNDOCK) &&
        (data.task_status == robot_sdk::TaskStatus::STARTING ||
        data.task_status == robot_sdk::TaskStatus::RUNNING ||
        data.task_status == robot_sdk::TaskStatus::FAILURE))
      {
        owner_.charge_exit_confirmed_ = false;
        owner_.undock_required_ = true;
      }
      if (data.task_type == robot_sdk::TaskType::RECHARGING &&
        data.task_status == robot_sdk::TaskStatus::STOPPED)
      {
        owner_.recharge_stopped_sequence_ = sequence;
      }
      if (data.task_type == robot_sdk::TaskType::UNDOCK) {
        if (data.task_status == robot_sdk::TaskStatus::SUCCESS) {
          owner_.undock_success_sequence_ = sequence;
          owner_.undock_success_time_ = std::chrono::steady_clock::now();
        } else if (data.task_status == robot_sdk::TaskStatus::FAILURE) {
          owner_.undock_failure_sequence_ = sequence;
          owner_.undock_failure_error_code_ = data.error_code;
        } else if (data.task_status == robot_sdk::TaskStatus::STOPPED) {
          owner_.undock_stopped_sequence_ = sequence;
        }
      }
    }
    owner_.motion_cv_.notify_all();
  }

  void OnImuData(const robot_sdk::ImuData & data) override
  {
    BackendImu sample{data.acc_x, data.acc_y, data.acc_z, data.gyro_x, data.gyro_y,
      data.gyro_z, data.quat_x, data.quat_y, data.quat_z, data.quat_w};
    ImuCallback callback;
    {std::lock_guard<std::mutex> lock(owner_.mutex_); callback = owner_.imu_callback_;}
    if (callback) {callback(sample);}
  }

  void OnMcData(const robot_sdk::MotionData & data) override
  {
    BackendOdometry sample;
    sample.qw = data.quat[0]; sample.qx = data.quat[1]; sample.qy = data.quat[2];
    sample.qz = data.quat[3];
    sample.vx = data.v_body[0]; sample.vy = data.v_body[1]; sample.vz = data.v_body[2];
    sample.wx = data.omega_body[0]; sample.wy = data.omega_body[1]; sample.wz = data.omega_body[2];
    sample.px = data.position[0]; sample.py = data.position[1]; sample.pz = data.position[2];
    // The ROS bridge historically stamps D1 odometry with its ROS clock.
    if (!owner_.ros_ && data.time_stamp > 0) {
      sample.timestamp_ns = data.time_stamp;
    }
    OdometryCallback callback;
    {std::lock_guard<std::mutex> lock(owner_.mutex_); callback = owner_.odom_callback_;}
    if (callback) {callback(sample);}
  }

  void OnJointStateData(const robot_sdk::JointStateData & data) override
  {
    BackendJointState sample{data.names, data.positions, data.velocities, data.efforts};
    JointCallback callback;
    {std::lock_guard<std::mutex> lock(owner_.mutex_); callback = owner_.joint_callback_;}
    if (callback) {callback(sample);}
  }

  void OnFaultData(const robot_sdk::FaultDatas & data) override
  {
    FaultCallback callback;
    {std::lock_guard<std::mutex> lock(owner_.mutex_); callback = owner_.fault_callback_;}
    if (!callback) {return;}
    for (const auto & fault : data) {
      const auto code = static_cast<int>(fault.code);
      const auto level = static_cast<int>(fault.level);
      callback({code, level, fault.message,
          "code=" + std::to_string(code) + ", level=" + std::to_string(level) + ": " +
          fault.message});
    }
  }

  void OnSpeedData(const robot_sdk::SpeedData & data) override
  {
    auto state = owner_.state();
    state.connected = true;
    state.vx = data.x;
    state.vy = data.y;
    state.vyaw = data.yaw;
    owner_.updateState(state);
  }

  void OnControlLost(const robot_sdk::ControlLostInfo &) override
  {
    auto state = owner_.state();
    state.control_owned = false;
    owner_.updateState(state);
  }

  void OnControlAvailable(const robot_sdk::ControlAvailableInfo &) override
  {
    auto state = owner_.state();
    state.control_owned = false;
    owner_.updateState(state);
  }

private:
  D1MaxBackend & owner_;
};

class D1MaxBackend::ControlCallback final : public robot_sdk::IControlCallback {
public:
  explicit ControlCallback(D1MaxBackend & owner)
  : owner_(owner) {}

  void OnImuConfig(int freq) override
  {
        // The SDK reports the accepted configuration asynchronously. Keep this
        // callback implemented so the response is not silently discarded.
    std::lock_guard<std::mutex> lock(owner_.mutex_);
    owner_.imu_configured_hz_ = freq;
    (void)freq;
  }

private:
  D1MaxBackend & owner_;
};

struct D1MaxBackend::RosInterface
{
  rclcpp::Node * node;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr body_height, charge;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_driver;
};

D1MaxBackend::D1MaxBackend() = default;

void D1MaxBackend::configure(rclcpp::Node & node)
{
  host_ip_ = node.declare_parameter<std::string>("d1_host_ip", "192.168.234.1");
  host_port_ = node.declare_parameter<int>("d1_host_port", 8082);
  auto_reconnect_ = node.declare_parameter<bool>("auto_reconnect", true);
  connect_timeout_ms_ = node.declare_parameter<int>("connect_timeout_ms", 5000);
  reconnect_interval_ms_ = node.declare_parameter<int>("reconnect_interval_ms", 2000);
  const int rate_hz = node.declare_parameter<int>("cmd_vel_rate_hz", 50);
  poll_period_ = std::chrono::milliseconds(1000 / std::max(1, rate_hz));
  cmd_vel_timeout_ = std::chrono::milliseconds(node.declare_parameter<int>("cmd_vel_timeout_ms",
      500));

  rcl_interfaces::msg::ParameterDescriptor stand_gait_descriptor;
  stand_gait_descriptor.description = "Gait selected by /stand and /ready (0, 3, 32, 33, 34, 36).";
  stand_gait_descriptor.read_only = true;
  stand_target_gait_ = node.declare_parameter<int64_t>(
    "stand_target_gait", d1_max_gait::DEFAULT_STAND_TARGET, stand_gait_descriptor);
  charge_task_confirmation_timeout_sec_ =
    node.declare_parameter<int>("charge_task_confirmation_timeout_sec", 60);
  charge_pile_connection_timeout_sec_ =
    node.declare_parameter<int>("charge_pile_connection_timeout_sec", 90);
  const auto imu_source = node.declare_parameter<std::string>("imu_source", "imu_driver");
  const auto imu_driver_topic = node.declare_parameter<std::string>(
    "imu_driver_topic", "/imu_driver/imu_central");
  enable_sdk_imu_ = imu_source == "sdk";
  if (!enable_sdk_imu_ && imu_source != "imu_driver") {
    RCLCPP_WARN(node.get_logger(), "Unknown imu_source '%s', using imu_driver.",
        imu_source.c_str());
  }

  ros_ = std::make_unique<RosInterface>();
  ros_->node = &node;
  ros_->body_height = node.create_publisher<std_msgs::msg::Int32>("/robot_body_height_state", 10);
  ros_->charge = node.create_publisher<std_msgs::msg::Int32>("/charge_manager_state", 10);
  if (!enable_sdk_imu_) {
    ros_->imu = node.create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS());
    ros_->imu_driver = node.create_subscription<sensor_msgs::msg::Imu>(
      imu_driver_topic, rclcpp::SensorDataQoS(),
      [publisher = ros_->imu](const sensor_msgs::msg::Imu & msg) {publisher->publish(msg);});
  }
  initializeSdk();
}

D1MaxBackend::D1MaxBackend(
  std::string host_ip, int host_port, bool auto_reconnect,
  int connect_timeout_ms, int reconnect_interval_ms,
  bool enable_sdk_imu, int64_t stand_target_gait)
: host_ip_(std::move(host_ip)), host_port_(host_port), auto_reconnect_(auto_reconnect),
  connect_timeout_ms_(connect_timeout_ms), reconnect_interval_ms_(reconnect_interval_ms),
  enable_sdk_imu_(enable_sdk_imu), stand_target_gait_(stand_target_gait)
{
  initializeSdk();
}

void D1MaxBackend::initializeSdk()
{
  robot_sdk::ConnectionConfig config;
  config.auto_reconnect = auto_reconnect_;
  config.connect_timeout_ms = connect_timeout_ms_;
  config.reconnect_interval_ms = reconnect_interval_ms_;
  client_ = std::make_unique<robot_sdk::SDKClient>(
    [this](const std::error_code &) {
      auto state = this->state();
      state.connected = false;
      state.control_owned = false;
      this->updateState(state);
        }, config, robot_sdk::TransportProtocol::Udp);
  data_callback_ = std::make_shared<DataCallback>(*this);
  control_callback_ = std::make_shared<ControlCallback>(*this);
  client_->SetDataCallback(data_callback_);
  client_->SetControlCallback(control_callback_);
}

D1MaxBackend::~D1MaxBackend()
{
  disconnect();
  // SDK callbacks refer to backend state. Stop the SDK before destroying it.
  client_.reset();
}

BackendResult D1MaxBackend::onVelocityCommand(double vx, double vy, double vyaw)
{
  command_vx_ = vx;
  command_vy_ = vy;
  command_yaw_ = vyaw;
  last_cmd_time_ = std::chrono::steady_clock::now();
  if (!state().control_owned) {return takeControl();}
  return {true, {}};
}

void D1MaxBackend::poll()
{
  // The core runs commands, polls, and services in one callback group for D1.
  // SDK state feedback is independent of that group.
  if (state().control_owned) {
    const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - last_cmd_time_);
    const bool stop = !velocityCommandAllowed() || age > cmd_vel_timeout_;
    const auto result = stop ? move(0, 0, 0) : move(command_vx_, command_vy_, command_yaw_);
    if (!result.success) {
      RCLCPP_WARN_THROTTLE(ros_->node->get_logger(), *ros_->node->get_clock(), 5000,
        "D1 Max Move failed: %s", result.message.c_str());
    }
  }
  std_msgs::msg::Int32 msg;
  msg.data = bodyHeightState();
  ros_->body_height->publish(msg);
  msg.data = chargeState();
  ros_->charge->publish(msg);
}

BackendResult D1MaxBackend::setGait(const std::string & name)
{
  using namespace d1_max_gait;
  static const std::map<std::string, int> names = {
    {"WALK", 0}, {"RUN", 3}, {"STAIR_SOLID", 6}, {"STAIR_ACC", 7}, {"STAIR45_ACC", 8},
    {"L_WALK", 32}, {"MOUNTAIN", 33}, {"SILENT", 34}, {"L_STAIR", 36}, {"STAIR", 6},
    {"CRAWL_WALK", CRAWL_WALK}, {"CRAWLWALK", CRAWL_WALK},
    {"CLIMB", CLIMB}, {"SLIM", SLIM}, {"DSB", DSB}};
  std::string gait = name;
  std::transform(gait.begin(), gait.end(), gait.begin(),
    [](unsigned char c) {return static_cast<char>(std::toupper(c));});
  const auto found = names.find(gait);
  if (found != names.end()) {return setGait(found->second);}
  return {false, "Unsupported D1 gait name or value."};
}

BackendResult D1MaxBackend::chargeCommand(const std::string & name)
{
  static const std::map<std::string, int> names = {
    {"START", 0}, {"STOP", 1}, {"QUERY", 3}, {"UNDOCK_START", 4}, {"UNDOCK_STOP", 5}};
  std::string charge = name;
  std::transform(charge.begin(), charge.end(), charge.begin(),
    [](unsigned char c) {return static_cast<char>(std::toupper(c));});
  const auto found = names.find(charge);
  return chargeCommand(found == names.end() ? -1 : found->second);
}

BackendResult D1MaxBackend::chargeCommand(int command)
{
  // Keep QUERY ordered with charge actions. Convert seconds with a bounded
  // multiplication to fit the SDK's signed millisecond argument.
  const auto milliseconds = [](int seconds) {
      return std::clamp(seconds, 1, std::numeric_limits<int>::max() / 1000) * 1000;
    };
  const int timeout = milliseconds(charge_task_confirmation_timeout_sec_);
  switch (command) {
    case 0: return startRecharge(timeout, milliseconds(charge_pile_connection_timeout_sec_));
    case 1: return stopRecharge(timeout);
    case 3: return {true, "D1 charge state=" + std::to_string(chargeState())};
    case 4: return startUndock(timeout);
    case 5: return stopUndock(timeout);
    default:
      return {false,
        "Unsupported D1 charge command. Use 0=START, 1=STOP, 3=QUERY, 4=UNDOCK_START, 5=UNDOCK_STOP."};
  }
}

BackendResult D1MaxBackend::fromError(const std::error_code & ec) const
{
  return {!ec, ec ? ec.message() : "OK"};
}

BackendResult D1MaxBackend::connect()
{
  auto ec = client_->Connect(host_ip_, std::to_string(host_port_), true);
  if (!ec) {
    auto state = this->state();
    state.connected = true;
    updateState(state);
        // The handshake completion does not guarantee that the robot's
        // command endpoint is ready in the same scheduling slice. The official
        // SDK examples configure sensors after the connection callback; mirror
        // that ordering and use synchronous writes so failures are observable.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (enable_sdk_imu_) {
      ec = client_->SetImuConfig(100, connect_timeout_ms_);
      if (ec) {
        auto state = this->state();
        state.connected = false;
        updateState(state);
        return fromError(ec);
      }
    }
    client_->SetMcConfig(true);
    client_->SetSpeedReportConfig(true, 50);
    client_->SetJointStateConfig(true);
  }
  return fromError(ec);
}

BackendResult D1MaxBackend::disconnect()
{
  if (!client_ || !client_->IsConnected()) {return {true, "Already disconnected."};}
  auto ec = client_->Disconnect(true);
  auto state = this->state();
  state.connected = false;
  state.control_owned = false;
  updateState(state);
  return fromError(ec);
}

BackendResult D1MaxBackend::takeControl()
{
  const auto result = fromError(client_->TakeControl(connect_timeout_ms_));
  if (result.success) {
    auto state = this->state();
    state.connected = true;
    state.control_owned = true;
    updateState(state);
  }
  return result;
}

BackendResult D1MaxBackend::releaseControl()
{
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!state_.control_owned) {
      return {true, "No active control session to release."};
    }
  }
  auto ec = client_->Move(0.0F, 0.0F, 0.0F, connect_timeout_ms_);
  if (ec) {return fromError(ec);}
  auto result = fromError(client_->ReleaseControl(connect_timeout_ms_));
  auto state = this->state();
  state.control_owned = false;
  updateState(state);
  return result;
}

BackendResult D1MaxBackend::move(double vx, double vy, double vyaw)
{
    // ROS uses SI units (m/s, rad/s), while SDK Move() expects normalized
    // percentages in [-1, 1]. Convert each axis using the active speed/gait
    // limits before calling the SDK.
  int gait;
  int speed_level;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gait = navigation_gait_;
    speed_level = speed_level_;
  }

  const bool stair = gait == 6 || gait == 7 || gait == 8 || gait == 36;
    // Special postures retain the low-speed scales. Stair uses its own measured
    // scales below; neither depends on the previous SetSpeed() setting.
  if (gait == d1_max_gait::CRAWL_WALK || gait == d1_max_gait::CLIMB ||
    gait == d1_max_gait::SLIM || gait == d1_max_gait::DSB)
  {
    speed_level = static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_SLOW);
  }

  double max_forward = 1.0;
  if (stair || speed_level == static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_MEDIUM)) {
    max_forward = 2.0;
  } else if (speed_level == static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_HIGH)) {
    max_forward = 3.0;
  }

  const double max_lateral = 0.5;
    // The yaw percentage scale shrinks with forward/back speed in medium
    // and high gear in normal/Gait modes. Stair always uses 1.5 rad/s per unit
    // SDK input. Use the magnitude of the clamped physical command, not the
    // normalized SDK percentage. Thresholds enter the faster band.
  const double forward_speed = std::min(std::abs(vx), max_forward);
  double max_yaw = 1.5;
  if (!stair && (speed_level == static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_MEDIUM) ||
    speed_level == static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_HIGH)))
  {
    if (forward_speed >= 1.0) {max_yaw = 1.0;}
    if (speed_level == static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_HIGH) &&
      forward_speed >= 2.0) {max_yaw = 0.5;}
  }

    // Clamp only SDK percentages. Actual Stair speed caps belong to the robot;
    // the conversion scales above are not additional physical speed limits.
  const auto normalize = [](double value, double limit) {
      if (limit <= 0.0) {return 0.0;}
      return std::max(-1.0, std::min(1.0, value / limit));
    };
  const float sdk_left_right = static_cast<float>(normalize(vy, max_lateral));
  const float sdk_forward_back = static_cast<float>(normalize(vx, max_forward));
  const float sdk_yaw = static_cast<float>(normalize(vyaw, max_yaw));
    // SDK order is left/right, forward/back, yaw; ROS order is x, y, yaw.
  return fromError(client_->Move(sdk_left_right, sdk_forward_back, sdk_yaw));
}

BackendResult D1MaxBackend::stand()
{
  switch (stand_target_gait_) {
    case 0: case 3: case 32: case 33: case 34: case 36:
      break;
    default:
      return {false, "Invalid D1 stand_target_gait=" + std::to_string(stand_target_gait_) +
        "; expected WALK(0), RUN(3), L_WALK(32), MOUNTAIN(33), SILENT(34), or L_STAIR(36)."};
  }
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}

  auto status = [this]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return motion_status_;
    };
  auto wait_status = [this, &status](std::initializer_list<int> targets, int timeout_ms) {
      std::unique_lock<std::mutex> lock(mutex_);
      return motion_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&]() {
                 return std::find(targets.begin(), targets.end(), motion_status_) != targets.end();
        });
    };
  const auto is_general = [](int s) {
      return s == static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_WALK) ||
             s == static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_BALANCE_STAND) ||
             s == static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_GAIT);
    };

  int current = status();
  if (current == static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_LOCKED)) {
    auto ec = client_->SoftEmergencyStop(false, connect_timeout_ms_);
    if (ec) {return fromError(ec);}
    if (!wait_status({static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_LIE_DOWN),
        static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_STAND_UP),
        static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_WALK)},
                         connect_timeout_ms_))
    {
      return {false, "Timeout recovering from D1 soft emergency stop."};
    }
    current = status();
  }

  auto control = takeControl();
  if (!control.success) {return control;}

    // Stop any active command stream before changing posture. The SDK does not
    // expose a separate stopped MotionStatus, so allow the controller one
    // reporting interval to settle after a zero command.
  if (!is_general(current) ||
    current == static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_WALK))
  {
    auto ec = client_->Move(0.0F, 0.0F, 0.0F, connect_timeout_ms_);
    if (ec) {return fromError(ec);}
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
  }

  current = status();
  if (!is_general(current)) {
    std::error_code ec;
    if (current == static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_LIE_DOWN)) {
      ec = client_->StandUp(connect_timeout_ms_);
    } else {
      ec = client_->BalanceStandUp(connect_timeout_ms_);
    }
    if (ec) {return fromError(ec);}
    if (!wait_status({static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_WALK),
        static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_BALANCE_STAND),
        static_cast<int>(robot_sdk::MotionStatus::MOTION_STATUS_GAIT)},
                         connect_timeout_ms_))
    {
      return {false, "Timeout waiting for D1 stand completion."};
    }
  }

  const auto gait_result = setGait(static_cast<int>(stand_target_gait_));
  if (!gait_result.success) {return gait_result;}
  return {true, "D1 Max is ready in gait " + std::to_string(stand_target_gait_) + "."};
}

BackendResult D1MaxBackend::lie()
{
  using robot_sdk::MotionStatus;
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}

  const int lie_down = static_cast<int>(MotionStatus::MOTION_STATUS_LIE_DOWN);
  const int crawl = static_cast<int>(MotionStatus::MOTION_STATUS_CRAWL);
  const int crawl_walk = static_cast<int>(MotionStatus::MOTION_STATUS_CRAWL_WALK);
  const int walk = static_cast<int>(MotionStatus::MOTION_STATUS_WALK);
  const int balance_stand = static_cast<int>(MotionStatus::MOTION_STATUS_BALANCE_STAND);
  const int gait = static_cast<int>(MotionStatus::MOTION_STATUS_GAIT);
  const int locked = static_cast<int>(MotionStatus::MOTION_STATUS_LOCKED);

  auto status = [this]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return motion_status_;
    };
  auto wait_status = [this](std::initializer_list<int> targets, int timeout_ms) {
      std::unique_lock<std::mutex> lock(mutex_);
      return motion_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&]() {
                 return std::find(targets.begin(), targets.end(), motion_status_) != targets.end();
        });
    };
  auto wait_or_report = [&](std::initializer_list<int> targets, const char *description) {
      if (wait_status(targets, connect_timeout_ms_)) {return BackendResult{true, "OK"};}
      return BackendResult{false, std::string("Timeout waiting for D1 ") + description + "."};
    };

  int current = status();
  if (current == lie_down) {return {true, "D1 Max is already lying down."};}

    // A locked robot cannot accept posture commands. Release the soft stop and
    // wait until the SDK reports a commandable state before taking control.
  if (current == locked) {
    auto result = fromError(client_->SoftEmergencyStop(false, connect_timeout_ms_));
    if (!result.success) {return result;}
    if (!wait_status({lie_down, walk, balance_stand, gait, crawl, crawl_walk},
                         connect_timeout_ms_))
    {
      return {false, "Timeout recovering from D1 soft emergency stop."};
    }
    current = status();
    if (current == lie_down) {return {true, "D1 Max is already lying down."};}
  }

  auto control = takeControl();
  if (!control.success) {return control;}

    // Stop locomotion first. CRAWL_WALK and the platform-specific modes may
    // continue their current action until a zero velocity is received.
  const bool locomotion = current == walk || current == crawl_walk ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_STAIR) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_CLIMB) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_SLIM) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_DSB) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_SK_WALK);
  if (locomotion) {
    auto result = fromError(client_->Move(0.0F, 0.0F, 0.0F, connect_timeout_ms_));
    if (!result.success) {return result;}
        // There is no separate STOPPED status in RobotSDK; wait for a stable
        // posture/mode report rather than assuming the command completed.
    if (!wait_status({walk, balance_stand, gait, crawl, crawl_walk,
        static_cast<int>(MotionStatus::MOTION_STATUS_STAIR),
        static_cast<int>(MotionStatus::MOTION_STATUS_CLIMB),
        static_cast<int>(MotionStatus::MOTION_STATUS_SLIM),
        static_cast<int>(MotionStatus::MOTION_STATUS_DSB),
        static_cast<int>(MotionStatus::MOTION_STATUS_SK_WALK)},
                         connect_timeout_ms_))
    {
      return {false, "Timeout waiting for D1 motion to stop."};
    }
        // RobotSDK has no STOPPED status. A short settle period lets the
        // controller consume the zero command before the exit action below.
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    current = status();
  }

    // Special action modes have no generic cancel operation in RobotSDK 0.2.1.
    // Return to the general gait and wait for its acknowledgement first.
  const bool special = current == static_cast<int>(MotionStatus::MOTION_STATUS_STAIR) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_CLIMB) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_SLIM) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_DSB) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_POS_CONTROL) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_SK_WALK) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_SAND);
  if (special) {
    auto result = fromError(client_->Gait(connect_timeout_ms_));
    if (!result.success) {return result;}
    auto wait = wait_or_report({gait, walk, balance_stand}, "general gait");
    if (!wait.success) {return wait;}
    current = status();
  }

    // The D1 performs a controlled lie-down most naturally from crawl mode.
    // Stand or general gait states therefore pass through Crawl first.
  if (current != crawl) {
    auto result = fromError(client_->Crawl(connect_timeout_ms_));
    if (!result.success) {return result;}
    auto wait = wait_or_report({crawl}, "crawl posture");
    if (!wait.success) {return wait;}
  }

    // Crawl status marks the requested posture, but the controller may still
    // be settling the body and legs. Keep the robot in crawl mode for a full
    // stabilization window before issuing the lie-down action.
  std::this_thread::sleep_for(std::chrono::seconds(2));

  auto result = fromError(client_->LieDown(connect_timeout_ms_));
  if (!result.success) {return result;}
  auto wait = wait_or_report({lie_down}, "lie-down completion");
  if (!wait.success) {return wait;}
  return {true, "D1 Max is lying down."};
}

BackendResult D1MaxBackend::softEstop(bool enabled)
{
  return fromError(client_->SoftEmergencyStop(enabled, connect_timeout_ms_));
}

BackendResult D1MaxBackend::setMode(int mode)
{
  (void)mode;
  return {false, "RobotSDK-0.2.1 removed SetMode; use a dedicated D1 posture command."};
}

BackendResult D1MaxBackend::setGait(int gait)
{
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}

  using robot_sdk::MotionStatus;
  const bool general = gait == 0 || gait == 3 || gait == 32 || gait == 33 || gait == 34;
  const bool stair = gait == 6 || gait == 7 || gait == 8 || gait == 36;
  const bool special = gait == d1_max_gait::CRAWL_WALK || gait == d1_max_gait::CLIMB ||
    gait == d1_max_gait::SLIM || gait == d1_max_gait::DSB;
  if (!general && !stair && !special) {
    return {false, "Unsupported D1 gait. Supported: WALK(0), RUN(3), L_WALK(32), "
      "MOUNTAIN(33), SILENT(34), STAIR_SOLID(6), STAIR_ACC(7), "
      "STAIR45_ACC(8), L_STAIR(36), CRAWL_WALK(100), CLIMB(101), "
      "SLIM(102), DSB(103)."};
  }

  auto control = takeControl();
  if (!control.success) {return control;}
  auto status = [this]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return motion_status_;
    };
  auto wait_status = [this](std::initializer_list<int> targets, int timeout_ms) {
      std::unique_lock<std::mutex> lock(mutex_);
      return motion_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&]() {
                 return std::find(targets.begin(), targets.end(), motion_status_) != targets.end();
        });
    };
  const int current = status();
  if (current == static_cast<int>(MotionStatus::MOTION_STATUS_WALK) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_GAIT) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_BALANCE_STAND) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_CRAWL_WALK) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_CLIMB) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_SLIM) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_DSB) ||
    current == static_cast<int>(MotionStatus::MOTION_STATUS_STAIR))
  {
    auto stop = fromError(client_->Move(0.0F, 0.0F, 0.0F, connect_timeout_ms_));
    if (!stop.success) {return stop;}
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  std::error_code ec;
  if (special) {
    MotionStatus target = MotionStatus::MOTION_STATUS_UNKNOWN;
    const char *posture_name = "";
    switch (gait) {
      case d1_max_gait::CRAWL_WALK:
        ec = client_->CrawlWalk(connect_timeout_ms_);
        target = MotionStatus::MOTION_STATUS_CRAWL_WALK;
        posture_name = "CrawlWalk";
        break;
      case d1_max_gait::CLIMB:
        ec = client_->Climb(connect_timeout_ms_);
        target = MotionStatus::MOTION_STATUS_CLIMB;
        posture_name = "Climb";
        break;
      case d1_max_gait::SLIM:
        ec = client_->Slim(connect_timeout_ms_);
        target = MotionStatus::MOTION_STATUS_SLIM;
        posture_name = "Slim";
        break;
      case d1_max_gait::DSB:
        ec = client_->DSB(connect_timeout_ms_);
        target = MotionStatus::MOTION_STATUS_DSB;
        posture_name = "DSB";
        break;
    }
    if (ec) {return fromError(ec);}
    if (!wait_status({static_cast<int>(target)}, connect_timeout_ms_)) {
      return {false, std::string("Timeout waiting for D1 ") + posture_name + " posture."};
    }
  } else if (stair) {
    ec = client_->Stair(connect_timeout_ms_);
    if (ec) {return fromError(ec);}
    if (!wait_status({static_cast<int>(MotionStatus::MOTION_STATUS_STAIR)},
                         connect_timeout_ms_))
    {
      return {false, "Timeout waiting for D1 stair mode."};
    }
  } else if (gait == 32 || gait == 33) {
    ec = client_->Gait(connect_timeout_ms_);
    if (ec) {return fromError(ec);}
    if (!wait_status({static_cast<int>(MotionStatus::MOTION_STATUS_GAIT),
        static_cast<int>(MotionStatus::MOTION_STATUS_WALK),
        static_cast<int>(MotionStatus::MOTION_STATUS_BALANCE_STAND)},
                         connect_timeout_ms_))
    {
      return {false, "Timeout waiting for D1 Gait posture."};
    }
    const auto speed = gait == 32 ? robot_sdk::SpeedLevel::SPEED_LEVEL_MEDIUM :
      robot_sdk::SpeedLevel::SPEED_LEVEL_HIGH;
    auto speed_result = setSpeed(static_cast<int>(speed));
    if (!speed_result.success) {return speed_result;}
  } else {
        // SetSpeed() does not leave Gait/Stair or another special posture.
        // StandUp() selects normal locomotion and must finish in WALK.
    auto sequence = [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        return robot_state_sequence_;
      };
    if (status() != static_cast<int>(MotionStatus::MOTION_STATUS_WALK)) {
      const auto before_stand = sequence();
      ec = client_->StandUp(connect_timeout_ms_);
      if (ec) {return fromError(ec);}
      std::unique_lock<std::mutex> lock(mutex_);
      if (!motion_cv_.wait_for(lock, std::chrono::milliseconds(connect_timeout_ms_), [&]() {
          return robot_state_sequence_ > before_stand &&
                 motion_status_ == static_cast<int>(MotionStatus::MOTION_STATUS_WALK);
                }))
      {
        return {false, "Timeout waiting for D1 normal WALK posture after StandUp."};
      }
    }
    int speed = static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_MEDIUM);
    if (gait == 0) {
      speed = static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_SLOW);
    } else if (gait == 3) {
      speed = static_cast<int>(robot_sdk::SpeedLevel::SPEED_LEVEL_HIGH);
    }
        // A synchronous SDK return confirms sending, not application. Require
        // fresh RobotState feedback for both posture and speed before committing
        // the bridge gait or the velocity normalization scale.
    const auto before_speed = sequence();
    ec = client_->SetSpeed(speed, connect_timeout_ms_);
    if (ec) {return fromError(ec);}
    std::unique_lock<std::mutex> lock(mutex_);
    if (!motion_cv_.wait_for(lock, std::chrono::milliseconds(connect_timeout_ms_), [&]() {
        return robot_state_sequence_ > before_speed &&
               motion_status_ == static_cast<int>(MotionStatus::MOTION_STATUS_WALK) &&
               reported_speed_level_ == speed;
            }))
    {
      return {false, "Timeout waiting for D1 normal WALK posture and speed level feedback."};
    }
    speed_level_ = speed;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    navigation_gait_ = gait;
    state_.mode = gait;
  }
  return {true, "D1 gait changed successfully."};
}

BackendResult D1MaxBackend::setSpeed(int speed_level)
{
  if (speed_level < 1 || speed_level > 3) {return {false, "Speed must be 1, 2 or 3."};}
  const auto result = fromError(client_->SetSpeed(speed_level, connect_timeout_ms_));
  if (result.success) {
    std::lock_guard<std::mutex> lock(mutex_);
    speed_level_ = speed_level;
  }
  return result;
}

BackendResult D1MaxBackend::startRecharge(
  int confirmation_timeout_ms,
  int pile_connection_timeout_ms)
{
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (!motion_cv_.wait_for(lock,
        std::chrono::milliseconds(std::max(1, pile_connection_timeout_ms)), [&] {
        return charging_pile_connected_ &&
               last_basic_state_time_ != std::chrono::steady_clock::time_point{} &&
               std::chrono::steady_clock::now() - last_basic_state_time_ < std::chrono::seconds(5);
            }))
    {
      return {false,
        "Timed out waiting for D1 charging pile connection; recharge was not started."};
    }
  }
  if (!client_->IsConnected()) {return {false, "D1 SDK is not connected."};}
  auto control = takeControl();
  if (!control.success) {return control;}
  auto stop = fromError(client_->Move(0.0F, 0.0F, 0.0F, connect_timeout_ms_));
  if (!stop.success) {return stop;}
  uint64_t sequence;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    charge_exit_confirmed_ = false;
    sequence = task_state_sequence_;
  }
  const auto start = fromError(client_->StartRechargeTask(connect_timeout_ms_));
  if (!start.success) {return start;}
  return waitForRechargeStarted(sequence, confirmation_timeout_ms);
}

BackendResult D1MaxBackend::stopRecharge(int confirmation_timeout_ms)
{
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}
  uint64_t sequence;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool recharge_active = task_type_ == static_cast<int>(robot_sdk::TaskType::RECHARGING) &&
      (task_status_ == static_cast<int>(robot_sdk::TaskStatus::STARTING) ||
      task_status_ == static_cast<int>(robot_sdk::TaskStatus::RUNNING));
    if (!recharge_active) {
      return {false, "D1 recharge task is not active; stop command was not sent."}
      ;
    }
    undock_required_ = true;
    sequence = task_state_sequence_;
  }
  const auto stop = fromError(client_->StopRechargeTask(connect_timeout_ms_));
  if (!stop.success) {return stop;}
  return waitForRechargeStopped(sequence, confirmation_timeout_ms);
}

void D1MaxBackend::logChargeState(const char *phase) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto age_ms = last_basic_state_time_ == std::chrono::steady_clock::time_point{} ? -1LL :
  static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - last_basic_state_time_).count());
  std::fprintf(stderr,
        "[D1 charge] %s: task_type=%d task_status=%d task_error=%u task_seq=%llu "
        "undock_success_seq=%llu undock_failure_seq=%llu pile_bluetooth_connected=%d charging=%d "
        "basic_age_ms=%lld motion=%d machine=%d battery1_status=%d battery2_status=%d\n",
        phase, task_type_, task_status_, static_cast<unsigned>(task_error_code_),
        static_cast<unsigned long long>(task_state_sequence_),
        static_cast<unsigned long long>(undock_success_sequence_),
        static_cast<unsigned long long>(undock_failure_sequence_),
        charging_pile_connected_, isChargingLocked(), age_ms, motion_status_, machine_status_,
        battery1_power_supply_status_, battery2_power_supply_status_);
}

BackendResult D1MaxBackend::startUndock(int confirmation_timeout_ms)
{
  logChargeState("startUndock entry");
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(std::max(1, confirmation_timeout_ms));
  const auto remaining_timeout_ms = [&deadline]() {
      return std::max(1, static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count()));
    };
  bool recharge_active = false;
  bool undock_active = false;
  bool undock_succeeded = false;
  uint64_t undock_sequence = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recharge_active = task_type_ == static_cast<int>(robot_sdk::TaskType::RECHARGING) &&
      (task_status_ == static_cast<int>(robot_sdk::TaskStatus::STARTING) ||
      task_status_ == static_cast<int>(robot_sdk::TaskStatus::RUNNING));
    undock_active = task_type_ == static_cast<int>(robot_sdk::TaskType::UNDOCK) &&
      (task_status_ == static_cast<int>(robot_sdk::TaskStatus::STARTING) ||
      task_status_ == static_cast<int>(robot_sdk::TaskStatus::RUNNING));
    undock_sequence = task_state_sequence_;
    undock_succeeded = task_type_ == static_cast<int>(robot_sdk::TaskType::UNDOCK) &&
      task_status_ == static_cast<int>(robot_sdk::TaskStatus::SUCCESS) &&
      undock_success_sequence_ > 0;
    if (undock_succeeded) {undock_sequence = undock_success_sequence_ - 1;}
    if (recharge_active || undock_active || isChargingLocked()) {undock_required_ = true;}
  }
    // A caller may retry after its own timeout while the SDK is still
    // undocking. Join that task; never issue a second StartUnDockTask.
  if (undock_active) {
    std::fprintf(stderr, "[D1 charge] branch=join_undock active=%d succeeded=%d\n",
                     undock_active, undock_succeeded);
    return waitForUndockCompleted(undock_sequence, remaining_timeout_ms());
  }
  if (recharge_active) {
    std::fprintf(stderr, "[D1 charge] branch=stop_active_recharge; calling stopRecharge\n");
        // Unified UNDOCK_START is an exit operation: stop charging first,
        // then start the physical undock task.
    const auto stop = stopRecharge(remaining_timeout_ms());
    std::fprintf(stderr, "[D1 charge] stopRecharge returned success=%d reason=%s\n",
                     stop.success, stop.message.c_str());
    if (!stop.success) {return stop;}
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool fresh = last_basic_state_time_ != std::chrono::steady_clock::time_point{} &&
    std::chrono::steady_clock::now() - last_basic_state_time_ < std::chrono::seconds(5);
    if (!fresh) {return {false, "D1 charge exit requires fresh SDK robot telemetry."};}
        // Bluetooth disconnection satisfies the charge-side condition, but
        // only after active SDK tasks above have completed or stopped.
    if (chargeExitStateConfirmedLocked() && canSkipUndockLocked() &&
      (!charging_pile_connected_ || !undock_required_))
    {
      undock_required_ = false;
      charge_exit_confirmed_ = true;
      undock_success_sequence_ = 0;
      std::fprintf(stderr, "[D1 charge] branch=already_exited; no SDK undock command\n");
      return {true, "D1 charge exit confirmed; no undock task needed."};
    }
    if (!undock_required_) {
      return {false, "D1 battery charge status is unconfirmed; no undock task was sent."}
      ;
    }
  }
  if (undock_succeeded) {
    std::lock_guard<std::mutex> lock(mutex_);
        // A new charging session must not reuse an old undock SUCCESS.
    undock_succeeded = !isChargingLocked();
  }
  if (undock_succeeded) {
    return waitForUndockCompleted(undock_sequence, remaining_timeout_ms());
  }
  std::fprintf(stderr, "[D1 charge] branch=physical_undock; calling takeControl\n");
  auto control = takeControl();
  if (!control.success) {return control;}
  uint64_t sequence;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    undock_required_ = true;
    charge_exit_confirmed_ = false;
    sequence = task_state_sequence_;
  }
  std::fprintf(stderr, "[D1 charge] calling SDK StartUnDockTask timeout_ms=%d\n",
      connect_timeout_ms_);
  const auto start = fromError(client_->StartUnDockTask(connect_timeout_ms_));
  std::fprintf(stderr, "[D1 charge] SDK StartUnDockTask returned success=%d reason=%s\n",
                 start.success, start.message.c_str());
  if (!start.success) {return start;}
  return waitForUndockCompleted(sequence, remaining_timeout_ms());
}

BackendResult D1MaxBackend::stopUndock(int confirmation_timeout_ms)
{
  if (!client_ || !client_->IsConnected()) {return {false, "D1 SDK is not connected."};}
  uint64_t sequence;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sequence = task_state_sequence_;
  }
  const auto stop = fromError(client_->StopUnDockTask(connect_timeout_ms_));
  if (!stop.success) {return stop;}
  return waitForUndockStopped(sequence, confirmation_timeout_ms);
}

bool D1MaxBackend::isChargingLocked() const
{
  const int charging = static_cast<int>(robot_sdk::PowerSupplyStatus::CHARGING);
  return (battery1_present_ && battery1_power_supply_status_ == charging) ||
         (battery2_present_ && battery2_power_supply_status_ == charging);
}

bool D1MaxBackend::chargeExitStateConfirmedLocked() const
{
  if (last_basic_state_time_ == std::chrono::steady_clock::time_point{} ||
    std::chrono::steady_clock::now() - last_basic_state_time_ >= std::chrono::seconds(5))
  {
    return false;
  }
    // The SDK's pile flag is only the Bluetooth link, not physical docking.
    // A disconnected link is already sufficient for the exit handoff.
  if (!charging_pile_connected_) {return true;}
    // Once the current UNDOCK task has succeeded, the only charge-side
    // blocker is an explicit CHARGING report. UNKNOWN battery status must not
    // keep navigation blocked when no battery reports that it is charging.
  return !isChargingLocked();
}

bool D1MaxBackend::canSkipUndockLocked() const
{
  if (!charging_pile_connected_) {return true;}
    // Before an UNDOCK task has run, a connected pile and UNKNOWN battery
    // status are insufficient evidence to skip the physical exit command.
  const auto not_charging = [](int status) {
      return status == static_cast<int>(robot_sdk::PowerSupplyStatus::DISCHARGING) ||
             status == static_cast<int>(robot_sdk::PowerSupplyStatus::FULL);
    };
  return (battery1_present_ || battery2_present_) &&
         (!battery1_present_ || not_charging(battery1_power_supply_status_)) &&
         (!battery2_present_ || not_charging(battery2_power_supply_status_));
}

BackendResult D1MaxBackend::waitForRechargeStarted(uint64_t min_sequence, int timeout_ms)
{
  using robot_sdk::TaskStatus;
  using robot_sdk::TaskType;
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(std::max(1, timeout_ms));
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    const bool new_task_state = task_state_sequence_ > min_sequence &&
      task_type_ == static_cast<int>(TaskType::RECHARGING);
    if (new_task_state && task_status_ == static_cast<int>(TaskStatus::FAILURE)) {
      return {false, "D1 recharge task failed, error_code=" + std::to_string(task_error_code_)};
    }
    const bool task_active = task_status_ == static_cast<int>(TaskStatus::STARTING) ||
      task_status_ == static_cast<int>(TaskStatus::RUNNING);
    const bool fresh = last_basic_state_time_ != std::chrono::steady_clock::time_point{} &&
    std::chrono::steady_clock::now() - last_basic_state_time_ < std::chrono::seconds(5);
    if (new_task_state && task_active && fresh && isChargingLocked()) {
      return {true, "D1 battery charging is confirmed."};
    }
    if (motion_cv_.wait_until(lock, deadline) == std::cv_status::timeout) {
      break;
    }
  }
  return {false, "Timed out waiting for D1 battery charging confirmation."};
}

BackendResult D1MaxBackend::waitForRechargeStopped(uint64_t min_sequence, int timeout_ms)
{
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(std::max(1, timeout_ms));
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    if (recharge_stopped_sequence_ > min_sequence) {
      return {true, "D1 recharge task stopped."};
    }
    if (motion_cv_.wait_until(lock, deadline) == std::cv_status::timeout) {break;}
  }
  return {false, "Timed out waiting for D1 recharge task to stop."};
}

BackendResult D1MaxBackend::waitForUndockCompleted(uint64_t min_sequence, int timeout_ms)
{
  std::fprintf(stderr,
      "[D1 charge] waiting for undock SUCCESS + charge exit: min_seq=%llu timeout_ms=%d\n",
                 static_cast<unsigned long long>(min_sequence), timeout_ms);
  logChargeState("undock wait entry");
  const auto started = std::chrono::steady_clock::now();
  const auto deadline = started +
    std::chrono::milliseconds(std::max(1, timeout_ms));
  auto next_report = started + std::chrono::seconds(5);
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    if (undock_failure_sequence_ > min_sequence) {
      std::fprintf(stderr, "[D1 charge] undock wait failed: error=%u\n",
                         static_cast<unsigned>(undock_failure_error_code_));
      return {false, "D1 undock task failed, error_code=" +
        std::to_string(undock_failure_error_code_)};
    }
    if (undock_success_sequence_ > min_sequence &&
      last_basic_state_time_ >= std::max(started, undock_success_time_) &&
      chargeExitStateConfirmedLocked())
    {
      undock_required_ = false;
      charge_exit_confirmed_ = true;
            // This terminal event has completed its handoff. A later charge
            // session must not reuse it to skip its own physical undock.
      undock_success_sequence_ = 0;
      std::fprintf(stderr, "[D1 charge] undock wait complete: SDK SUCCESS + fresh charge exit\n");
      return {true, "D1 undock task completed and charge exit confirmed."};
    }
    if (std::chrono::steady_clock::now() >= next_report) {
      const auto age_ms = last_basic_state_time_ == std::chrono::steady_clock::time_point{} ? -1LL :
      static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - last_basic_state_time_).count());
      std::fprintf(stderr,
                "[D1 charge] undock wait pending: success_seq=%llu min_seq=%llu pile_bluetooth_connected=%d "
                "charging=%d basic_age_ms=%lld basic_after_wait=%d task_type=%d task_status=%d\n",
                static_cast<unsigned long long>(undock_success_sequence_),
                static_cast<unsigned long long>(min_sequence), charging_pile_connected_,
          isChargingLocked(),
                age_ms, last_basic_state_time_ >= started, task_type_, task_status_);
      next_report = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    }
    if (motion_cv_.wait_until(lock, deadline) == std::cv_status::timeout) {break;}
  }
  lock.unlock();
  logChargeState("undock wait timeout");
  return {false, "Timed out waiting for D1 undock SUCCESS and charge exit confirmation."};
}

BackendResult D1MaxBackend::waitForUndockStopped(uint64_t min_sequence, int timeout_ms)
{
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(std::max(1, timeout_ms));
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    if (undock_stopped_sequence_ > min_sequence) {
      return {true, "D1 undock task stopped."};
    }
    if (motion_cv_.wait_until(lock, deadline) == std::cv_status::timeout) {break;}
  }
  return {false, "Timed out waiting for D1 undock task to stop."};
}

int D1MaxBackend::chargeState() const
{
    // X30-compatible values: 0=idle, 1=task running, 2=charging,
    // 4=task failure. D1 task details remain available through SDK logs.
  std::lock_guard<std::mutex> lock(mutex_);
  using robot_sdk::TaskStatus;
  using robot_sdk::TaskType;
    // Use the same confirmed handoff condition as command 4. In particular,
    // disconnected pile Bluetooth can coexist with a retained CHARGING bit.
    // New SDK charge/undock activity or contradictory telemetry invalidates it.
  if (charge_exit_confirmed_ && chargeExitStateConfirmedLocked()) {return 0;}
    // SDK can retain the last task's failure after a confirmed charge exit.
  if (undock_required_ && task_status_ == static_cast<int>(TaskStatus::FAILURE)) {return 4;}
  if (task_type_ == static_cast<int>(TaskType::UNDOCK) &&
    (task_status_ == static_cast<int>(TaskStatus::STARTING) ||
    task_status_ == static_cast<int>(TaskStatus::RUNNING))) {return 3;}
  if (isChargingLocked()) {return 2;}
  if (task_type_ == static_cast<int>(TaskType::RECHARGING)) {
    if (task_status_ == static_cast<int>(TaskStatus::STARTING) ||
      task_status_ == static_cast<int>(TaskStatus::RUNNING)) {return 1;}
  }
  return 0;
}

bool D1MaxBackend::velocityCommandAllowed() const
{
  using robot_sdk::MotionStatus;
  std::lock_guard<std::mutex> lock(mutex_);
  switch (static_cast<MotionStatus>(motion_status_)) {
    case MotionStatus::MOTION_STATUS_WALK:
    case MotionStatus::MOTION_STATUS_BALANCE_STAND:
    case MotionStatus::MOTION_STATUS_GAIT:
    case MotionStatus::MOTION_STATUS_CRAWL_WALK:
    case MotionStatus::MOTION_STATUS_CLIMB:
    case MotionStatus::MOTION_STATUS_SLIM:
    case MotionStatus::MOTION_STATUS_DSB:
    case MotionStatus::MOTION_STATUS_STAIR:
      return true;
    default:
      return false;
  }
}

int D1MaxBackend::bodyHeightState() const
{
  using robot_sdk::MotionStatus;
  std::lock_guard<std::mutex> lock(mutex_);
    // Match X30's public convention: -1 is crawl, 0 is normal. RobotSDK
    // does not report HighLowStance feedback, so low/high in-place stance is
    // intentionally represented as normal unless the robot is in Crawl mode.
  return (motion_status_ == static_cast<int>(MotionStatus::MOTION_STATUS_CRAWL) ||
         motion_status_ == static_cast<int>(MotionStatus::MOTION_STATUS_CRAWL_WALK)) ? -1 : 0;
}

BackendState D1MaxBackend::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void D1MaxBackend::setStateCallback(StateCallback callback)
{
  std::lock_guard<std::mutex> lock(mutex_);
  state_callback_ = std::move(callback);
}

void D1MaxBackend::setImuCallback(ImuCallback callback)
{
  std::lock_guard<std::mutex> lock(mutex_); imu_callback_ = std::move(callback);
}
void D1MaxBackend::setOdometryCallback(OdometryCallback callback)
{
  std::lock_guard<std::mutex> lock(mutex_); odom_callback_ = std::move(callback);
}
void D1MaxBackend::setJointCallback(JointCallback callback)
{
  std::lock_guard<std::mutex> lock(mutex_); joint_callback_ = std::move(callback);
}
void D1MaxBackend::setFaultCallback(FaultCallback callback)
{
  std::lock_guard<std::mutex> lock(mutex_); fault_callback_ = std::move(callback);
}

void D1MaxBackend::updateState(const BackendState & state)
{
  StateCallback callback;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = state;
    callback = state_callback_;
  }
  if (callback) {callback(state);}
}

}  // namespace nav_bridge

PLUGINLIB_EXPORT_CLASS(nav_bridge::D1MaxBackend, nav_bridge::RobotBackend)
