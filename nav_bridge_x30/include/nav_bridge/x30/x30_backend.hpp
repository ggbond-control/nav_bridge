#pragma once

/// @file x30_backend.hpp
/// @brief 绝影X30后端 — 基于UDP模拟手柄轴指令

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <utility>

#include "nav_bridge/x30/action_executor.hpp"
#include "nav_bridge_core/robot_backend.hpp"
#include "nav_bridge/x30/robot_state_store.hpp"
#include "nav_bridge/x30/udp_transport.hpp"
#include "nav_bridge/x30/x30_protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_2d_overlay_msgs/msg/overlay_text.hpp"
#include "std_msgs/msg/int32.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace nav_bridge
{

class X30Backend final : public RobotBackend {
public:
  X30Backend() = default;
  ~X30Backend() override;

  void configure(rclcpp::Node & node) override;
  BackendCapabilities capabilities() const override;
  std::optional<std::chrono::milliseconds> pollPeriod() const override;
  void poll() override;
  size_t velocityQueueDepth() const override {return 10;}
  bool serializeRosCallbacks() const override {return true;}

  BackendResult connect() override;
  BackendResult disconnect() override;
  BackendResult takeControl() override;
  BackendResult releaseControl() override;
  BackendResult move(double vx, double vy, double vyaw) override;
  BackendResult stand() override;
  BackendResult lie() override;
  BackendResult softEstop(bool enabled) override;
  BackendResult setMode(int) override {return {false, "X30 mode API is not mapped."};}
  BackendResult setSpeed(int) override {return {false, "X30 speed-level API is not mapped."};}
  BackendResult setGait(int gait) override;
  BackendResult setGait(const std::string & gait) override;
  BackendResult setBodyHeight(int32_t height) override;
  BackendResult setBodyHeight(const std::string & height) override;
  BackendResult chargeCommand(int command) override;
  BackendResult chargeCommand(const std::string & command) override;
  void submitChargeCommand(const ChargeCommandValue & value, ResultCallback complete) override;
  BackendState state() const override;
  void setStateCallback(StateCallback callback) override {state_callback_ = std::move(callback);}
  void setImuCallback(ImuCallback callback) override {imu_callback_ = std::move(callback);}
  void setOdometryCallback(OdometryCallback callback) override
  {
    odom_callback_ = std::move(callback);
  }
  void setJointCallback(JointCallback) override {}
  void setFaultCallback(FaultCallback) override {}
  void setBatteryCallback(BatteryCallback callback) override
  {
    battery_callback_ = std::move(callback);
  }

private:
  void shutdown();
  void sendVelocityCommand(double vx, double vy, double vyaw);
  void sendGaitCommand(uint32_t gait_cmd_code);
  rclcpp::Logger get_logger() const {return node_->get_logger();}
  rclcpp::Clock::SharedPtr get_clock() const {return node_->get_clock();}

  struct ControlPulse
  {
    bool session_started{false};
    bool session_stopped{false};
    bool send_heartbeat{false};
    bool send_query{false};
    bool send_zero_velocity{false};
    bool active{false};
  };

  struct ChargeCommandResult
  {
    bool success{false};
    uint16_t charge_state{x30_protocol::CHARGE_STATE_IDLE};
    std::string state_name{"idle"};
    std::string message;
  };

    // ===================== UDP 通信 =====================
  UdpTransport motion_udp_;     ///< 与103运动主机通信
  UdpTransport percept_udp_;    ///< 与105感知主机通信 (可选)

  std::thread recv_thread_;
  std::thread charge_recv_thread_;
  std::thread charge_query_thread_;
  std::atomic<bool> running_{false};
  void receiveLoop();

    // ===================== 数据解析 & 发布 =====================
  void applyControlActions(const ControlPulse & actions);
  void acquireControl();
  bool releaseControlOwnership();
  void warmupControl(int warmup_ms, int pulse_ms);
  bool isControlInputFresh(std::chrono::steady_clock::time_point now) const;
  ControlPulse evaluateControlPulse(
    std::chrono::steady_clock::time_point now,
    bool force_heartbeat);
  ActionResult executeActionWithCmdVelSuppressed(
    const char *action_name,
    const std::function<ActionResult()> & action);
  void enterCmdVelSuppression(const char *action_name);
  void exitCmdVelSuppression(const char *action_name);
  bool isCmdVelSuppressed() const;
  bool isCmdVelForwardingAllowed() const;
  bool isSupportedNavigationGait(uint8_t gait) const;
  bool isCrawlCompatibleGait(uint8_t gait) const;
  bool isBodyHeightSwitchAllowedGait(uint8_t gait) const;
  bool isCmdVelCompatibleState(uint8_t basic_state, uint8_t gait_state) const;
  bool waitForCmdVelCompatibleState(int timeout_ms) const;
  ActionResult setNavigationGait(uint8_t gait);
  ActionResult setX30BodyHeight(int32_t requested_height_value);
  bool sendChargeVelocitySource(int32_t source);
  bool sendChargeCommand(uint32_t code, int32_t value);
  bool waitForChargeResponseFor(
    uint64_t previous_seq, std::chrono::milliseconds timeout,
    uint16_t & out_state);
  bool ensureManualMode(
    const char *reason, std::chrono::steady_clock::time_point deadline =
    std::chrono::steady_clock::time_point::max());
  bool switchToManualModeAfterCharge(std::chrono::steady_clock::time_point deadline);
  bool isFailureChargeState(uint16_t state) const;
  bool isExpectedChargeStateForCommand(uint8_t command, uint16_t state) const;
  ChargeCommandResult executeChargeCommand(
    uint8_t command, std::chrono::steady_clock::time_point deadline);
  BackendResult waitForChargeCommand(const ChargeCommandValue & value);
  void chargeWorkerLoop();
  struct PendingChargeRequest
  {
    uint8_t command;
    ResultCallback complete;
    std::chrono::steady_clock::time_point deadline;
  };
  std::thread charge_worker_thread_;
  std::mutex charge_queue_mutex_;
  std::condition_variable charge_queue_cv_;
  std::deque<PendingChargeRequest> charge_requests_;
  int charge_command_timeout_ms_;
  std::string encodeChargeCommandResult(const ChargeCommandResult & result) const;
  void chargeReceiveLoop();
  void chargeQueryLoop();
  void handleRcsData(const x30_protocol::RcsData & data);
  void handleMotionState(const x30_protocol::MotionStateData & data);
  void handleBodyHeightState(int32_t body_height_state);
  void handleControllerSensor(const x30_protocol::ControllerSensorData & data);
  void handleBattery(const x30_protocol::BatterySensorData & data);

    // ===================== 定频发送轴指令 =====================
  double target_vx_{0.0};
  double target_vy_{0.0};
  double target_vyaw_{0.0};
  std::atomic<std::chrono::steady_clock::time_point> last_active_time_{
    std::chrono::steady_clock::time_point::min()};

    // ===================== 参数 =====================
  std::string motion_host_ip_;
  std::string charge_host_ip_;
  int motion_host_port_;
  int charge_host_port_;
  int charge_config_port_;
  int charge_local_port_;
  int local_recv_port_;
  int heartbeat_interval_ms_;
  int cmd_vel_rate_hz_;
  int cmd_vel_timeout_ms_;
  bool enable_charge_state_query_;
  int charge_state_query_interval_ms_;
  int charge_state_query_timeout_ms_;
  bool startup_acquire_control_;
  int stand_target_gait_;

    // ===================== 控制权 & 心跳 =====================
  mutable std::mutex control_mutex_;
  bool control_latched_{false};
  bool control_session_started_{false};
  bool control_query_sent_{false};
  std::chrono::steady_clock::time_point last_heartbeat_sent_{
    std::chrono::steady_clock::time_point::min()};
  std::atomic<int> cmd_vel_suppression_depth_{0};
  std::mutex charge_service_mutex_;
  mutable std::mutex charge_state_mutex_;
  std::condition_variable charge_state_cv_;
  uint16_t latest_charge_response_state_{x30_protocol::CHARGE_STATE_IDLE};
  uint64_t charge_response_seq_{0};
  std::atomic<bool> is_nav_mode_{false};
  std::atomic<int> last_logged_nav_mode_{-1};

    // ===================== 业务模块 =====================
  RobotStateStore state_store_;
  std::unique_ptr<ActionExecutor> action_executor_;
  rclcpp::Node * node_{nullptr};
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr body_height_state_pub_, charge_state_pub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr battery_text_pub_;
  StateCallback state_callback_;
  ImuCallback imu_callback_;
  OdometryCallback odom_callback_;
  BatteryCallback battery_callback_;
  std::atomic<int> battery_level_{-1};
};

}  // namespace nav_bridge
