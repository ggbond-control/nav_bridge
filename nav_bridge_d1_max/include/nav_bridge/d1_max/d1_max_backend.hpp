#pragma once

#include <memory>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <system_error>

#include "nav_bridge_core/robot_backend.hpp"

namespace robot_sdk
{
class SDKClient;
class IDataCallback;
class IControlCallback;
}  // namespace robot_sdk

namespace nav_bridge
{

// Bridge gait IDs for D1-only postures, separate from the shared gait IDs
// and the SDK's MotionStatus values. Published on /robot_gait_state.
namespace d1_max_gait
{
constexpr int DEFAULT_STAND_TARGET = 33;
constexpr int CRAWL_WALK = 100;
constexpr int CLIMB = 101;
constexpr int SLIM = 102;
constexpr int DSB = 103;
}  // namespace d1_max_gait

class D1MaxBackend final : public RobotBackend {
public:
  D1MaxBackend();
  D1MaxBackend(
    std::string host_ip, int host_port, bool auto_reconnect,
    int connect_timeout_ms, int reconnect_interval_ms,
    bool enable_sdk_imu, int64_t stand_target_gait = d1_max_gait::DEFAULT_STAND_TARGET);
  ~D1MaxBackend() override;
  void configure(rclcpp::Node & node) override;
  std::optional<std::chrono::milliseconds> pollPeriod() const override {return poll_period_;}
  size_t velocityQueueDepth() const override {return 10;}
  bool serializeRosCallbacks() const override {return true;}
  BackendResult onVelocityCommand(double vx, double vy, double vyaw) override;
  void poll() override;
  std::string unsupportedOperation(const std::string &) const override
  {
    return "D1 Max body height switching is not supported yet.";
  }

  BackendResult connect() override;
  BackendResult disconnect() override;
  BackendResult takeControl() override;
  BackendResult releaseControl() override;
  BackendResult move(double vx, double vy, double vyaw) override;
  BackendResult stand() override;
  BackendResult setGait(int gait) override;
  BackendResult setGait(const std::string & name) override;
  BackendResult setBodyHeight(int32_t) override
  {
    return {false, "D1 Max body height switching is not supported yet"};
  }
  BackendResult chargeCommand(int command) override;
  BackendResult chargeCommand(const std::string & name) override;
  BackendCapabilities capabilities() const override
  {
    BackendCapabilities caps;
    caps.gait = true;
    caps.speed = true;
    caps.charge = true;
    caps.imu = enable_sdk_imu_;
    caps.odometry = true;
    caps.joints = true;
    caps.publish_cached_battery = true;
    return caps;
  }
  BackendResult lie() override;
  BackendResult softEstop(bool enabled) override;
  BackendResult setMode(int mode) override;
  BackendResult setSpeed(int speed_level) override;
  bool velocityCommandAllowed() const;
  int bodyHeightState() const;
    // Success requires the confirmed SDK task/state, not just a command ACK.
    // An idle robot can confirm charge exit without issuing an undock task.
  BackendResult startRecharge(int confirmation_timeout_ms, int pile_connection_timeout_ms);
  BackendResult stopRecharge(int confirmation_timeout_ms);
  BackendResult startUndock(int confirmation_timeout_ms);
  BackendResult stopUndock(int confirmation_timeout_ms);
  int chargeState() const;
  BackendState state() const override;
  void setStateCallback(StateCallback callback) override;
  void setImuCallback(ImuCallback callback) override;
  void setOdometryCallback(OdometryCallback callback) override;
  void setJointCallback(JointCallback callback) override;
  void setFaultCallback(FaultCallback callback) override;

private:
  friend class D1MaxUndockTest;
  class DataCallback;
  class ControlCallback;
  struct RosInterface;
  void initializeSdk();

  BackendResult fromError(const std::error_code & ec) const;
  BackendResult waitForRechargeStarted(uint64_t min_sequence, int timeout_ms);
  BackendResult waitForRechargeStopped(uint64_t min_sequence, int timeout_ms);
  BackendResult waitForUndockCompleted(uint64_t min_sequence, int timeout_ms);
  BackendResult waitForUndockStopped(uint64_t min_sequence, int timeout_ms);
  bool isChargingLocked() const;
  bool chargeExitStateConfirmedLocked() const;
  bool canSkipUndockLocked() const;
  void logChargeState(const char *phase) const;
  void updateState(const BackendState & state);

  std::string host_ip_;
  int host_port_{8082};
  bool auto_reconnect_{true};
  int connect_timeout_ms_{5000};
  int reconnect_interval_ms_{2000};
  bool enable_sdk_imu_{false};
  int64_t stand_target_gait_{d1_max_gait::DEFAULT_STAND_TARGET};
  int charge_task_confirmation_timeout_sec_{60};
  int charge_pile_connection_timeout_sec_{90};
  std::chrono::milliseconds poll_period_{20};
  std::chrono::milliseconds cmd_vel_timeout_{500};
  std::chrono::steady_clock::time_point last_cmd_time_{};
  double command_vx_{0.0}, command_vy_{0.0}, command_yaw_{0.0};
  std::unique_ptr<RosInterface> ros_;

  std::unique_ptr<robot_sdk::SDKClient> client_;
  std::shared_ptr<DataCallback> data_callback_;
  std::shared_ptr<ControlCallback> control_callback_;

  mutable std::mutex mutex_;
  BackendState state_;
  StateCallback state_callback_;
  ImuCallback imu_callback_;
  OdometryCallback odom_callback_;
  JointCallback joint_callback_;
  FaultCallback fault_callback_;
  int imu_configured_hz_{0};
  int motion_status_{0};
  int reported_speed_level_{0};
  uint64_t robot_state_sequence_{0};
  int navigation_gait_{33};
  int speed_level_{2};
  int machine_status_{0};
  int task_type_{0};
  int task_status_{0};
  uint32_t task_error_code_{0};
  uint64_t task_state_sequence_{0};
    // Task-state callbacks are edge-triggered. Preserve terminal events for
    // the current command so a later state update cannot overwrite them
    // before a synchronous ROS service wakes up.
  uint64_t recharge_stopped_sequence_{0};
  uint64_t undock_success_sequence_{0};
  std::chrono::steady_clock::time_point undock_success_time_{};
  uint64_t undock_failure_sequence_{0};
  uint32_t undock_failure_error_code_{0};
  uint64_t undock_stopped_sequence_{0};
    // SDK reports the pile's Bluetooth link, not physical docking.
  bool charging_pile_connected_{false};
    // STOP or a full battery does not by itself complete an undock.
  bool undock_required_{false};
  bool charge_exit_confirmed_{false};
  std::chrono::steady_clock::time_point last_basic_state_time_{};
  bool battery1_present_{false};
  bool battery2_present_{false};
  int battery1_power_supply_status_{0};
  int battery2_power_supply_status_{0};
  std::condition_variable motion_cv_;
};

}  // namespace nav_bridge
