#pragma once

#include <memory>
#include <string>
#include "nav_bridge_core/robot_backend.hpp"

namespace nav_bridge
{
struct CyvetOptions
{
  std::string device_id;
  bool enable_observations{true};
  std::string service_name{"robotServer"};
  std::string event_topic{"/robotServer/Event"};
  int robot_domain_id{42};
  int connect_timeout_ms{5000};
  int reconnect_interval_ms{2000};
  int action_timeout_ms{10000};
  int rpc_timeout_ms{200};
  int lease_ms{5000};
  int cmd_vel_timeout_ms{500};
  int telemetry_timeout_ms{2000};
  double cmd_vel_rate_hz{30};
  double lateral_sign{1};
  std::string default_control_profile{"slow"};
};

// Owns a separate robot ROS context and a serialized SDK/executor worker.
// move() accepts a latest-value command; it does not wait for a remote ACK.
class CyvetBackend final : public RobotBackend {
public:
  CyvetBackend();
  void configure(rclcpp::Node & node) override;
  explicit CyvetBackend(CyvetOptions options);
  ~CyvetBackend() override;
  BackendResult connect() override;
  BackendResult disconnect() override;
  BackendResult takeControl() override;
  BackendResult releaseControl() override;
  BackendResult move(double vx, double vy, double vyaw) override;
  BackendResult stand() override;
  BackendResult lie() override;
  BackendResult softEstop(bool enabled) override;
  BackendResult setMode(int mode) override;
  BackendResult setGait(int gait) override;
  BackendResult setGait(const std::string & name) override;
  std::string unsupportedOperation(const std::string & name) const override
  {
    return "Cyvet " + name + " is not supported";
  }
  BackendResult setSpeed(int speed_level) override;
  BackendState state() const override;
  std::string diagnostics() const override;
  BackendCapabilities capabilities() const override
  {
    BackendCapabilities c; c.gait = true; c.speed = true; c.imu = true; c.odometry = true;
    c.joints = true; return c;
  }
  void setStateCallback(StateCallback callback) override;
  void setImuCallback(ImuCallback callback) override;
  void setOdometryCallback(OdometryCallback callback) override;
  void setJointCallback(JointCallback callback) override;
  void setFaultCallback(FaultCallback callback) override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace nav_bridge
