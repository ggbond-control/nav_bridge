#include <stdexcept>
#include <string>
#include <utility>

#include "nav_bridge_core/robot_backend.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nav_bridge
{

class MockBackend final : public RobotBackend {
public:
  void configure(rclcpp::Node & node) override
  {
    label_ = node.declare_parameter<std::string>("mock_label", "mock");
  }

  BackendCapabilities capabilities() const override
  {
    BackendCapabilities result;
    result.imu = true;
    result.raw_velocity = true;
    result.speed = true;
    return result;
  }

  BackendResult connect() override
  {
    if (!imu_callback_ || !raw_callback_) {
      throw std::logic_error("Expected IMU and raw velocity callbacks before connect");
    }
    connected_ = true;
    return {true, "mock connected"};
  }

  BackendResult disconnect() override {return {true, ""};}
  BackendResult takeControl() override {return {true, ""};}
  BackendResult releaseControl() override {return {true, ""};}
  BackendResult stand() override {return {connected_, label_};}
  BackendResult lie() override {return {true, ""};}
  BackendResult softEstop(bool) override {return {true, ""};}
  BackendResult setMode(int) override {return {true, ""};}
  BackendResult setSpeed(int speed) override {return {true, std::to_string(speed)};}

  BackendResult move(double x, double y, double yaw) override
  {
    raw_callback_(x, y, yaw);
    BackendImu sample;
    sample.ax = x;
    imu_callback_(sample);
    return {true, ""};
  }

  BackendState state() const override {return {};}
  void setStateCallback(StateCallback) override {}
  void setImuCallback(ImuCallback callback) override {imu_callback_ = std::move(callback);}
  void setOdometryCallback(OdometryCallback) override
  {
    throw std::logic_error("Unexpected odometry callback");
  }
  void setJointCallback(JointCallback) override
  {
    throw std::logic_error("Unexpected joint state callback");
  }
  void setFaultCallback(FaultCallback) override {}
  void setRawVelocityCallback(RawVelocityCallback callback) override
  {
    raw_callback_ = std::move(callback);
  }

private:
  bool connected_{false};
  std::string label_;
  ImuCallback imu_callback_;
  RawVelocityCallback raw_callback_;
};

}  // namespace nav_bridge

PLUGINLIB_EXPORT_CLASS(nav_bridge::MockBackend, nav_bridge::RobotBackend)
