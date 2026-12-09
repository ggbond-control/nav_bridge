#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pluginlib/class_loader.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "nav_bridge_core/robot_backend.hpp"

namespace nav_bridge
{

class NavBridgeNode final : public rclcpp::Node {
public:
  NavBridgeNode()
  : Node("nav_bridge_node"), loader_("nav_bridge_core", "nav_bridge::RobotBackend")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    const auto plugin = declare_parameter<std::string>("backend_plugin", "", startup);
    if (plugin.empty()) {
      throw std::invalid_argument(
          "backend_plugin parameter must name a registered RobotBackend plugin");
    }
    backend_ = loader_.createUniqueInstance(plugin);
    const auto state_rate_hz = declare_parameter<double>("state_publish_rate_hz", 10.0, startup);
    const auto state_period = std::chrono::duration<double>(1.0 / state_rate_hz);
    if (!std::isfinite(state_rate_hz) || state_rate_hz <= 0.0 || state_rate_hz > 100.0 ||
      state_period >= std::chrono::nanoseconds::max())
    {
      throw std::invalid_argument(
          "state_publish_rate_hz must be in (0, 100] with a representable period");
    }
    backend_->configure(*this);

    state_pub_ = create_publisher<std_msgs::msg::Int32>("/robot_basic_state", 10);
    gait_pub_ = create_publisher<std_msgs::msg::Int32>("/robot_gait_state", 10);
    battery_pub_ = create_publisher<std_msgs::msg::UInt8>("/battery/level", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("~/backend_status", 10);
    fault_pub_ = create_publisher<std_msgs::msg::String>("/robot_fault", 10);
    velocity_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", rclcpp::QoS(1), [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        const auto result = backend_->move(msg->linear.x, msg->linear.y, msg->angular.z);
        if (!result.success) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", result.message.c_str());
        }
            });

    const auto caps = backend_->capabilities();
    if (caps.imu) {
      const auto frame = declare_parameter<std::string>("imu_frame_id", "imu_link", startup);
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS());
      backend_->setImuCallback([this, frame](const BackendImu & data) {
          sensor_msgs::msg::Imu msg;
          msg.header.stamp = now();
          msg.header.frame_id = frame;
          msg.linear_acceleration.x = data.ax;
          msg.linear_acceleration.y = data.ay;
          msg.linear_acceleration.z = data.az;
          msg.angular_velocity.x = data.gx;
          msg.angular_velocity.y = data.gy;
          msg.angular_velocity.z = data.gz;
          msg.orientation.x = data.qx;
          msg.orientation.y = data.qy;
          msg.orientation.z = data.qz;
          msg.orientation.w = data.qw;
          imu_pub_->publish(msg);
            });
    }
    if (caps.odometry) {
      const auto frame = declare_parameter<std::string>("odom_frame_id", "odom", startup);
      const auto child_frame = declare_parameter<std::string>(
                "base_frame_id", "base_link", startup);
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/leg_odom", 10);
      backend_->setOdometryCallback([this, frame, child_frame](const BackendOdometry & data) {
          nav_msgs::msg::Odometry msg;
          msg.header.stamp = data.timestamp_ns > 0 &&
          data.timestamp_ns / 1000000000 <= std::numeric_limits<int32_t>::max() ?
          rclcpp::Time(static_cast<int64_t>(data.timestamp_ns)) :
          now();
          msg.header.frame_id = frame;
          msg.child_frame_id = child_frame;
          msg.pose.pose.position.x = data.px;
          msg.pose.pose.position.y = data.py;
          msg.pose.pose.position.z = data.pz;
          msg.pose.pose.orientation.x = data.qx;
          msg.pose.pose.orientation.y = data.qy;
          msg.pose.pose.orientation.z = data.qz;
          msg.pose.pose.orientation.w = data.qw;
          msg.twist.twist.linear.x = data.vx;
          msg.twist.twist.linear.y = data.vy;
          msg.twist.twist.linear.z = data.vz;
          msg.twist.twist.angular.x = data.wx;
          msg.twist.twist.angular.y = data.wy;
          msg.twist.twist.angular.z = data.wz;
          odom_pub_->publish(msg);
            });
    }
    if (caps.joints) {
      joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
      backend_->setJointCallback([this](const BackendJointState & data) {
          sensor_msgs::msg::JointState msg;
          msg.header.stamp = now();
          msg.name = data.names;
          msg.position = data.positions;
          msg.velocity = data.velocities;
          msg.effort = data.efforts;
          joint_pub_->publish(msg);
            });
    }
    if (caps.raw_velocity) {
      raw_velocity_pub_ = create_publisher<geometry_msgs::msg::Twist>("/raw_vel", 10);
      backend_->setRawVelocityCallback([this](double x, double y, double yaw) {
          geometry_msgs::msg::Twist msg;
          msg.linear.x = x;
          msg.linear.y = y;
          msg.angular.z = yaw;
          raw_velocity_pub_->publish(msg);
            });
    }
    backend_->setFaultCallback([this](const BackendFault & fault) {
        std_msgs::msg::String msg;
        msg.data = fault.message;
        fault_pub_->publish(msg);
        });

    service_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    addTrigger("stand", [this] {return backend_->stand();});
    addTrigger("ready", [this] {return backend_->stand();});
    addTrigger("lie", [this] {return backend_->lie();});
    addTrigger("soft_estop", [this] {return backend_->softEstop(true);});
    addTrigger("release_control", [this] {return backend_->releaseControl();});
    addParameterService("set_gait", "gait", caps.gait, [this](int value) {
        return backend_->setGait(value);
                                                                                                          });
    addParameterService("set_speed", "speed", caps.speed, [this](int value) {
        return backend_->setSpeed(value);
                                                                                                              });
    addParameterService("set_body_height", "body_height", caps.body_height,
      [this](int value) {return backend_->setBodyHeight(value);});
    addParameterService("charge_command", "charge_command", caps.charge,
      [this](int value) {return backend_->chargeCommand(value);});

    status_timer_ = create_wall_timer(state_period, [this] {
          publishState(backend_->state());
          std_msgs::msg::String status;
          status.data = backend_->diagnostics();
          status_pub_->publish(status);
        });
    const auto result = backend_->connect();
    if (result.success) {
      RCLCPP_INFO(get_logger(), "Backend connection: %s", result.message.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "Backend connection failed: %s", result.message.c_str());
    }
  }

  ~NavBridgeNode() override {backend_.reset();}

private:
  void publishState(const BackendState & state)
  {
    std_msgs::msg::Int32 basic;
    basic.data = static_cast<int>(state.motion_state);
    state_pub_->publish(basic);
    std_msgs::msg::Int32 gait;
    gait.data = state.mode;
    gait_pub_->publish(gait);
    if (state.connected && state.battery_percent >= 0.0) {
      std_msgs::msg::UInt8 battery;
      battery.data = static_cast<uint8_t>(std::clamp(state.battery_percent, 0.0, 100.0));
      battery_pub_->publish(battery);
    }
  }

  void addTrigger(const std::string & name, std::function<BackendResult()> operation)
  {
    trigger_services_.push_back(create_service<std_srvs::srv::Trigger>("~/" + name,
      [operation](std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        const auto result = operation();
        response->success = result.success;
        response->message = result.message;
            }, rclcpp::ServicesQoS(), service_group_));
  }

  void addParameterService(
    const std::string & name, const std::string & parameter_name, bool supported,
    std::function<BackendResult(int)> operation)
  {
    parameter_services_.push_back(create_service<rcl_interfaces::srv::SetParameters>("~/" + name,
      [name, parameter_name, supported,
      operation](rcl_interfaces::srv::SetParameters::Request::SharedPtr request,
      rcl_interfaces::srv::SetParameters::Response::SharedPtr response) {
        rcl_interfaces::msg::SetParametersResult result;
        if (!supported) {
          result.successful = false;
          result.reason = "Operation '" + name + "' is unsupported by this backend";
        } else if (request->parameters.size() != 1 ||
        request->parameters.front().name != parameter_name ||
        request->parameters.front().value.type !=
        rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER)
        {
          result.reason = "Expected one integer parameter named '" + parameter_name + "'";
        } else {
          const auto value = request->parameters.front().value.integer_value;
          if (value < std::numeric_limits<int>::min() ||
          value > std::numeric_limits<int>::max())
          {
            result.reason = "Integer parameter '" + parameter_name + "' is out of range";
          } else {
            const auto operation_result = operation(static_cast<int>(value));
            result.successful = operation_result.success;
            result.reason = operation_result.message;
          }
        }
        response->results.assign(std::max<size_t>(1, request->parameters.size()), result);
            }, rclcpp::ServicesQoS(), service_group_));
  }

  pluginlib::ClassLoader<RobotBackend> loader_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr state_pub_, gait_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr battery_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, fault_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr raw_velocity_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> trigger_services_;
  std::vector<rclcpp::Service<rcl_interfaces::srv::SetParameters>::SharedPtr> parameter_services_;
    // Also destroyed first if construction throws after a plugin starts work.
  pluginlib::UniquePtr<RobotBackend> backend_;
};

}  // namespace nav_bridge

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<nav_bridge::NavBridgeNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("nav_bridge_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
