#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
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
    const bool serialize_callbacks = backend_->serializeRosCallbacks();
    velocity_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(backend_->velocityQueueDepth()),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        const auto result = backend_->onVelocityCommand(
          msg->linear.x, msg->linear.y, msg->angular.z);
        if (!result.success) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", result.message.c_str());
        }
      });

    const auto caps = backend_->capabilities();
    if (caps.imu) {
      const auto frame = has_parameter("imu_frame_id") ?
        get_parameter("imu_frame_id").as_string() :
        declare_parameter<std::string>("imu_frame_id", "imu_link", startup);
      const auto qos = caps.reliable_imu ? rclcpp::QoS(10) : rclcpp::SensorDataQoS();
      imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", qos);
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
          if (data.qx * data.qx + data.qy * data.qy + data.qz * data.qz + data.qw * data.qw <
          1e-6)
          {
            msg.orientation_covariance[0] = -1;
          }
          imu_pub_->publish(msg);
            });
    }
    if (caps.odometry) {
      const auto frame = has_parameter("odom_frame_id") ?
        get_parameter("odom_frame_id").as_string() :
        declare_parameter<std::string>("odom_frame_id", "odom", startup);
      const auto child_frame = has_parameter("base_frame_id") ?
        get_parameter("base_frame_id").as_string() :
        declare_parameter<std::string>("base_frame_id", "base_link", startup);
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/leg_odom", 10);
      backend_->setOdometryCallback([this, frame, child_frame](const BackendOdometry & data) {
          nav_msgs::msg::Odometry msg;
          msg.header.stamp = data.timestamp_ns &&
          *data.timestamp_ns / 1000000000 <= std::numeric_limits<int32_t>::max() ?
          rclcpp::Time(static_cast<int64_t>(*data.timestamp_ns)) :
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
          msg.pose.covariance = data.pose_covariance;
          msg.twist.covariance = data.twist_covariance;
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
        msg.data = fault.published_message.empty() ? fault.message : fault.published_message;
        if (fault.level >= 2) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", msg.data.c_str());
        } else {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", msg.data.c_str());
        }
        fault_pub_->publish(msg);
        });
    if (caps.event_driven_state) {
      backend_->setStateCallback([this](const BackendState & state) {publishMotionState(state);});
      backend_->setBatteryCallback([this](uint8_t level) {publishBattery(level);});
    }

    if (!serialize_callbacks) {
      service_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    }
    addTrigger("stand", [this] {return backend_->stand();});
    addTrigger("ready", [this] {return backend_->stand();});
    addTrigger("lie", [this] {return backend_->lie();});
    addTrigger("soft_estop", [this] {return backend_->softEstop(true);});
    addTrigger("release_control", [this] {return backend_->releaseControl();});
    addParameterService("set_gait", "gait", caps.gait,
      [this](int value) {return backend_->setGait(value);},
      [this](const std::string & value) {return backend_->setGait(value);});
    addParameterService("set_speed", "speed", caps.speed, [this](int value) {
        return backend_->setSpeed(value);
                                                                                                              });
    addParameterService("set_body_height", "body_height", caps.body_height,
      [this](int value) {return backend_->setBodyHeight(value);},
      [this](const std::string & value) {return backend_->setBodyHeight(value);});
    addParameterService("charge_command", "charge_command", caps.charge, {}, {},
      [this](const RobotBackend::ChargeCommandValue & value,
      RobotBackend::ResultCallback complete) {
        backend_->submitChargeCommand(value, std::move(complete));
      });

    const auto poll_period = backend_->pollPeriod();
    const auto period = poll_period ? *poll_period : state_period;
    status_timer_ = create_wall_timer(period, [this, caps] {
          backend_->poll();
          if (!caps.event_driven_state) {
            const auto state = backend_->state();
            publishMotionState(state);
            if ((state.connected || caps.publish_cached_battery) && state.battery_percent >= 0.0) {
              publishBattery(static_cast<uint8_t>(std::clamp(state.battery_percent, 0.0, 100.0)));
            }
          }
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
  void publishMotionState(const BackendState & state)
  {
    std_msgs::msg::Int32 basic;
    basic.data = state.basic_state_code.value_or(static_cast<int32_t>(state.motion_state));
    state_pub_->publish(basic);
    std_msgs::msg::Int32 gait;
    gait.data = state.mode;
    gait_pub_->publish(gait);
  }

  void publishBattery(uint8_t level)
  {
    std_msgs::msg::UInt8 battery;
    battery.data = level;
    battery_pub_->publish(battery);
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
    std::function<BackendResult(int)> operation,
    std::function<BackendResult(const std::string &)> string_operation = {},
    std::function<void(
      const RobotBackend::ChargeCommandValue &, RobotBackend::ResultCallback)> submit = {})
  {
    using Service = rcl_interfaces::srv::SetParameters;
    parameter_services_.push_back(create_service<Service>("~/" + name,
      [this, name, parameter_name, supported, operation, string_operation, submit](
        rclcpp::Service<Service>::SharedPtr service,
        std::shared_ptr<rmw_request_id_t> header,
        Service::Request::SharedPtr request) {
        const auto count = std::max<size_t>(1, request->parameters.size());
        const auto complete = [service, header, count](const BackendResult & result) {
          Service::Response response;
          rcl_interfaces::msg::SetParametersResult item;
          item.successful = result.success;
          item.reason = result.message;
          response.results.assign(count, item);
          service->send_response(*header, response);
        };
        BackendResult result{false,
          "Expected one integer parameter named '" + parameter_name + "'"};
        if (!supported) {
          result.message = backend_->unsupportedOperation(name);
        } else if (request->parameters.size() == 1 &&
        request->parameters.front().name == parameter_name)
        {
          const auto & value = request->parameters.front().value;
          if (submit && value.type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
            submit(value.integer_value, complete);
            return;
          }
          if (submit && value.type == rcl_interfaces::msg::ParameterType::PARAMETER_STRING) {
            submit(value.string_value, complete);
            return;
          }
          if (value.type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
            if (value.integer_value < std::numeric_limits<int>::min() ||
            value.integer_value > std::numeric_limits<int>::max())
            {
              result.message = "Integer parameter '" + parameter_name + "' is out of range";
            } else {
              result = operation(static_cast<int>(value.integer_value));
            }
          } else if (value.type == rcl_interfaces::msg::ParameterType::PARAMETER_STRING &&
          string_operation)
          {
            result = string_operation(value.string_value);
          }
        }
        complete(result);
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

namespace
{
volatile std::sig_atomic_t shutdown_requested = 0;
void signalHandler(int) {shutdown_requested = 1;}
}  // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);
  try {
    auto node = std::make_shared<nav_bridge::NavBridgeNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    // Stop callbacks and tear down the backend while its ROS context is still valid.
    auto shutdown_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto shutdown_timer = node->create_wall_timer(std::chrono::milliseconds(20), [&executor] {
          if (shutdown_requested) {executor.cancel();}
      }, shutdown_group);
    executor.spin();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("nav_bridge_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
