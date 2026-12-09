#ifndef NAV_BRIDGE_CORE__ROBOT_BACKEND_HPP_
#define NAV_BRIDGE_CORE__ROBOT_BACKEND_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace rclcpp {class Node;}

namespace nav_bridge
{

struct BackendResult
{
  bool success{false};
  std::string message;
};

enum class BackendMotionState : uint8_t
{
  UNKNOWN,
  LYING_DOWN,
  STANDING_UP,
  STANDING,
  MOVING,
  LOCKED,
  ESTOP,
};

struct BackendState
{
  bool connected{false};
  bool control_owned{false};
  BackendMotionState motion_state{BackendMotionState::UNKNOWN};
  uint8_t mode{0};
  double vx{0.0};
  double vy{0.0};
  double vyaw{0.0};
  double battery_percent{-1.0};
  std::optional<int32_t> basic_state_code;
};

struct BackendImu
{
  double ax{0.0}, ay{0.0}, az{0.0};
  double gx{0.0}, gy{0.0}, gz{0.0};
  double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};
};

struct BackendOdometry
{
  double px{0.0}, py{0.0}, pz{0.0};
  double qx{0.0}, qy{0.0}, qz{0.0}, qw{1.0};
  double vx{0.0}, vy{0.0}, vz{0.0};
  double wx{0.0}, wy{0.0}, wz{0.0};
  std::optional<uint64_t> timestamp_ns;
  std::array<double, 36> pose_covariance{};
  std::array<double, 36> twist_covariance{};
};

struct BackendJointState
{
  std::vector<std::string> names;
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> efforts;
};

struct BackendFault
{
  int code{0};
  int level{0};
  std::string message;
  std::string published_message{};
};

struct BackendCapabilities
{
  bool gait{false};
  bool speed{false};
  bool body_height{false};
  bool charge{false};
  bool imu{false};
  bool odometry{false};
  bool joints{false};
  bool raw_velocity{false};
  bool publish_cached_battery{false};
  bool event_driven_state{false};
  bool reliable_imu{false};
};

class RobotBackend {
public:
  using StateCallback = std::function<void(const BackendState &)>;
  using ImuCallback = std::function<void(const BackendImu &)>;
  using OdometryCallback = std::function<void(const BackendOdometry &)>;
  using JointCallback = std::function<void(const BackendJointState &)>;
  using FaultCallback = std::function<void(const BackendFault &)>;
  using RawVelocityCallback = std::function<void(double, double, double)>;
  using BatteryCallback = std::function<void(uint8_t)>;
  using ResultCallback = std::function<void(const BackendResult &)>;
  using ChargeCommandValue = std::variant<int64_t, std::string>;

    // Destruction must stop and join any workers that can invoke callbacks.
  virtual ~RobotBackend() = default;

    // Declare backend-specific parameters here. Callbacks are registered before connect().
  virtual void configure(rclcpp::Node &) {}
  // Backends with a periodic control loop may run it before state publication.
  virtual std::optional<std::chrono::milliseconds> pollPeriod() const {return std::nullopt;}
  virtual void poll() {}
  virtual BackendResult onVelocityCommand(double vx, double vy, double vyaw)
  {
    return move(vx, vy, vyaw);
  }

  // Keep services, velocity commands, and periodic control in the default group
  // when the backend needs them to run in sequence.
  virtual size_t velocityQueueDepth() const {return 1;}
  virtual bool serializeRosCallbacks() const {return false;}
  virtual BackendCapabilities capabilities() const {return {};}
  virtual std::string diagnostics() const {return {};}
  virtual std::string unsupportedOperation(const std::string & name) const
  {
    return "Operation '" + name + "' is unsupported by this backend";
  }
  virtual BackendResult setGait(const std::string &)
  {
    return {false, "Expected an integer gait"};
  }
  virtual BackendResult chargeCommand(const std::string &)
  {
    return {false, "Expected an integer charge_command"};
  }
  virtual BackendResult setGait(int) {return {false, "Gait is unsupported by this backend"};}
  virtual BackendResult setBodyHeight(int32_t)
  {
    return {false, "Body height is unsupported by this backend"};
  }
  virtual BackendResult setBodyHeight(const std::string &)
  {
    return {false, "Expected an integer body_height"};
  }
  virtual BackendResult chargeCommand(int)
  {
    return {false, "Charging is unsupported by this backend"};
  }
  // A backend may defer completion. Its workers must finish before destruction returns.
  virtual void submitChargeCommand(const ChargeCommandValue & value, ResultCallback complete)
  {
    if (const auto * number = std::get_if<int64_t>(&value)) {
      if (*number < std::numeric_limits<int>::min() || *number > std::numeric_limits<int>::max()) {
        complete({false, "Integer parameter 'charge_command' is out of range"});
      } else {
        complete(chargeCommand(static_cast<int>(*number)));
      }
    } else {
      complete(chargeCommand(std::get<std::string>(value)));
    }
  }

  virtual BackendResult connect() = 0;
  virtual BackendResult disconnect() = 0;
  virtual BackendResult takeControl() = 0;
  virtual BackendResult releaseControl() = 0;
  virtual BackendResult move(double vx, double vy, double vyaw) = 0;
  virtual BackendResult stand() = 0;
  virtual BackendResult lie() = 0;
  virtual BackendResult softEstop(bool enabled) = 0;
  virtual BackendResult setMode(int mode) = 0;
  virtual BackendResult setSpeed(int speed_level) = 0;
  virtual BackendState state() const = 0;
  virtual void setStateCallback(StateCallback callback) = 0;
  virtual void setImuCallback(ImuCallback callback) = 0;
  virtual void setOdometryCallback(OdometryCallback callback) = 0;
  virtual void setJointCallback(JointCallback callback) = 0;
  virtual void setFaultCallback(FaultCallback callback) = 0;
  virtual void setRawVelocityCallback(RawVelocityCallback) {}
  virtual void setBatteryCallback(BatteryCallback) {}
};

using RobotBackendPtr = std::unique_ptr<RobotBackend>;

}  // namespace nav_bridge

#endif  // NAV_BRIDGE_CORE__ROBOT_BACKEND_HPP_
