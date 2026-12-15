#ifndef NAV_BRIDGE_RELAY__RELAY_INPUT_BACKEND_HPP_
#define NAV_BRIDGE_RELAY__RELAY_INPUT_BACKEND_HPP_

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace nav_bridge_relay
{
struct RelayTopicSpec
{
  uint8_t id{0};
  std::string remote_topic;
  std::string local_topic;
  std::string msg_type;
  std::string qos{"sensor_data"};
  size_t max_queue{1};
};

struct RelayFrame
{
  uint8_t topic_id{0};
  uint8_t encoding{0};
  std::vector<uint8_t> payload;
};

class RelayInputBackend
{
public:
  using FrameCallback = std::function<void(RelayFrame)>;

  virtual ~RelayInputBackend() = default;
  virtual void configure(rclcpp::Node & node, const std::vector<RelayTopicSpec> & topics) = 0;
  virtual void start(FrameCallback callback) = 0;
  virtual void stop() = 0;
  virtual bool isConnected() const = 0;
};
}  // namespace nav_bridge_relay

#endif  // NAV_BRIDGE_RELAY__RELAY_INPUT_BACKEND_HPP_
