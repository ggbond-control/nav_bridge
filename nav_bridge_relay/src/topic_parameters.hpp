#ifndef NAV_BRIDGE_RELAY__TOPIC_PARAMETERS_HPP_
#define NAV_BRIDGE_RELAY__TOPIC_PARAMETERS_HPP_

#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#include "nav_bridge_relay/relay_input_backend.hpp"

namespace nav_bridge_relay
{
inline std::vector<RelayTopicSpec> declareTopics(rclcpp::Node & node, bool receiver)
{
  const auto ids = node.declare_parameter<std::vector<int64_t>>("topic_ids", {0, 1});
  std::set<int64_t> seen;
  std::vector<RelayTopicSpec> topics;
  for (const auto id : ids) {
    if (id < 0 || id > 255 || !seen.insert(id).second) {
      throw std::invalid_argument("topic_ids must contain unique values from 0 to 255");
    }
    const std::string prefix = "topics.id_" + std::to_string(id) + ".";
    RelayTopicSpec topic;
    topic.id = static_cast<uint8_t>(id);
    topic.remote_topic = node.declare_parameter<std::string>(prefix + "remote_topic", "");
    if (receiver) {
      topic.local_topic = node.declare_parameter<std::string>(prefix + "local_topic", "");
    }
    topic.msg_type = node.declare_parameter<std::string>(prefix + "msg_type", "");
    topic.qos = node.declare_parameter<std::string>(prefix + "qos", "sensor_data");
    const auto max_queue = node.declare_parameter<int64_t>(prefix + "max_queue", 1);
    if (topic.remote_topic.empty() || topic.msg_type.empty() ||
      (receiver && topic.local_topic.empty()) || max_queue <= 0 ||
      (topic.qos != "sensor_data" && topic.qos != "reliable"))
    {
      throw std::invalid_argument("invalid topic configuration for " + prefix);
    }
    topic.max_queue = static_cast<size_t>(max_queue);
    topics.push_back(std::move(topic));
  }
  return topics;
}

inline rclcpp::QoS topicQos(const RelayTopicSpec & topic)
{
  if (topic.qos == "sensor_data") {
    return rclcpp::SensorDataQoS();
  }
  return rclcpp::QoS(10);
}
}  // namespace nav_bridge_relay
#endif  // NAV_BRIDGE_RELAY__TOPIC_PARAMETERS_HPP_
