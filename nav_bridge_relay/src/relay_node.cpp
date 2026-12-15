#include <algorithm>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include "nav_bridge_relay/relay_input_backend.hpp"
#include "nav_bridge_relay/wire_protocol.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "topic_parameters.hpp"

namespace nav_bridge_relay
{
class RelayNode : public rclcpp::Node
{
public:
  RelayNode()
  : Node("nav_bridge_relay_node"),
    loader_("nav_bridge_relay", "nav_bridge_relay::RelayInputBackend")
  {
    const auto topics = declareTopics(*this, true);
    for (const auto & topic : topics) {
      publishers_.emplace(topic.id,
        create_generic_publisher(topic.local_topic, topic.msg_type, topicQos(topic)));
    }
    const auto plugin = declare_parameter<std::string>(
      "backend_plugin", "nav_bridge_relay::CdrTcpInput");
    backend_ = loader_.createSharedInstance(plugin);
    backend_->configure(*this, topics);
    backend_->start([this](RelayFrame frame) {publishFrame(std::move(frame));});
  }

  ~RelayNode() override
  {
    if (backend_) {
      backend_->stop();
    }
  }

private:
  void publishFrame(RelayFrame frame)
  {
    if (frame.encoding != kCdrEncoding) {
      RCLCPP_WARN(get_logger(), "Ignoring unsupported encoding %u", static_cast<unsigned int>(frame.encoding));
      return;
    }
    const auto publisher = publishers_.find(static_cast<unsigned int>(frame.topic_id));
    if (publisher == publishers_.end()) {
      RCLCPP_WARN(get_logger(), "Ignoring unknown topic id %u", static_cast<unsigned int>(frame.topic_id));
      return;
    }
    rclcpp::SerializedMessage message(frame.payload.size());
    auto & serialized = message.get_rcl_serialized_message();
    if (!frame.payload.empty()) {
      std::copy(frame.payload.begin(), frame.payload.end(), serialized.buffer);
    }
    serialized.buffer_length = frame.payload.size();
    publisher->second->publish(message);
  }

  pluginlib::ClassLoader<RelayInputBackend> loader_;
  std::shared_ptr<RelayInputBackend> backend_;
  std::unordered_map<uint8_t, rclcpp::GenericPublisher::SharedPtr> publishers_;
};
}  // namespace nav_bridge_relay

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nav_bridge_relay::RelayNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("nav_bridge_relay_node"), "%s", error.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
