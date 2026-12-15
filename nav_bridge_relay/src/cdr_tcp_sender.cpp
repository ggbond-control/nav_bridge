#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "nav_bridge_relay/wire_protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "topic_parameters.hpp"
#include "tcp_utils.hpp"

namespace nav_bridge_relay
{
class CdrTcpSender : public rclcpp::Node
{
public:
  CdrTcpSender()
  : Node("cdr_tcp_sender")
  {
    host_ = declare_parameter<std::string>("listen_host", "0.0.0.0");
    const auto port = declare_parameter<int64_t>("listen_port", 18888);
    if (port < 1 || port > 65535) {
      throw std::invalid_argument("listen_port must be between 1 and 65535");
    }
    port_ = std::to_string(port);
    const auto topics = declareTopics(*this, false);
    for (const auto & topic : topics) {
      queue_limits_.emplace(topic.id, topic.max_queue);
      queues_.emplace(topic.id, std::deque<std::vector<uint8_t>>{});
      topic_order_.push_back(topic.id);
      auto callback = [this, id = topic.id](std::shared_ptr<rclcpp::SerializedMessage> message) {
          enqueue(id, *message);
        };
      subscriptions_.push_back(create_generic_subscription(
        topic.remote_topic, topic.msg_type, topicQos(topic), callback));
    }
    running_ = true;
    server_ = std::thread([this]() {serve();});
  }

  ~CdrTcpSender() override
  {
    running_ = false;
    queue_ready_.notify_all();
    if (server_.joinable()) {
      server_.join();
    }
  }

private:
  void enqueue(uint8_t id, const rclcpp::SerializedMessage & message)
  {
    const auto & serialized = message.get_rcl_serialized_message();
    if (serialized.buffer_length > kMaxPayloadSize) {
      RCLCPP_WARN(get_logger(), "Dropping oversized message for topic id %u", static_cast<unsigned int>(id));
      return;
    }
    std::vector<uint8_t> payload(serialized.buffer,
      serialized.buffer + serialized.buffer_length);
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      auto & queue = queues_[id];
      const size_t limit = queue_limits_.at(id);
      while (queue.size() >= limit) {
        queue.pop_front();
      }
      queue.push_back(std::move(payload));
    }
    queue_ready_.notify_one();
  }

  int openListener()
  {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = AI_PASSIVE;
    addrinfo * addresses = nullptr;
    const char * host = host_ == "0.0.0.0" ? nullptr : host_.c_str();
    if (getaddrinfo(host, port_.c_str(), &hints, &addresses) != 0) {
      return -1;
    }
    int listener = -1;
    for (auto * address = addresses; address != nullptr; address = address->ai_next) {
      const int fd = socket(address->ai_family, SOCK_STREAM | SOCK_NONBLOCK, 0);
      if (fd < 0) {
        continue;
      }
      const int enabled = 1;
      setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled));
      if (bind(fd, address->ai_addr, address->ai_addrlen) == 0 && listen(fd, 4) == 0) {
        listener = fd;
        break;
      }
      close(fd);
    }
    freeaddrinfo(addresses);
    if (listener < 0) {
      RCLCPP_ERROR(get_logger(), "Unable to listen on %s:%s", host_.c_str(), port_.c_str());
    }
    return listener;
  }

  bool sendQueuedFrame(int client)
  {
    uint8_t id = 0;
    std::vector<uint8_t> payload;
    bool has_frame = false;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_ready_.wait_for(lock, std::chrono::milliseconds(100), [this]() {
        if (!running_) {
          return true;
        }
        for (const auto & entry : queues_) {
          if (!entry.second.empty()) {
            return true;
          }
        }
        return false;
      });
      if (!running_) {
        return false;
      }
      for (size_t offset = 0; offset < topic_order_.size(); ++offset) {
        const size_t index = (next_topic_ + offset) % topic_order_.size();
        const uint8_t candidate_id = topic_order_[index];
        auto & queue = queues_.at(candidate_id);
        if (!queue.empty()) {
          id = candidate_id;
          payload = std::move(queue.front());
          queue.pop_front();
          next_topic_ = (index + 1) % topic_order_.size();
          has_frame = true;
          break;
        }
      }
    }
    if (!has_frame) {
      return true;
    }
    WireHeader header;
    header.topic_id = id;
    header.encoding = kCdrEncoding;
    header.payload_len = static_cast<uint32_t>(payload.size());
    auto bytes = encodeHeader(header);
    return transfer(client, bytes.data(), bytes.size(), true, running_) &&
           transfer(client, payload.data(), payload.size(), true, running_);
  }

  void serve()
  {
    const int listener = openListener();
    if (listener < 0) {
      running_ = false;
      return;
    }
    while (running_) {
      pollfd descriptor{listener, POLLIN, 0};
      if (poll(&descriptor, 1, 100) <= 0) {
        continue;
      }
      const int client = accept(listener, nullptr, nullptr);
      if (client < 0) {
        continue;
      }
      const int flags = fcntl(client, F_GETFL, 0);
      if (flags >= 0) {
        fcntl(client, F_SETFL, flags | O_NONBLOCK);
      }
      if (configureSocket(client)) {
        while (running_ && sendQueuedFrame(client)) {}
      }
      close(client);
    }
    close(listener);
  }

  std::string host_;
  std::string port_;
  std::unordered_map<uint8_t, size_t> queue_limits_;
  std::unordered_map<uint8_t, std::deque<std::vector<uint8_t>>> queues_;
  std::vector<uint8_t> topic_order_;
  size_t next_topic_{0};
  std::mutex queue_mutex_;
  std::condition_variable queue_ready_;
  std::atomic<bool> running_{false};
  std::thread server_;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;
};
}  // namespace nav_bridge_relay

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<nav_bridge_relay::CdrTcpSender>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("cdr_tcp_sender"), "%s", error.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
