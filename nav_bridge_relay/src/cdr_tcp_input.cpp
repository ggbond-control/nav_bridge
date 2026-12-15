#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

#include "nav_bridge_relay/relay_input_backend.hpp"
#include "nav_bridge_relay/wire_protocol.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tcp_utils.hpp"

namespace nav_bridge_relay
{
class CdrTcpInput : public RelayInputBackend
{
public:
  ~CdrTcpInput() override {stop();}

  void configure(rclcpp::Node & node, const std::vector<RelayTopicSpec> &) override
  {
    host_ = node.declare_parameter<std::string>("remote_host", "192.168.168.100");
    const auto port = node.declare_parameter<int64_t>("remote_port", 18888);
    reconnect_ms_ = node.declare_parameter<int64_t>("reconnect_interval_ms", 1000);
    timeout_ms_ = node.declare_parameter<int64_t>("connect_timeout_ms", 2000);
    if (port < 1 || port > 65535 || reconnect_ms_ < 1 || timeout_ms_ < 1) {
      throw std::invalid_argument("invalid TCP input parameters");
    }
    port_ = std::to_string(port);
  }

  void start(FrameCallback callback) override
  {
    startView([callback = std::move(callback)](const RelayFrameView & view) {
      RelayFrame frame;
      frame.topic_id = view.topic_id;
      frame.encoding = view.encoding;
      frame.payload.assign(view.data, view.data + view.size);
      callback(std::move(frame));
    });
  }

  void startView(FrameViewCallback callback) override
  {
    stop();
    callback_ = std::move(callback);
    running_ = true;
    worker_ = std::thread([this]() {run();});
  }

  void stop() override
  {
    running_ = false;
    wake_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
    connected_ = false;
  }

  bool isConnected() const override {return connected_;}

private:
  int connectSocket()
  {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo * addresses = nullptr;
    if (getaddrinfo(host_.c_str(), port_.c_str(), &hints, &addresses) != 0) {
      return -1;
    }
    int result = -1;
    for (auto * address = addresses; address != nullptr && running_; address = address->ai_next) {
      const int fd = socket(address->ai_family, SOCK_STREAM | SOCK_NONBLOCK, 0);
      if (fd < 0) {
        continue;
      }
      if (!configureSocket(fd)) {
        close(fd);
        continue;
      }
      const int receive_size = 1024 * 1024;
      setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &receive_size, sizeof(receive_size));
      int status = connect(fd, address->ai_addr, address->ai_addrlen);
      if (status < 0 && errno == EINPROGRESS) {
        const auto deadline = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(timeout_ms_);
        while (running_ && std::chrono::steady_clock::now() < deadline) {
          pollfd descriptor{fd, POLLOUT, 0};
          if (poll(&descriptor, 1, 100) > 0) {
            int error = 0;
            socklen_t length = sizeof(error);
            status = getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &length);
            if (status == 0 && error != 0) {
              status = -1;
            }
            break;
          }
        }
      }
      if (status == 0 && running_) {
        result = fd;
        break;
      }
      close(fd);
    }
    freeaddrinfo(addresses);
    return result;
  }

  void receiveFrames(int fd)
  {
    size_t read_pos = 0;
    size_t write_pos = 0;
    while (running_) {
      const size_t unread = write_pos - read_pos;
      size_t frame_size = kWireHeaderSize;
      if (unread >= kWireHeaderSize) {
        const auto * frame_data = receive_buffer_.data() + read_pos;
        WireHeader header;
        if (!decodeHeader(frame_data, kWireHeaderSize, header)) {
          return;
        }
        frame_size += header.payload_len;
        if (unread >= frame_size) {
          try {
            callback_({header.topic_id, header.encoding,
              frame_data + kWireHeaderSize, header.payload_len});
          } catch (const std::exception & error) {
            RCLCPP_ERROR(rclcpp::get_logger("cdr_tcp_input"), "Frame callback failed: %s", error.what());
          }
          read_pos += frame_size;
          if (read_pos == write_pos) {
            read_pos = write_pos = 0;
          }
          continue;
        }
      }

      if (read_pos > 0 && frame_size > receive_buffer_.size() - read_pos) {
        std::memmove(receive_buffer_.data(), receive_buffer_.data() + read_pos, unread);
        read_pos = 0;
        write_pos = unread;
      }
      if (frame_size > receive_buffer_.size()) {
        receive_buffer_.resize(frame_size);
      }
      const auto count = recv(
        fd, receive_buffer_.data() + write_pos, receive_buffer_.size() - write_pos, 0);
      if (count > 0) {
        write_pos += static_cast<size_t>(count);
      } else if (count == 0) {
        return;
      } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
        if (!waitForSocket(fd, POLLIN)) {
          return;
        }
      } else if (errno != EINTR) {
        return;
      }
    }
  }

  void run()
  {
    while (running_) {
      const int fd = connectSocket();
      if (fd >= 0) {
        connected_ = true;
        receiveFrames(fd);
        connected_ = false;
        close(fd);
      }
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, std::chrono::milliseconds(reconnect_ms_), [this]() {return !running_;});
    }
  }

  std::string host_;
  std::string port_;
  int64_t reconnect_ms_{1000};
  int64_t timeout_ms_{2000};
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::vector<uint8_t> receive_buffer_ = std::vector<uint8_t>(256 * 1024);
  std::thread worker_;
  FrameViewCallback callback_;
  std::mutex mutex_;
  std::condition_variable wake_;
};
}  // namespace nav_bridge_relay

PLUGINLIB_EXPORT_CLASS(nav_bridge_relay::CdrTcpInput, nav_bridge_relay::RelayInputBackend)
