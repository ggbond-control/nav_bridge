#ifndef NAV_BRIDGE_RELAY__TCP_UTILS_HPP_
#define NAV_BRIDGE_RELAY__TCP_UTILS_HPP_

#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace nav_bridge_relay
{
inline bool configureSocket(int fd)
{
  const int enabled = 1;
  return setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &enabled, sizeof(enabled)) == 0 &&
         setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &enabled, sizeof(enabled)) == 0;
}

// Nonblocking I/O keeps shutdown bounded, including partial headers and stalled peers.
inline bool waitForSocket(int fd, short events)
{
  pollfd descriptor{fd, events, 0};
  return poll(&descriptor, 1, 100) >= 0 || errno == EINTR;
}

inline bool sendBuffers(
  int fd, iovec * buffers, size_t buffer_count, const std::atomic<bool> & running)
{
  using Clock = std::chrono::steady_clock;
  Clock::time_point deadline{};
  msghdr message{};
  message.msg_iov = buffers;
  message.msg_iovlen = buffer_count;
  while (running && message.msg_iovlen > 0) {
    const auto count = sendmsg(fd, &message, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (count > 0) {
      size_t sent = static_cast<size_t>(count);
      while (message.msg_iovlen > 0 && sent >= message.msg_iov->iov_len) {
        sent -= message.msg_iov->iov_len;
        ++message.msg_iov;
        --message.msg_iovlen;
      }
      if (sent > 0) {
        auto & remaining = *message.msg_iov;
        remaining.iov_base = static_cast<uint8_t *>(remaining.iov_base) + sent;
        remaining.iov_len -= sent;
      }
      deadline = {};
      continue;
    }
    const int error = errno;
    if (count == 0 || (error != EAGAIN && error != EWOULDBLOCK && error != EINTR)) {
      return false;
    }
    if (deadline == Clock::time_point{}) {
      deadline = Clock::now() + std::chrono::seconds(1);
    }
    if ((error != EINTR && !waitForSocket(fd, POLLOUT)) || Clock::now() >= deadline) {
      return false;
    }
  }
  return running && message.msg_iovlen == 0;
}
}  // namespace nav_bridge_relay
#endif  // NAV_BRIDGE_RELAY__TCP_UTILS_HPP_
