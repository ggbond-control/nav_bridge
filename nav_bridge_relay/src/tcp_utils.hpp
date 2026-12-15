#ifndef NAV_BRIDGE_RELAY__TCP_UTILS_HPP_
#define NAV_BRIDGE_RELAY__TCP_UTILS_HPP_

#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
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
inline bool transfer(
  int fd, uint8_t * bytes, size_t size, bool sending, const std::atomic<bool> & running)
{
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  size_t offset = 0;
  while (running && offset < size) {
    pollfd descriptor{fd, static_cast<short>(sending ? POLLOUT : POLLIN), 0};
    const int ready = poll(&descriptor, 1, 100);
    if (ready < 0 && errno != EINTR) {
      return false;
    }
    if (ready > 0) {
      const auto count = sending ?
        send(fd, bytes + offset, size - offset, MSG_NOSIGNAL) :
        recv(fd, bytes + offset, size - offset, 0);
      if (count > 0) {
        offset += static_cast<size_t>(count);
        deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      } else if (count == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
        return false;
      }
    }
    if (sending && std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
  }
  return running && offset == size;
}
}  // namespace nav_bridge_relay
#endif  // NAV_BRIDGE_RELAY__TCP_UTILS_HPP_
