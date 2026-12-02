// SPDX-License-Identifier: MIT
// Socketpair-backed SocketCAN mock for CanFdTransport and arm6_hw host tests.

#include "mock_socketcan.hpp"

#include <cerrno>
#include <cstring>
#include <dlfcn.h>
#include <mutex>
#include <net/if.h>
#include <poll.h>
#include <stdarg.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <unordered_map>

namespace host_test
{
namespace
{

struct FdPair
{
  int transport_fd{-1};
  int peer_fd{-1};
};

std::mutex g_mutex;
MockSocketCanConfig g_config;
std::unordered_map<int, FdPair> g_fds;
std::vector<struct canfd_frame> g_captured_tx;
int g_last_peer_fd = -1;
int g_tx_count = 0;
int g_ppoll_calls = 0;
int64_t g_last_ppoll_timeout_ns = -1;

int call_real_close(int fd)
{
  using CloseFn = int (*)(int);
  static auto real_close = reinterpret_cast<CloseFn>(dlsym(RTLD_NEXT, "close"));
  return real_close(fd);
}

ssize_t call_real_write(int fd, const void * buf, size_t count)
{
  using WriteFn = ssize_t (*)(int, const void *, size_t);
  static auto real_write = reinterpret_cast<WriteFn>(dlsym(RTLD_NEXT, "write"));
  return real_write(fd, buf, count);
}

int call_real_socket(int domain, int type, int protocol)
{
  using SocketFn = int (*)(int, int, int);
  static auto real_socket = reinterpret_cast<SocketFn>(dlsym(RTLD_NEXT, "socket"));
  return real_socket(domain, type, protocol);
}

int call_real_ioctl(int fd, unsigned long request, void * arg)
{
  using IoctlFn = int (*)(int, unsigned long, ...);
  static auto real_ioctl = reinterpret_cast<IoctlFn>(dlsym(RTLD_NEXT, "ioctl"));
  return real_ioctl(fd, request, arg);
}

int call_real_setsockopt(
  int fd, int level, int option_name, const void * option_value, socklen_t option_len)
{
  using SetsockoptFn = int (*)(int, int, int, const void *, socklen_t);
  static auto real_setsockopt = reinterpret_cast<SetsockoptFn>(dlsym(RTLD_NEXT, "setsockopt"));
  return real_setsockopt(fd, level, option_name, option_value, option_len);
}

int call_real_bind(int fd, const struct sockaddr * addr, socklen_t addrlen)
{
  using BindFn = int (*)(int, const struct sockaddr *, socklen_t);
  static auto real_bind = reinterpret_cast<BindFn>(dlsym(RTLD_NEXT, "bind"));
  return real_bind(fd, addr, addrlen);
}

bool is_can_fd(int fd)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_fds.find(fd) != g_fds.end();
}

}  // namespace

void reset_mock_socketcan()
{
  std::vector<int> peers_to_close;
  {
    std::lock_guard<std::mutex> lock(g_mutex);
    for (const auto & kv : g_fds) {
      if (kv.second.peer_fd >= 0) {
        peers_to_close.push_back(kv.second.peer_fd);
      }
    }
    g_fds.clear();
    g_config = MockSocketCanConfig{};
    g_captured_tx.clear();
    g_last_peer_fd = -1;
    g_tx_count = 0;
    g_ppoll_calls = 0;
    g_last_ppoll_timeout_ns = -1;
  }
  for (int pfd : peers_to_close) {
    call_real_close(pfd);
  }
}

MockSocketCanConfig & mock_socketcan_config()
{
  return g_config;
}

int mock_socketcan_open_fd_count()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return static_cast<int>(g_fds.size());
}

int mock_socketcan_tx_count()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_tx_count;
}

int mock_socketcan_ppoll_calls()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_ppoll_calls;
}

int64_t mock_socketcan_last_ppoll_timeout_ns()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_last_ppoll_timeout_ns;
}

void mock_socketcan_reset_counters()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  g_tx_count = 0;
  g_ppoll_calls = 0;
  g_last_ppoll_timeout_ns = -1;
  g_captured_tx.clear();
}

std::vector<struct canfd_frame> mock_socketcan_captured_tx()
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return g_captured_tx;
}

bool mock_socketcan_inject_rx(const struct canfd_frame & frame)
{
  int peer = -1;
  {
    std::lock_guard<std::mutex> lock(g_mutex);
    peer = g_last_peer_fd;
  }
  if (peer < 0) {
    return false;
  }
  const ssize_t n = call_real_write(peer, &frame, sizeof(frame));
  return n == static_cast<ssize_t>(sizeof(frame));
}

}  // namespace host_test

extern "C" {

int socket(int domain, int type, int protocol)
{
  if (domain != PF_CAN) {
    return host_test::call_real_socket(domain, type, protocol);
  }
  {
    std::lock_guard<std::mutex> lock(host_test::g_mutex);
    if (host_test::g_config.fail_socket) {
      errno = EAFNOSUPPORT;
      return -1;
    }
  }
  (void)type;
  (void)protocol;
  int sv[2] = {-1, -1};
  if (::socketpair(AF_UNIX, SOCK_DGRAM, 0, sv) != 0) {
    return -1;
  }
  std::lock_guard<std::mutex> lock(host_test::g_mutex);
  host_test::g_fds[sv[0]] = host_test::FdPair{sv[0], sv[1]};
  host_test::g_last_peer_fd = sv[1];
  return sv[0];
}

int ioctl(int fd, unsigned long request, ...)
{
  va_list ap;
  va_start(ap, request);
  void * arg = va_arg(ap, void *);
  va_end(ap);

  if (!host_test::is_can_fd(fd)) {
    return host_test::call_real_ioctl(fd, request, arg);
  }

  if (request == SIOCGIFINDEX && arg != nullptr) {
    auto * ifr = static_cast<struct ifreq *>(arg);
    std::lock_guard<std::mutex> lock(host_test::g_mutex);
    if (host_test::g_config.fail_ioctl ||
      (!host_test::g_config.reject_ifname.empty() &&
      std::strncmp(
        ifr->ifr_name,
        host_test::g_config.reject_ifname.c_str(),
        IFNAMSIZ) == 0))
    {
      errno = ENODEV;
      return -1;
    }
    ifr->ifr_ifindex = 1;
    return 0;
  }
  errno = EINVAL;
  return -1;
}

int setsockopt(
  int fd, int level, int option_name, const void * option_value, socklen_t option_len)
{
  if (!host_test::is_can_fd(fd)) {
    return host_test::call_real_setsockopt(fd, level, option_name, option_value, option_len);
  }
  std::lock_guard<std::mutex> lock(host_test::g_mutex);
  if (host_test::g_config.fail_setsockopt) {
    errno = ENOPROTOOPT;
    return -1;
  }
  (void)level;
  (void)option_name;
  (void)option_value;
  (void)option_len;
  return 0;
}

int bind(int fd, const struct sockaddr * addr, socklen_t addrlen)
{
  if (!host_test::is_can_fd(fd)) {
    return host_test::call_real_bind(fd, addr, addrlen);
  }
  std::lock_guard<std::mutex> lock(host_test::g_mutex);
  if (host_test::g_config.fail_bind) {
    errno = EADDRNOTAVAIL;
    return -1;
  }
  (void)addr;
  (void)addrlen;
  return 0;
}

ssize_t write(int fd, const void * buf, size_t count)
{
  if (!host_test::is_can_fd(fd)) {
    return host_test::call_real_write(fd, buf, count);
  }

  std::function<void(const struct canfd_frame &)> cb;
  struct canfd_frame frame = {};
  {
    std::lock_guard<std::mutex> lock(host_test::g_mutex);
    ++host_test::g_tx_count;
    if (host_test::g_config.fail_write) {
      errno = host_test::g_config.write_errno;
      return -1;
    }
    if (buf != nullptr && count >= sizeof(frame)) {
      std::memcpy(&frame, buf, sizeof(frame));
      if (host_test::g_config.capture_tx) {
        host_test::g_captured_tx.push_back(frame);
      }
      cb = host_test::g_config.on_tx_frame;
    }
  }

  if (cb) {
    cb(frame);
  }
  return static_cast<ssize_t>(count);
}

int close(int fd)
{
  int peer = -1;
  {
    std::lock_guard<std::mutex> lock(host_test::g_mutex);
    auto it = host_test::g_fds.find(fd);
    if (it != host_test::g_fds.end()) {
      peer = it->second.peer_fd;
      if (host_test::g_last_peer_fd == peer) {
        host_test::g_last_peer_fd = -1;
      }
      host_test::g_fds.erase(it);
    }
  }
  if (peer >= 0) {
    host_test::call_real_close(peer);
  }
  return host_test::call_real_close(fd);
}

int ppoll(
  struct pollfd * fds,
  nfds_t nfds,
  const struct timespec * tmo_p,
  const sigset_t * sigmask)
{
  (void)sigmask;
  int64_t timeout_ns = -1;
  if (tmo_p != nullptr) {
    timeout_ns = static_cast<int64_t>(tmo_p->tv_sec) * 1000000000LL +
      static_cast<int64_t>(tmo_p->tv_nsec);
  }

  bool is_tracked = (nfds > 0 && fds != nullptr && host_test::is_can_fd(fds[0].fd));
  if (is_tracked) {
    std::lock_guard<std::mutex> lock(host_test::g_mutex);
    ++host_test::g_ppoll_calls;
    host_test::g_last_ppoll_timeout_ns = timeout_ns;
    if (host_test::g_config.inject_eintr_once > 0) {
      --host_test::g_config.inject_eintr_once;
      errno = EINTR;
      return -1;
    }
    if (host_test::g_config.inject_pollnval) {
      fds[0].revents = POLLNVAL;
      return 1;
    }
    if (host_test::g_config.inject_pollerr) {
      fds[0].revents = POLLERR;
      return 1;
    }
  }

  int timeout_ms = -1;
  if (tmo_p != nullptr) {
    if (timeout_ns <= 0) {
      timeout_ms = 0;
    } else {
      timeout_ms = static_cast<int>((timeout_ns + 999999LL) / 1000000LL);
    }
  }
  return ::poll(fds, nfds, timeout_ms);
}

}  // extern "C"
