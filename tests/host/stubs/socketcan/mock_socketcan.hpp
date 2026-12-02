// SPDX-License-Identifier: MIT
// Control interface for the host SocketCAN mock used by C++ unit tests.

#ifndef TESTS_HOST_STUBS_SOCKETCAN_MOCK_SOCKETCAN_HPP_
#define TESTS_HOST_STUBS_SOCKETCAN_MOCK_SOCKETCAN_HPP_

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <linux/can.h>

namespace host_test
{

struct MockSocketCanConfig
{
  bool fail_socket{false};
  bool fail_ioctl{false};
  std::string reject_ifname;
  bool fail_setsockopt{false};
  bool fail_bind{false};
  bool fail_write{false};
  int write_errno{5};  // EIO
  bool inject_pollerr{false};
  bool inject_pollnval{false};
  int inject_eintr_once{0};
  bool capture_tx{true};
  std::function<void(const struct canfd_frame &)> on_tx_frame;
};

void reset_mock_socketcan();
MockSocketCanConfig & mock_socketcan_config();

int mock_socketcan_open_fd_count();
int mock_socketcan_tx_count();
int mock_socketcan_ppoll_calls();
int64_t mock_socketcan_last_ppoll_timeout_ns();
void mock_socketcan_reset_counters();
std::vector<struct canfd_frame> mock_socketcan_captured_tx();

bool mock_socketcan_inject_rx(const struct canfd_frame & frame);

}  // namespace host_test

#endif  // TESTS_HOST_STUBS_SOCKETCAN_MOCK_SOCKETCAN_HPP_
