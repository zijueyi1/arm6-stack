// SPDX-License-Identifier: MIT
// Host behavioral tests for stack/arm6_hw/src/transport/canfd_transport.cpp.

#include "arm6_hw/canfd_transport.hpp"
#include "mock_socketcan.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <linux/can.h>
#include <stdexcept>
#include <thread>
#include <vector>

namespace
{

struct canfd_frame make_can_err_frame(uint32_t err_class)
{
  struct canfd_frame f = {};
  f.can_id = CAN_ERR_FLAG | err_class;
  f.len = 8;
  return f;
}

struct canfd_frame make_reply_frame(int source_id, int dest_id, uint8_t payload_byte)
{
  struct canfd_frame f = {};
  f.can_id = CAN_EFF_FLAG |
    ((static_cast<uint32_t>(source_id) & 0x7fU) << 8) |
    (static_cast<uint32_t>(dest_id) & 0x7fU);
  f.len = 8;
  f.flags = CANFD_FDF | CANFD_BRS;
  f.data[0] = payload_byte;
  return f;
}

void test_can_err_frame_increments_counter_without_throwing()
{
  host_test::reset_mock_socketcan();

  arm6_hw::CanFdTransport::Options opts;
  opts.ifname = "can0";
  opts.min_rcv_wait_ns = 25000000;  // 25 ms
  opts.poll_grace_ns = 2000000;     // 2 ms
  opts.final_wait_ns = 2000000;     // 2 ms

  arm6_hw::CanFdTransport transport(opts);
  assert(host_test::mock_socketcan_open_fd_count() == 1);
  assert(transport.error_frame_count() == 0);

  // Inject error frames before BlockingCycle so initial drain sees them.
  assert(host_test::mock_socketcan_inject_rx(make_can_err_frame(0x00000004U)));
  assert(host_test::mock_socketcan_inject_rx(make_can_err_frame(0x00000008U)));

  // Also inject one error frame followed by a valid reply right when TX happens.
  bool injected_in_cycle = false;
  host_test::mock_socketcan_config().on_tx_frame = [&](const struct canfd_frame &) {
      if (!injected_in_cycle) {
        injected_in_cycle = true;
        assert(host_test::mock_socketcan_inject_rx(make_can_err_frame(0x00000010U)));
        assert(host_test::mock_socketcan_inject_rx(make_reply_frame(2, 0, 0xA5)));
      }
    };

  mjbots::moteus::CanFdFrame tx;
  tx.arbitration_id = 0x8002;
  tx.destination = 2;
  tx.reply_required = true;
  tx.size = 5;
  tx.data[0] = 0x01;

  std::vector<mjbots::moteus::CanFdFrame> replies;
  transport.BlockingCycle(&tx, 1, &replies);

  assert(transport.error_frame_count() == 3);
  assert(replies.size() == 1);
  assert(replies[0].source == 2);
  assert(replies[0].data[0] == 0xA5);

  // Verify TX DLC rounding (5 bytes stays 5, 9 rounds to 12 with 0x50 pad) & EFF flag.
  auto captured = host_test::mock_socketcan_captured_tx();
  assert(captured.size() == 1);
  assert((captured[0].can_id & CAN_EFF_FLAG) != 0);
  assert(captured[0].len == 5);
}

void test_check_replies_honors_deadline_guard_on_timeout_and_error_burst()
{
  host_test::reset_mock_socketcan();

  arm6_hw::CanFdTransport::Options opts;
  opts.ifname = "can0";
  opts.min_ok_wait_ns = 0;
  opts.min_rcv_wait_ns = 18000000;  // 18 ms deadline
  opts.poll_grace_ns = 2000000;     // 2 ms
  opts.final_wait_ns = 200000;      // 0.2 ms

  arm6_hw::CanFdTransport transport(opts);

  mjbots::moteus::CanFdFrame tx;
  tx.arbitration_id = 0x8001;
  tx.destination = 1;
  tx.reply_required = true;
  tx.size = 9;
  std::memset(tx.data, 0x11, 9);

  // Case 1: no replies arrive; check_replies must exit around min_rcv_wait_ns.
  std::vector<mjbots::moteus::CanFdFrame> replies;
  const auto t0 = std::chrono::steady_clock::now();
  transport.BlockingCycle(&tx, 1, &replies);
  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();

  assert(replies.empty());
  assert(elapsed_ms >= 10 && elapsed_ms < 250);
  assert(host_test::mock_socketcan_ppoll_calls() >= 1);
  assert(host_test::mock_socketcan_last_ppoll_timeout_ns() >= 0);

  // Verify 9-byte payload padded to DLC 12 with 0x50.
  auto captured = host_test::mock_socketcan_captured_tx();
  assert(captured.size() == 1);
  assert(captured[0].len == 12);
  assert(captured[0].data[9] == 0x50 && captured[0].data[11] == 0x50);

  // Case 2: CAN_ERR_FLAG frames must NOT extend check_replies deadline forever.
  host_test::mock_socketcan_reset_counters();
  std::atomic<bool> stop_burst{false};
  std::thread burst([&]() {
      for (int i = 0; i < 6 && !stop_burst.load(); ++i) {
        host_test::mock_socketcan_inject_rx(make_can_err_frame(0x00000002U));
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
      }
    });

  const auto t1 = std::chrono::steady_clock::now();
  transport.BlockingCycle(&tx, 1, &replies);
  const auto burst_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t1).count();
  stop_burst.store(true);
  burst.join();

  assert(replies.empty());
  assert(transport.error_frame_count() >= 1);
  assert(burst_elapsed_ms < 250);

  // Case 3: POLLERR without POLLIN also respects end_time deadline guard.
  host_test::mock_socketcan_config().inject_pollerr = true;
  const auto t2 = std::chrono::steady_clock::now();
  transport.BlockingCycle(&tx, 1, &replies);
  const auto err_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t2).count();
  assert(err_elapsed_ms >= 10 && err_elapsed_ms < 250);
}

void test_cycle_error_callback_and_open_failure()
{
  host_test::reset_mock_socketcan();

  // Bad interface name causes open_socket to fail cleanly without leaking fd.
  host_test::mock_socketcan_config().reject_ifname = "missing0";
  bool threw = false;
  try {
    arm6_hw::CanFdTransport::Options bad_opts;
    bad_opts.ifname = "missing0";
    arm6_hw::CanFdTransport bad(bad_opts);
  } catch (const std::runtime_error &) {
    threw = true;
  }
  assert(threw);
  assert(host_test::mock_socketcan_open_fd_count() == 0);

  host_test::reset_mock_socketcan();
  arm6_hw::CanFdTransport::Options opts;
  opts.ifname = "can0";
  opts.max_pipeline = 0;
  opts.final_wait_ns = 100000;
  arm6_hw::CanFdTransport transport(opts);

  mjbots::moteus::CanFdFrame tx;
  tx.size = 4;
  int cb_errno = -1;
  transport.Cycle(&tx, 1, nullptr, [&](int err) { cb_errno = err; });
  assert(cb_errno == EIO);
}

}  // namespace

int main()
{
  test_can_err_frame_increments_counter_without_throwing();
  test_check_replies_honors_deadline_guard_on_timeout_and_error_burst();
  test_cycle_error_callback_and_open_failure();
  host_test::reset_mock_socketcan();
  std::cout << "test_canfd_transport: OK" << std::endl;
  return 0;
}
