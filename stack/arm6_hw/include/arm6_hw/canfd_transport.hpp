// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The project's own implementation of mjbots::moteus::Transport over a raw
// CAN-FD socket. Everything here is the adapter: opening the socket, packing and
// unpacking frames, and deciding when a poll cycle is finished. The Moteus
// protocol itself lives in third_party/moteus (Apache-2.0, mjbots) and is not
// reimplemented.

#ifndef ARM6_HW__CANFD_TRANSPORT_HPP_
#define ARM6_HW__CANFD_TRANSPORT_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "moteus.h"

namespace arm6_hw
{

#ifdef MJBOTS_MOTEUS_ENABLE_SOCKETCAN
class CanFdTransport : public mjbots::moteus::Transport
{
public:
  struct Options
  {
    std::string ifname{"can0"};
    bool disable_brs{false};
    bool ignore_errors{false};
    uint32_t min_ok_wait_ns{0};
    uint32_t min_rcv_wait_ns{50000000};
    uint32_t poll_grace_ns{2000000};
    uint32_t final_wait_ns{50000};
    int max_pipeline{-1};
  };

  explicit CanFdTransport(const Options & options);

  ~CanFdTransport();

  void Cycle(
    const mjbots::moteus::CanFdFrame * frames,
    size_t size,
    std::vector<mjbots::moteus::CanFdFrame> * replies,
    mjbots::moteus::CompletionCallback completed_callback);

  void BlockingCycle(
    const mjbots::moteus::CanFdFrame * frames,
    size_t size,
    std::vector<mjbots::moteus::CanFdFrame> * replies);

  void Post(std::function<void()> callback);

  uint64_t error_frame_count() const { return error_frame_count_; }

private:
  struct ConsumeCount
  {
    int rcv{0};
    int ok{0};
  };

  static int64_t now_ns();

  static void throw_errno(const std::string & message);

  static void set_nonblock(int fd);

  static int open_socket(const std::string & ifname);

  static size_t round_up_dlc(size_t size);

  void do_cycle(
    const mjbots::moteus::CanFdFrame * frames,
    size_t size,
    std::vector<mjbots::moteus::CanFdFrame> * replies);

  void send_canfd_frame(const mjbots::moteus::CanFdFrame & frame);

  bool any_expected_reply(const std::vector<int> * expected_reply_count) const;

  void check_replies(
    std::vector<mjbots::moteus::CanFdFrame> * replies,
    bool wait,
    int expected_ok_count,
    std::vector<int> * expected_reply_count);

  ConsumeCount consume_data(
    std::vector<mjbots::moteus::CanFdFrame> * replies,
    std::vector<int> * expected_reply_count);

  Options options_;
  int socket_{-1};
  uint64_t error_frame_count_{0};
  int64_t last_error_log_ns_{0};
};
#endif

}  // namespace arm6_hw

#endif  // ARM6_HW__CANFD_TRANSPORT_HPP_
