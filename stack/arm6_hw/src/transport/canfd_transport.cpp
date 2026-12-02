// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// SocketCAN implementation of arm6_hw::CanFdTransport.
//
// This translation unit deliberately includes no ROS headers. It is the only
// part of the C++ tree that can be compiled, reviewed and reasoned about on its
// own, and tools/check_transport.sh compiles exactly this file.

#include "arm6_hw/canfd_transport.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <thread>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

namespace arm6_hw
{

namespace
{
constexpr int64_t kCanErrorLogIntervalNs = 1000000000LL;
}  // namespace

#ifdef MJBOTS_MOTEUS_ENABLE_SOCKETCAN
CanFdTransport::CanFdTransport(const Options & options)
  : options_(options), socket_(open_socket(options_.ifname))
  {
  }


CanFdTransport::~CanFdTransport()
  {
    if (socket_ >= 0) {
      ::close(socket_);
    }
  }


void CanFdTransport::Cycle(
    const mjbots::moteus::CanFdFrame * frames,
    size_t size,
    std::vector<mjbots::moteus::CanFdFrame> * replies,
    mjbots::moteus::CompletionCallback completed_callback)
  {
    try {
      do_cycle(frames, size, replies);
      completed_callback(0);
    } catch (const std::exception &) {
      completed_callback(EIO);
    }
  }


void CanFdTransport::BlockingCycle(
    const mjbots::moteus::CanFdFrame * frames,
    size_t size,
    std::vector<mjbots::moteus::CanFdFrame> * replies)
  {
    do_cycle(frames, size, replies);
  }


void CanFdTransport::Post(std::function<void()> callback)
  {
    callback();
  }


int64_t CanFdTransport::now_ns()
  {
    struct timespec ts = {};
    ::clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
      static_cast<int64_t>(ts.tv_nsec);
  }


void CanFdTransport::throw_errno(const std::string & message)
  {
    throw std::runtime_error(message + ": " + std::strerror(errno));
  }


void CanFdTransport::set_nonblock(int fd)
  {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
      throw_errno("error getting CAN socket flags");
    }
    if (::fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0) {
      throw_errno("error setting CAN socket nonblocking mode");
    }
  }


int CanFdTransport::open_socket(const std::string & ifname)
  {
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
      throw_errno("error opening CAN socket");
    }

    try {
      set_nonblock(fd);

      struct ifreq ifr = {};
      std::strncpy(&ifr.ifr_name[0], ifname.c_str(), sizeof(ifr.ifr_name) - 1);
      if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        throw_errno("could not find CAN interface " + ifname);
      }

      const int enable_canfd = 1;
      if (::setsockopt(
          fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd)) != 0)
      {
        throw_errno("could not enable CAN-FD mode");
      }

      struct sockaddr_can addr = {};
      addr.can_family = AF_CAN;
      addr.can_ifindex = ifr.ifr_ifindex;
      if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
        throw_errno("could not bind CAN interface " + ifname);
      }
    } catch (...) {
      ::close(fd);
      throw;
    }

    return fd;
  }


size_t CanFdTransport::round_up_dlc(size_t size)
  {
    if (size <= 8) {return size;}
    if (size <= 12) {return 12;}
    if (size <= 16) {return 16;}
    if (size <= 20) {return 20;}
    if (size <= 24) {return 24;}
    if (size <= 32) {return 32;}
    if (size <= 48) {return 48;}
    if (size <= 64) {return 64;}
    return size;
  }


void CanFdTransport::do_cycle(
    const mjbots::moteus::CanFdFrame * frames,
    size_t size,
    std::vector<mjbots::moteus::CanFdFrame> * replies)
  {
    if (replies) {
      replies->clear();
    }

    check_replies(nullptr, false, 0, nullptr);

    const size_t advance = options_.max_pipeline < 0 ?
      size : static_cast<size_t>(options_.max_pipeline);
    if (size > 0 && advance == 0) {
      throw std::runtime_error("max_pipeline must be non-zero");
    }

    std::vector<int> expected_reply_count;
    for (size_t start = 0; start < size; start += advance) {
      int expected_ok_count = 0;
      std::fill(expected_reply_count.begin(), expected_reply_count.end(), 0);

      for (size_t i = start; i < (start + advance) && i < size; ++i) {
        ++expected_ok_count;
        send_canfd_frame(frames[i]);
        if (frames[i].reply_required) {
          if ((frames[i].destination + 1) >
            static_cast<int>(expected_reply_count.size()))
          {
            expected_reply_count.resize(frames[i].destination + 1);
          }
          ++expected_reply_count[frames[i].destination];
        }
      }

      check_replies(replies, true, expected_ok_count, &expected_reply_count);
    }
  }


void CanFdTransport::send_canfd_frame(const mjbots::moteus::CanFdFrame & frame)
  {
    struct canfd_frame send_frame = {};
    send_frame.can_id = frame.arbitration_id;
    if (send_frame.can_id >= 0x7ff) {
      send_frame.can_id |= CAN_EFF_FLAG;
    }
    send_frame.len = round_up_dlc(frame.size);
    std::memcpy(send_frame.data, frame.data, frame.size);
    if (send_frame.len != frame.size) {
      std::memset(&send_frame.data[frame.size], 0x50, send_frame.len - frame.size);
    }

    using Frame = mjbots::moteus::CanFdFrame;
    send_frame.flags =
      ((frame.fdcan_frame == Frame::kDefault || frame.fdcan_frame == Frame::kForceOn) ?
      CANFD_FDF : 0) |
      (((frame.brs == Frame::kDefault && !options_.disable_brs) ||
      frame.brs == Frame::kForceOn) ? CANFD_BRS : 0);

    const auto written = ::write(socket_, &send_frame, sizeof(send_frame));
    if (!options_.ignore_errors && written < 0) {
      throw_errno("error writing CAN frame");
    }
  }


bool CanFdTransport::any_expected_reply(const std::vector<int> * expected_reply_count) const
  {
    if (!expected_reply_count) {
      return false;
    }
    return std::any_of(
      expected_reply_count->begin(), expected_reply_count->end(),
      [](int count) {return count > 0;});
  }


void CanFdTransport::check_replies(
    std::vector<mjbots::moteus::CanFdFrame> * replies,
    bool wait,
    int expected_ok_count,
    std::vector<int> * expected_reply_count)
  {
    const auto start = now_ns();
    auto end_time = start + (wait ?
      std::max(
        expected_ok_count != 0 ? options_.min_ok_wait_ns : 0,
        any_expected_reply(expected_reply_count) ? options_.min_rcv_wait_ns : 0) :
      options_.final_wait_ns);

    struct pollfd fds[1] = {};
    fds[0].fd = socket_;
    fds[0].events = POLLIN;

    int ok_count = 0;
    while (true) {
      const auto current = now_ns();
      const auto to_sleep_ns = std::max<int64_t>(0, end_time - current);
      struct timespec timeout = {};
      timeout.tv_sec = to_sleep_ns / 1000000000LL;
      timeout.tv_nsec = to_sleep_ns % 1000000000LL;
      fds[0].revents = 0;

      const int poll_ret = ::ppoll(fds, 1, &timeout, nullptr);
      if (poll_ret < 0) {
        if (errno == EINTR) {
          continue;
        }
        throw_errno("error polling CAN socket");
      }
      if (poll_ret == 0) {
        return;
      }
      if (fds[0].revents & POLLNVAL) {
        throw std::runtime_error("CAN socket file descriptor is invalid");
      }
      if ((fds[0].revents & POLLIN) == 0 && (fds[0].revents & (POLLERR | POLLHUP))) {
        if (now_ns() >= end_time) {
          return;
        }
        // SocketCAN can report POLLERR/POLLHUP while a frame is simply absent or the
        // bus is in an error state. Treat it as an incomplete cycle; the hardware
        // interface will reject startup if the closed-loop feedback count is short.
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        continue;
      }

      const auto consume_count = consume_data(replies, expected_reply_count);
      ok_count += consume_count.ok;

      if (wait && !any_expected_reply(expected_reply_count) &&
        ok_count >= expected_ok_count)
      {
        return;
      }

      if (consume_count.rcv || consume_count.ok) {
        end_time = now_ns() + options_.poll_grace_ns;
      } else if (now_ns() >= end_time) {
        return;
      }
    }
  }


CanFdTransport::ConsumeCount CanFdTransport::consume_data(
    std::vector<mjbots::moteus::CanFdFrame> * replies,
    std::vector<int> * expected_reply_count)
  {
    struct canfd_frame recv_frame = {};
    const auto read_result = ::read(socket_, &recv_frame, sizeof(recv_frame));
    if (read_result < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return {};
      }
      throw_errno("error reading CAN frame");
    }
    if (recv_frame.can_id & CAN_ERR_FLAG) {
      ++error_frame_count_;
      const int64_t now = now_ns();
      if (error_frame_count_ == 1 ||
        (now - last_error_log_ns_) >= kCanErrorLogIntervalNs)
      {
        last_error_log_ns_ = now;
        std::fprintf(
          stderr,
          "WARN canfd-error-frame ifname=%s err_class=0x%08" PRIx32 " count=%" PRIu64 "\n",
          options_.ifname.c_str(),
          static_cast<uint32_t>(recv_frame.can_id & CAN_ERR_MASK),
          error_frame_count_);
      }
      return {};
    }
    if (recv_frame.len > sizeof(recv_frame.data)) {
      throw std::runtime_error("received oversized CAN-FD frame");
    }

    mjbots::moteus::CanFdFrame this_frame;
    this_frame.arbitration_id = recv_frame.can_id & CAN_EFF_MASK;
    this_frame.destination = this_frame.arbitration_id & 0x7f;
    this_frame.source = (this_frame.arbitration_id >> 8) & 0x7f;
    this_frame.can_prefix = this_frame.arbitration_id >> 16;
    this_frame.brs = (recv_frame.flags & CANFD_BRS) ?
      mjbots::moteus::CanFdFrame::kForceOn :
      mjbots::moteus::CanFdFrame::kForceOff;
    this_frame.fdcan_frame = (recv_frame.flags & CANFD_FDF) ?
      mjbots::moteus::CanFdFrame::kForceOn :
      mjbots::moteus::CanFdFrame::kForceOff;
    std::memcpy(this_frame.data, recv_frame.data, recv_frame.len);
    this_frame.size = recv_frame.len;

    if (expected_reply_count &&
      this_frame.source < static_cast<int>(expected_reply_count->size()))
    {
      (*expected_reply_count)[this_frame.source] =
        std::max((*expected_reply_count)[this_frame.source] - 1, 0);
    }

    if (replies) {
      replies->emplace_back(std::move(this_frame));
    }

    return {1, 1};
  }

#endif

}  // namespace arm6_hw
