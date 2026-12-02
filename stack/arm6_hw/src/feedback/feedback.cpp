// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The return path: what came back from the bus and what it means.
//
// Query assembly, frame parsing, per-joint state mapping, staleness and the
// read() verdict. This unit never sends a command frame.

#include "arm6_hw/moteus_system.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "arm6_hw/param_util.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace arm6_hw
{

hardware_interface::return_type MoteusJointSystem::read(
    const rclcpp::Time &, const rclcpp::Duration &)
  {
    if (!transport_) {
      return hardware_interface::return_type::ERROR;
    }

    if (active_ && query_feedback_on_write_ && feedback_initialized_ && !feedback_is_stale()) {
      return hardware_interface::return_type::OK;
    }

    try {
      return handle_feedback_result(query_and_update_state(), "read");
    } catch (const std::exception & e) {
      ++lost_polls_;
      RCLCPP_WARN(
        logger_, "WARN read-failed error=%s lost_polls=%d limit=%d",
        e.what(), lost_polls_, max_lost_polls_);
      return lost_polls_ > max_lost_polls_ ?
        hardware_interface::return_type::ERROR :
        hardware_interface::return_type::OK;
    }
  }


bool MoteusJointSystem::feedback_is_stale() const
  {
    if (!std::isfinite(stale_after_s_) || stale_after_s_ <= 0.0) {
      return false;
    }
    return !stale_joint_ids(std::chrono::steady_clock::now()).empty();
  }


std::vector<int> MoteusJointSystem::stale_joint_ids(std::chrono::steady_clock::time_point now) const
  {
    std::vector<int> stale;
    if (!std::isfinite(stale_after_s_) || stale_after_s_ <= 0.0) {
      return stale;
    }

    const auto stale_after = std::chrono::duration<double>(stale_after_s_);
    for (const auto & joint : joints_) {
      if (!joint.feedback_seen || (now - joint.last_feedback_time) > stale_after) {
        stale.push_back(joint.motor_id);
      }
    }
    return stale;
  }


MoteusJointSystem::FeedbackSummary MoteusJointSystem::parse_and_update_replies(
    const std::vector<mjbots::moteus::CanFdFrame> & replies)
  {
    FeedbackSummary summary;
    std::vector<bool> joint_seen(joints_.size(), false);
    const auto now = std::chrono::steady_clock::now();

    for (const auto & reply : replies) {
      for (std::size_t i = 0; i < joints_.size(); ++i) {
        auto & joint = joints_[i];
        if (reply.source != joint.motor_id) {
          continue;
        }

        const auto result = mjbots::moteus::Query::Parse(reply.data, reply.size);
        if (std::isfinite(result.position)) {
          joint.state_position = joint.direction * result.position * kTwoPi;
        }
        if (std::isfinite(result.velocity)) {
          joint.state_velocity = joint.direction * result.velocity * kTwoPi;
        }
        if (std::isfinite(result.torque)) {
          joint.state_effort = result.torque;
        }
        joint.feedback_seen = true;
        joint.last_feedback_time = now;
        if (!joint_seen[i]) {
          joint_seen[i] = true;
          summary.seen.push_back(joint.motor_id);
        }
        break;
      }
    }

    for (std::size_t i = 0; i < joints_.size(); ++i) {
      if (joint_seen[i]) {
        ++summary.updated;
      } else {
        summary.missing.push_back(joints_[i].motor_id);
      }
    }

    if (summary.updated > 0) {
      feedback_initialized_ = true;
    }

    return summary;
  }


MoteusJointSystem::FeedbackSummary MoteusJointSystem::query_and_update_state()
  {
    std::vector<mjbots::moteus::CanFdFrame> frames;
    frames.reserve(joints_.size());
    for (const auto & joint : joints_) {
      frames.push_back(controllers_.at(joint.motor_id)->MakeQuery(&query_format_));
    }

    std::vector<mjbots::moteus::CanFdFrame> replies;
    transport_->BlockingCycle(frames.data(), frames.size(), &replies);
    return parse_and_update_replies(replies);
  }


hardware_interface::return_type MoteusJointSystem::handle_feedback_result(
    const FeedbackSummary & feedback,
    const char * phase)
  {
    if (feedback.updated == joints_.size()) {
      lost_polls_ = 0;
      return hardware_interface::return_type::OK;
    }

    const auto stale = stale_joint_ids(std::chrono::steady_clock::now());
    if (feedback_initialized_ && stale.empty()) {
      lost_polls_ = 0;
      RCLCPP_DEBUG(
        logger_,
        "DEBUG feedback-partial phase=%s got=%zu want=%zu seen=[%s] missing=[%s] all_fresh=true",
        phase, feedback.updated, joints_.size(),
        join_ids(feedback.seen).c_str(), join_ids(feedback.missing).c_str());
      return hardware_interface::return_type::OK;
    }

    ++lost_polls_;
    if (lost_polls_ == 1 || lost_polls_ % 100 == 0) {
      RCLCPP_WARN(
        logger_,
        "WARN feedback-incomplete phase=%s got=%zu want=%zu seen=[%s] missing=[%s] "
        "stale=[%s] lost_polls=%d",
        phase, feedback.updated, joints_.size(),
        join_ids(feedback.seen).c_str(), join_ids(feedback.missing).c_str(),
        join_ids(stale).c_str(), lost_polls_);
    }
    return lost_polls_ > max_lost_polls_ ?
      hardware_interface::return_type::ERROR :
      hardware_interface::return_type::OK;
  }


std::string MoteusJointSystem::join_ids(const std::vector<int> & ids)
  {
    std::ostringstream out;
    for (std::size_t i = 0; i < ids.size(); ++i) {
      if (i != 0) {
        out << ",";
      }
      out << ids[i];
    }
    return out.str();
  }

}  // namespace arm6_hw
