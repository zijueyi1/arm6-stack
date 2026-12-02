// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.
//
// The startup gate: is the feedback loop closed enough to start?
//
// The start gate is a named function rather than a block inside on_configure,
// so the decision and every number behind it have one place to live.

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

MoteusJointSystem::FeedbackSummary MoteusJointSystem::acquire_startup_feedback()
  {
    FeedbackSummary feedback;
    for (int attempt = 1; attempt <= startup_query_attempts_; ++attempt) {
      feedback = query_and_update_state();
      if (feedback.updated == joints_.size()) {
        break;
      }
      RCLCPP_WARN(
        logger_,
        "WARN startup-feedback-short attempt=%d/%d got=%zu want=%zu seen=[%s] missing=[%s]",
        attempt, startup_query_attempts_, feedback.updated, joints_.size(),
        join_ids(feedback.seen).c_str(), join_ids(feedback.missing).c_str());
      if (attempt < startup_query_attempts_) {
        std::this_thread::sleep_for(
          std::chrono::duration<double, std::milli>(startup_query_sleep_ms_));
      }
    }
    return feedback;
  }

}  // namespace arm6_hw
