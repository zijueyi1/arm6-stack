// SPDX-License-Identifier: MIT
// Lightweight rclcpp::Logger and logging macros for host unit tests.

#ifndef TESTS_HOST_STUBS_ROS2_RCLCPP_LOGGER_HPP_
#define TESTS_HOST_STUBS_ROS2_RCLCPP_LOGGER_HPP_

#include <string>

namespace rclcpp
{

class Logger
{
public:
  explicit Logger(std::string name = "host") : name_(std::move(name)) {}
  const std::string & name() const { return name_; }

private:
  std::string name_;
};

inline Logger get_logger(const std::string & name)
{
  return Logger(name);
}

namespace detail
{
inline void consume_log(const Logger &, const char *, ...) {}
}  // namespace detail

}  // namespace rclcpp

#define RCLCPP_DEBUG(logger, ...) ::rclcpp::detail::consume_log((logger), __VA_ARGS__)
#define RCLCPP_INFO(logger, ...) ::rclcpp::detail::consume_log((logger), __VA_ARGS__)
#define RCLCPP_WARN(logger, ...) ::rclcpp::detail::consume_log((logger), __VA_ARGS__)
#define RCLCPP_ERROR(logger, ...) ::rclcpp::detail::consume_log((logger), __VA_ARGS__)

#endif  // TESTS_HOST_STUBS_ROS2_RCLCPP_LOGGER_HPP_
