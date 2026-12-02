// SPDX-License-Identifier: MIT
// Lightweight rclcpp stub (Node, Parameters, Subscription, Executor) for host tests.

#ifndef TESTS_HOST_STUBS_ROS2_RCLCPP_RCLCPP_HPP_
#define TESTS_HOST_STUBS_ROS2_RCLCPP_RCLCPP_HPP_

#include "rclcpp/logger.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <variant>
#include <vector>

namespace rclcpp
{

class Time
{
public:
  Time() = default;
};

class Duration
{
public:
  Duration() = default;
};

class QoS
{
public:
  explicit QoS(std::size_t depth) : depth_(depth) {}
  std::size_t depth() const { return depth_; }

private:
  std::size_t depth_{10};
};

class Parameter
{
public:
  using Value = std::variant<double, int, std::string, bool>;

  Parameter() = default;
  explicit Parameter(Value v) : value_(std::move(v)) {}

  double as_double() const
  {
    if (std::holds_alternative<double>(value_)) {
      return std::get<double>(value_);
    }
    if (std::holds_alternative<int>(value_)) {
      return static_cast<double>(std::get<int>(value_));
    }
    if (std::holds_alternative<std::string>(value_)) {
      return std::strtod(std::get<std::string>(value_).c_str(), nullptr);
    }
    return 0.0;
  }

  int as_int() const
  {
    if (std::holds_alternative<int>(value_)) {
      return std::get<int>(value_);
    }
    if (std::holds_alternative<double>(value_)) {
      return static_cast<int>(std::get<double>(value_));
    }
    if (std::holds_alternative<std::string>(value_)) {
      return static_cast<int>(std::strtol(std::get<std::string>(value_).c_str(), nullptr, 10));
    }
    return 0;
  }

  std::string as_string() const
  {
    if (std::holds_alternative<std::string>(value_)) {
      return std::get<std::string>(value_);
    }
    return "";
  }

private:
  Value value_{0.0};
};

namespace detail
{

inline std::unordered_map<std::string, std::string> & cli_param_overrides()
{
  static std::unordered_map<std::string, std::string> overrides;
  return overrides;
}

inline std::atomic<int> & live_node_counter()
{
  static std::atomic<int> counter{0};
  return counter;
}

inline std::atomic<bool> & ok_flag()
{
  static std::atomic<bool> flag{true};
  return flag;
}

}  // namespace detail

inline bool ok()
{
  return detail::ok_flag().load();
}

inline void init(int argc, char * argv[])
{
  detail::ok_flag().store(true);
  detail::cli_param_overrides().clear();
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "-p" && (i + 1) < argc) {
      std::string kv(argv[++i]);
      const auto pos = kv.find(":=");
      if (pos != std::string::npos) {
        detail::cli_param_overrides()[kv.substr(0, pos)] = kv.substr(pos + 2);
      }
    }
  }
}

inline void shutdown()
{
  detail::ok_flag().store(false);
}

template<typename Rep, typename Period>
inline void sleep_for(const std::chrono::duration<Rep, Period> &)
{
}

template<typename MsgT>
class Subscription
{
public:
  using SharedPtr = std::shared_ptr<Subscription<MsgT>>;
  using Callback = std::function<void(typename MsgT::SharedPtr)>;

  explicit Subscription(Callback cb) : cb_(std::move(cb)) {}

  void deliver(const typename MsgT::SharedPtr & msg) const
  {
    if (cb_) {
      cb_(msg);
    }
  }

private:
  Callback cb_;
};

class Node
{
public:
  using SharedPtr = std::shared_ptr<Node>;

  explicit Node(std::string name) : name_(std::move(name)), logger_(name_)
  {
    detail::live_node_counter().fetch_add(1);
  }

  ~Node()
  {
    detail::live_node_counter().fetch_sub(1);
  }

  static SharedPtr make_shared(const std::string & name)
  {
    return std::make_shared<Node>(name);
  }

  static int live_node_count()
  {
    return detail::live_node_counter().load();
  }

  Logger get_logger() const { return logger_; }
  const std::string & get_name() const { return name_; }

  void declare_parameter(const std::string & name, double default_val)
  {
    const auto it = detail::cli_param_overrides().find(name);
    if (it != detail::cli_param_overrides().end()) {
      params_[name] = Parameter(std::strtod(it->second.c_str(), nullptr));
    } else {
      params_[name] = Parameter(default_val);
    }
  }

  void declare_parameter(const std::string & name, int default_val)
  {
    const auto it = detail::cli_param_overrides().find(name);
    if (it != detail::cli_param_overrides().end()) {
      params_[name] = Parameter(static_cast<int>(std::strtol(it->second.c_str(), nullptr, 10)));
    } else {
      params_[name] = Parameter(default_val);
    }
  }

  void declare_parameter(const std::string & name, const std::string & default_val)
  {
    const auto it = detail::cli_param_overrides().find(name);
    if (it != detail::cli_param_overrides().end()) {
      params_[name] = Parameter(it->second);
    } else {
      params_[name] = Parameter(default_val);
    }
  }

  Parameter get_parameter(const std::string & name) const
  {
    const auto it = params_.find(name);
    return it == params_.end() ? Parameter() : it->second;
  }

  template<typename MsgT, typename CallbackT>
  typename Subscription<MsgT>::SharedPtr create_subscription(
    const std::string &, const QoS &, CallbackT && cb)
  {
    return std::make_shared<Subscription<MsgT>>(std::forward<CallbackT>(cb));
  }

private:
  std::string name_;
  Logger logger_;
  std::unordered_map<std::string, Parameter> params_;
};

namespace executors
{

class SingleThreadedExecutor
{
public:
  void add_node(const Node::SharedPtr & node) { nodes_.push_back(node); }

  template<typename Rep, typename Period>
  void spin_some(const std::chrono::duration<Rep, Period> &) {}

  void remove_node(const Node::SharedPtr & node)
  {
    nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
  }

private:
  std::vector<Node::SharedPtr> nodes_;
};

}  // namespace executors

}  // namespace rclcpp

#endif  // TESTS_HOST_STUBS_ROS2_RCLCPP_RCLCPP_HPP_
