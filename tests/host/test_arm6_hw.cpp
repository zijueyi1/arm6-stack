// SPDX-License-Identifier: MIT
// Host behavioral tests for arm6_hw lifecycle, startup, command, and feedback.

#include "arm6_hw/moteus_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "mock_socketcan.hpp"
#include "moteus_multiplex.h"
#include "moteus_protocol.h"

#include <cassert>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

hardware_interface::ComponentInfo make_joint(const std::string & name, int motor_id)
{
  hardware_interface::ComponentInfo j;
  j.name = name;
  j.parameters["motor_id"] = std::to_string(motor_id);
  j.command_interfaces.push_back({hardware_interface::HW_IF_POSITION, "", {}});
  j.command_interfaces.push_back({hardware_interface::HW_IF_VELOCITY, "", {}});
  j.state_interfaces.push_back({hardware_interface::HW_IF_POSITION, "0.0", {}});
  j.state_interfaces.push_back({hardware_interface::HW_IF_VELOCITY, "0.0", {}});
  return j;
}

hardware_interface::HardwareInfo make_base_info(
  std::unordered_map<std::string, std::string> extra_params = {})
{
  hardware_interface::HardwareInfo info;
  info.name = "arm6";
  info.hardware_parameters["transport"] = "socketcan";
  info.hardware_parameters["can_interface"] = "can0";
  info.hardware_parameters["read_timeout_ms"] = "2.0";
  info.hardware_parameters["poll_grace_ms"] = "0.5";
  info.hardware_parameters["final_wait_ms"] = "0.05";
  info.hardware_parameters["startup_query_attempts"] = "2";
  info.hardware_parameters["startup_query_sleep_ms"] = "1.0";
  info.hardware_parameters["max_lost_polls"] = "0";
  info.hardware_parameters["gripper_enabled"] = "false";
  for (const auto & kv : extra_params) {
    info.hardware_parameters[kv.first] = kv.second;
  }
  info.joints.push_back(make_joint("Joint1", 1));
  info.joints.push_back(make_joint("Joint2", 2));
  return info;
}

struct canfd_frame make_moteus_reply(int motor_id, float pos_turns, float vel_turns_s)
{
  mjbots::moteus::CanData payload;
  mjbots::moteus::WriteCanData writer(&payload);
  writer.Write<uint8_t>(mjbots::moteus::Multiplex::kReplyFloat | 2);
  writer.WriteVaruint(mjbots::moteus::Register::kPosition);
  writer.Write<float>(pos_turns);
  writer.Write<float>(vel_turns_s);

  struct canfd_frame f = {};
  f.can_id = CAN_EFF_FLAG | (static_cast<uint32_t>(motor_id) << 8);
  f.len = payload.size;
  f.flags = CANFD_FDF | CANFD_BRS;
  std::memcpy(f.data, payload.data, payload.size);
  return f;
}

void install_auto_reply(const std::vector<int> & ids)
{
  host_test::mock_socketcan_config().on_tx_frame = [ids](const struct canfd_frame & tx) {
      const int dest = static_cast<int>(tx.can_id & 0x7fU);
      for (int id : ids) {
        if (id == dest) {
          host_test::mock_socketcan_inject_rx(make_moteus_reply(id, 0.1f * id, 0.0f));
        }
      }
    };
}

void test_on_activate_failure_keeps_active_false()
{
  host_test::reset_mock_socketcan();

  arm6_hw::MoteusJointSystem sys;
  auto info = make_base_info({
    {"allow_start_without_feedback", "true"},
    {"query_feedback_on_write", "true"},
    {"max_lost_polls", "0"},
  });

  assert(sys.on_init(info) == hardware_interface::CallbackReturn::SUCCESS);
  assert(sys.on_configure(rclcpp_lifecycle::State()) == hardware_interface::CallbackReturn::SUCCESS);

  // Force send_hold_current_commands() inside on_activate() to fail (write error
  // and missing feedback with max_lost_polls=0).
  host_test::mock_socketcan_config().fail_write = true;
  const auto act_ret = sys.on_activate(rclcpp_lifecycle::State());
  assert(act_ret == hardware_interface::CallbackReturn::ERROR);

  // Observable safety contract: active_ must stay false so write() sends 0 frames
  // and returns OK even while the bus would fail/send position frames if active_.
  host_test::mock_socketcan_reset_counters();
  const auto write_ret = sys.write(rclcpp::Time(), rclcpp::Duration());
  assert(write_ret == hardware_interface::return_type::OK);
  assert(host_test::mock_socketcan_tx_count() == 0);

  // Also test failed hold via missing replies (fail_write=false, max_lost_polls=0).
  host_test::mock_socketcan_config().fail_write = false;
  assert(sys.on_activate(rclcpp_lifecycle::State()) == hardware_interface::CallbackReturn::ERROR);
  host_test::mock_socketcan_reset_counters();
  assert(sys.write(rclcpp::Time(), rclcpp::Duration()) == hardware_interface::return_type::OK);
  assert(host_test::mock_socketcan_tx_count() == 0);

  // Now enable replies: on_activate succeeds and write() transmits position frames.
  install_auto_reply({1, 2});
  assert(sys.on_activate(rclcpp_lifecycle::State()) == hardware_interface::CallbackReturn::SUCCESS);
  host_test::mock_socketcan_reset_counters();
  assert(sys.write(rclcpp::Time(), rclcpp::Duration()) == hardware_interface::return_type::OK);
  assert(host_test::mock_socketcan_tx_count() == 2);

  assert(sys.on_deactivate(rclcpp_lifecycle::State()) == hardware_interface::CallbackReturn::SUCCESS);
  host_test::mock_socketcan_reset_counters();
  assert(sys.write(rclcpp::Time(), rclcpp::Duration()) == hardware_interface::return_type::OK);
  assert(host_test::mock_socketcan_tx_count() == 0);

  assert(sys.on_cleanup(rclcpp_lifecycle::State()) == hardware_interface::CallbackReturn::SUCCESS);
  assert(host_test::mock_socketcan_open_fd_count() == 0);
}

void test_on_configure_error_paths_invoke_cleanup_resources()
{
  host_test::reset_mock_socketcan();
  assert(rclcpp::Node::live_node_count() == 0);

  {
    arm6_hw::MoteusJointSystem sys;

    // Path 1: unsupported transport returns ERROR and leaves no resources open.
    auto bad_transport = make_base_info({
      {"transport", "unsupported_bus"},
      {"gripper_enabled", "true"},
    });
    assert(sys.on_init(bad_transport) == hardware_interface::CallbackReturn::SUCCESS);
    assert(
      sys.on_configure(rclcpp_lifecycle::State()) ==
      hardware_interface::CallbackReturn::ERROR);
    assert(host_test::mock_socketcan_open_fd_count() == 0);
    assert(rclcpp::Node::live_node_count() == 0);

    // Path 2: feedback missing with allow_start_without_feedback=false opens transport
    // and starts gripper subscription thread, then MUST call cleanup_resources() before
    // returning ERROR.
    auto missing_fb = make_base_info({
      {"transport", "socketcan"},
      {"allow_start_without_feedback", "false"},
      {"gripper_enabled", "true"},
    });
    assert(sys.on_init(missing_fb) == hardware_interface::CallbackReturn::SUCCESS);
    assert(
      sys.on_configure(rclcpp_lifecycle::State()) ==
      hardware_interface::CallbackReturn::ERROR);
    assert(host_test::mock_socketcan_open_fd_count() == 0);
    assert(rclcpp::Node::live_node_count() == 0);

    // Second on_configure on the same instance must cleanly re-open socket and
    // start a fresh gripper subscription once feedback is present.
    install_auto_reply({1, 2});
    assert(
      sys.on_configure(rclcpp_lifecycle::State()) ==
      hardware_interface::CallbackReturn::SUCCESS);
    assert(host_test::mock_socketcan_open_fd_count() == 1);
    assert(rclcpp::Node::live_node_count() == 1);

    assert(sys.on_cleanup(rclcpp_lifecycle::State()) == hardware_interface::CallbackReturn::SUCCESS);
    assert(host_test::mock_socketcan_open_fd_count() == 0);
    assert(rclcpp::Node::live_node_count() == 0);

    // Path 3: socket open exception in CanFdTransport cleans up cleanly.
    host_test::reset_mock_socketcan();
    host_test::mock_socketcan_config().fail_ioctl = true;
    assert(
      sys.on_configure(rclcpp_lifecycle::State()) ==
      hardware_interface::CallbackReturn::ERROR);
    assert(host_test::mock_socketcan_open_fd_count() == 0);
    assert(rclcpp::Node::live_node_count() == 0);
  }
}

void test_on_init_validation_and_interface_exports()
{
  host_test::reset_mock_socketcan();
  arm6_hw::MoteusJointSystem sys;

  auto bad_kp = make_base_info({{"kp_nominal", "0.0"}});
  assert(sys.on_init(bad_kp) == hardware_interface::CallbackReturn::ERROR);

  auto bad_joint = make_base_info();
  bad_joint.joints[0].command_interfaces.pop_back();  // drop velocity command
  assert(sys.on_init(bad_joint) == hardware_interface::CallbackReturn::ERROR);

  auto valid = make_base_info();
  assert(sys.on_init(valid) == hardware_interface::CallbackReturn::SUCCESS);
  assert(sys.export_state_interfaces().size() == 4);
  assert(sys.export_command_interfaces().size() == 4);
}

}  // namespace

int main()
{
  test_on_activate_failure_keeps_active_false();
  test_on_configure_error_paths_invoke_cleanup_resources();
  test_on_init_validation_and_interface_exports();
  host_test::reset_mock_socketcan();
  std::cout << "test_arm6_hw: OK" << std::endl;
  return 0;
}
