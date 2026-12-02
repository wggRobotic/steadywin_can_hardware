#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace steadywin_can_hardware
{
class SteadyWinHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SteadyWinHardware)
  ~SteadyWinHardware() override;
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class ControlMode : uint8_t
  {
    Position,
    Velocity,
    Mit
  };

  void handle_set_torque_enabled(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  bool apply_torque_state(bool enable);
  bool send_controller_mode(uint32_t node_id, ControlMode mode);
  bool initialize_setpoints_from_motor_state();
  bool write_command_for_joint(size_t joint_index);
  bool write_position_command(size_t joint_index);
  bool write_velocity_command(size_t joint_index);
  bool write_mit_command(size_t joint_index);

  int can_socket_{-1};
  std::atomic<bool> torque_enabled_{true};
  std::mutex can_mutex_;

  rclcpp::Node::SharedPtr service_node_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr torque_srv_;
  std::thread spin_thread_;
  std::atomic<bool> stop_spin_thread_{false};

  std::vector<double> hw_position_commands_rad_;
  std::vector<double> hw_velocity_commands_rad_per_second_;
  std::vector<double> hw_kp_commands_;
  std::vector<double> hw_kd_commands_;
  std::vector<double> hw_torque_commands_nm_;
  std::vector<ControlMode> control_modes_;
  std::vector<double> hw_positions_rad_;
  std::vector<double> hw_velocities_rad_per_second_;
  std::vector<uint32_t> node_ids_;
  std::vector<double> hw_efforts_nm_;
  std::vector<double> hw_torque_setpoints_nm_;
  std::vector<double> hw_iq_setpoints_;
  std::vector<double> hw_iq_measured_;
  std::vector<double> hw_vbus_;
  std::vector<double> hw_ibus_;
  std::vector<double> hw_axis_errors_;
  std::vector<double> hw_axis_states_;
  std::vector<double> hw_axis_flags_;
  std::vector<double> hw_protocol_versions_;
  std::vector<double> hw_hardware_majors_;
  std::vector<double> hw_hardware_minors_;
  std::vector<double> hw_hardware_revisions_;
  std::vector<double> hw_firmware_majors_;
  std::vector<double> hw_firmware_minors_;
  std::vector<double> hw_firmware_patches_;
  std::vector<bool> firmware_version_requested_;
  std::vector<double> hw_system_errors_;
  std::vector<double> hw_motor_errors_;
  std::vector<double> hw_encoder_errors_;
  std::vector<double> hw_controller_errors_;
  std::vector<int> pending_error_types_;
  std::vector<size_t> next_error_type_indices_;
  std::vector<std::chrono::steady_clock::time_point> error_request_times_;
  std::chrono::steady_clock::time_point last_poll_time_;
};
}  // namespace steadywin_can_hardware
