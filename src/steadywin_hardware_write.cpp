#include "steadywin_can_hardware/steadywin_hardware.hpp"

namespace steadywin_can_hardware
{
bool SteadyWinHardware::write_command_for_joint(size_t joint_index) {
  switch (control_modes_[joint_index]) {
  case ControlMode::Position:
    return write_position_command(joint_index);
  case ControlMode::Velocity:
    return write_velocity_command(joint_index);
  case ControlMode::Mit:
    return write_mit_command(joint_index);
  default:
    RCLCPP_ERROR(get_logger(), "Unsupported control mode for joint '%s'",
                 info_.joints[joint_index].name.c_str());
    return false;
  }
}

hardware_interface::return_type
SteadyWinHardware::write(const rclcpp::Time & /*time*/,
                         const rclcpp::Duration & /*period*/) {
  if (!torque_enabled_.load()) {
    return hardware_interface::return_type::OK;
  }

  std::lock_guard<std::mutex> lock(can_mutex_);
  if (!torque_enabled_.load()) {
    return hardware_interface::return_type::OK;
  }
  if (can_socket_ < 0) {
    RCLCPP_ERROR(get_logger(),
                 "Cannot write motor commands: CAN socket is not open");
    return hardware_interface::return_type::ERROR;
  }

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    if (!write_command_for_joint(i)) {
      return hardware_interface::return_type::ERROR;
    }
  }

  return hardware_interface::return_type::OK;
}
}  // namespace steadywin_can_hardware
