#include "steadywin_can_hardware/steadywin_hardware.hpp"

#include "can_utils.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>

namespace steadywin_can_hardware
{
bool SteadyWinHardware::write_mit_command(size_t joint_index) {
  const uint32_t node_id = node_ids_[joint_index];
  const double position_rad = hw_position_commands_rad_[joint_index];
  const double velocity_rad_per_second =
      hw_velocity_commands_rad_per_second_[joint_index];
  const double kp = hw_kp_commands_[joint_index];
  const double kd = hw_kd_commands_[joint_index];
  const double torque_nm = hw_torque_commands_nm_[joint_index];

  if (!std::isfinite(position_rad) || !std::isfinite(velocity_rad_per_second) ||
      !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(torque_nm)) {
    RCLCPP_ERROR(get_logger(), "Non-finite MIT command for CAN node %u",
                 node_id);
    return false;
  }

  uint8_t data[CAN_MAX_DLEN]{};
  detail::encode_mit_control(position_rad, velocity_rad_per_second, kp, kd,
                             torque_nm, data);
  if (!detail::send_can_frame(
          can_socket_, (node_id << 5) + detail::CMD_MIT_CONTROL, data)) {
    RCLCPP_ERROR(get_logger(),
                 "Failed to send MIT command to CAN node %u: %s", node_id,
                 std::strerror(errno));
    return false;
  }
  return true;
}
}  // namespace steadywin_can_hardware
