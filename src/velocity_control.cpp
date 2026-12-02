#include "steadywin_can_hardware/steadywin_hardware.hpp"

#include "can_utils.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>

namespace steadywin_can_hardware
{
bool SteadyWinHardware::write_velocity_command(size_t joint_index) {
  const uint32_t node_id = node_ids_[joint_index];
  const double velocity_rad_per_second =
      hw_velocity_commands_rad_per_second_[joint_index];
  if (!std::isfinite(velocity_rad_per_second)) {
    RCLCPP_ERROR(get_logger(),
                 "Non-finite velocity command for CAN node %u", node_id);
    return false;
  }

  uint8_t data[CAN_MAX_DLEN]{};
  detail::encode_f32_le(
      detail::joint_radians_per_second_to_rotor_revolutions_per_second(
          velocity_rad_per_second),
      data);
  if (!detail::send_can_frame(
          can_socket_, (node_id << 5) + detail::CMD_SET_INPUT_VEL, data)) {
    RCLCPP_ERROR(get_logger(),
                 "Failed to send velocity command to CAN node %u: %s", node_id,
                 std::strerror(errno));
    return false;
  }
  return true;
}
}  // namespace steadywin_can_hardware
