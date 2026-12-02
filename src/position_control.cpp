#include "steadywin_can_hardware/steadywin_hardware.hpp"

#include "can_utils.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>

namespace steadywin_can_hardware
{
bool SteadyWinHardware::write_position_command(size_t joint_index) {
  const uint32_t node_id = node_ids_[joint_index];
  const double position_rad = hw_position_commands_rad_[joint_index];
  if (!std::isfinite(position_rad)) {
    RCLCPP_ERROR(get_logger(),
                 "Non-finite position command for CAN node %u", node_id);
    return false;
  }

  uint8_t data[CAN_MAX_DLEN]{};
  detail::encode_f32_le(
      detail::joint_radians_to_rotor_revolutions(position_rad), data);
  if (!detail::send_can_frame(
          can_socket_, (node_id << 5) + detail::CMD_SET_INPUT_POS, data)) {
    RCLCPP_ERROR(get_logger(),
                 "Failed to send position command to CAN node %u: %s", node_id,
                 std::strerror(errno));
    return false;
  }
  return true;
}
}  // namespace steadywin_can_hardware
