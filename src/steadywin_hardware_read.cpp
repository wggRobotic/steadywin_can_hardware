#include "steadywin_can_hardware/steadywin_hardware.hpp"

#include "can_utils.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <linux/can.h>
#include <sys/socket.h>

namespace steadywin_can_hardware
{
hardware_interface::return_type
SteadyWinHardware::read(const rclcpp::Time & /*time*/,
                        const rclcpp::Duration & /*period*/) {
  std::lock_guard<std::mutex> lock(can_mutex_);
  if (can_socket_ < 0) {
    return hardware_interface::return_type::ERROR;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - last_poll_time_ >= std::chrono::milliseconds(50)) {
    last_poll_time_ = now;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      const uint32_t node_id = node_ids_[i];
      constexpr std::array<uint32_t, 4> poll_cmds = {
          detail::CMD_GET_ENCODER_ESTIMATES, detail::CMD_GET_IQ,
          detail::CMD_GET_BUS_VOLTAGE_CURRENT, detail::CMD_GET_TORQUES};
      if (!firmware_version_requested_[i] &&
          !detail::send_rtr_frame(can_socket_,
                                  (node_id << 5) | detail::CMD_GET_VERSION)) {
        RCLCPP_ERROR(get_logger(),
                     "Failed to request firmware version from CAN node %u: %s",
                     node_id, std::strerror(errno));
        return hardware_interface::return_type::ERROR;
      }
      firmware_version_requested_[i] = true;
      for (const uint32_t cmd_id : poll_cmds) {
        if (!detail::send_rtr_frame(can_socket_, (node_id << 5) | cmd_id)) {
          RCLCPP_ERROR(get_logger(),
                       "Failed to request telemetry from CAN node %u: %s",
                       node_id, std::strerror(errno));
          return hardware_interface::return_type::ERROR;
        }
      }

      if (pending_error_types_[i] >= 0 &&
          now - error_request_times_[i] >= std::chrono::milliseconds(500)) {
        pending_error_types_[i] = -1;
      }
      if (pending_error_types_[i] < 0) {
        const uint8_t error_type =
            detail::ERROR_TYPES[next_error_type_indices_[i]];
        if (!detail::send_can_frame(can_socket_,
                                    (node_id << 5) | detail::CMD_GET_ERROR,
                                    &error_type, sizeof(error_type))) {
          RCLCPP_ERROR(get_logger(),
                       "Failed to request errors from CAN node %u: %s",
                       node_id, std::strerror(errno));
          return hardware_interface::return_type::ERROR;
        }
        pending_error_types_[i] = error_type;
        error_request_times_[i] = now;
        next_error_type_indices_[i] =
            (next_error_type_indices_[i] + 1) % detail::ERROR_TYPES.size();
      }
    }
  }

  struct can_frame frame{};
  while (true) {
    const ssize_t nbytes = ::recv(can_socket_, &frame, sizeof(frame), MSG_DONTWAIT);
    if (nbytes < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }
      if (errno == EINTR) {
        continue;
      }
      RCLCPP_ERROR(get_logger(), "Failed to receive CAN frame: %s",
                   std::strerror(errno));
      return hardware_interface::return_type::ERROR;
    }

    if (static_cast<size_t>(nbytes) < sizeof(struct can_frame)) {
      continue;
    }

    if ((frame.can_id & CAN_RTR_FLAG) != 0 ||
        (frame.can_id & CAN_EFF_FLAG) != 0) {
      continue;
    }

    const uint32_t arb_id = frame.can_id & CAN_SFF_MASK;
    const uint32_t node_id = arb_id >> 5;
    const uint32_t cmd_id = arb_id & 0x1F;

    const auto node_id_it =
        std::find(node_ids_.begin(), node_ids_.end(), node_id);
    if (node_id_it == node_ids_.end()) {
      continue;
    }
    const size_t joint_idx =
        static_cast<size_t>(std::distance(node_ids_.begin(), node_id_it));

    switch (cmd_id) {
    case detail::CMD_GET_VERSION:
      if (frame.can_dlc >= 7) {
        hw_protocol_versions_[joint_idx] = frame.data[0];
        hw_hardware_majors_[joint_idx] = frame.data[1];
        hw_hardware_minors_[joint_idx] = frame.data[2];
        hw_hardware_revisions_[joint_idx] = frame.data[3];
        hw_firmware_majors_[joint_idx] = frame.data[4];
        hw_firmware_minors_[joint_idx] = frame.data[5];
        hw_firmware_patches_[joint_idx] = frame.data[6];
      }
      break;
    case detail::CMD_HEARTBEAT:
      if (frame.can_dlc >= 5) {
        hw_axis_errors_[joint_idx] =
            static_cast<double>(detail::decode_u32_le(frame.data));
        hw_axis_states_[joint_idx] = static_cast<double>(frame.data[4]);
        hw_axis_flags_[joint_idx] =
            frame.can_dlc >= 6 ? static_cast<double>(frame.data[5]) : 0.0;
      }
      break;
    case detail::CMD_GET_ERROR: {
      const int error_type = pending_error_types_[joint_idx];
      if (error_type < 0) {
        break;
      }
      if (error_type == 0) {
        if (frame.can_dlc >= 8) {
          hw_motor_errors_[joint_idx] =
              static_cast<double>(detail::decode_u64_le(frame.data));
          pending_error_types_[joint_idx] = -1;
        }
      } else if (frame.can_dlc >= 4) {
        const double error_value =
            static_cast<double>(detail::decode_u32_le(frame.data));
        switch (error_type) {
        case 1:
          hw_encoder_errors_[joint_idx] = error_value;
          break;
        case 3:
          hw_controller_errors_[joint_idx] = error_value;
          break;
        case 4:
          hw_system_errors_[joint_idx] = error_value;
          break;
        default:
          break;
        }
        pending_error_types_[joint_idx] = -1;
      }
      break;
    }
    case detail::CMD_GET_ENCODER_ESTIMATES:
      if (frame.can_dlc >= 8) {
        const double rotor_position_revolutions =
            detail::decode_f32_le(frame.data);
        const double rotor_velocity_revolutions_per_second =
            detail::decode_f32_le(frame.data + 4);
        hw_positions_rad_[joint_idx] =
            detail::rotor_revolutions_to_joint_radians(
                rotor_position_revolutions);
        hw_velocities_rad_per_second_[joint_idx] =
            detail::rotor_revolutions_per_second_to_joint_radians_per_second(
                rotor_velocity_revolutions_per_second);
      }
      break;
    case detail::CMD_GET_IQ:
      if (frame.can_dlc >= 8) {
        hw_iq_setpoints_[joint_idx] = detail::decode_f32_le(frame.data);
        hw_iq_measured_[joint_idx] = detail::decode_f32_le(frame.data + 4);
      }
      break;
    case detail::CMD_GET_BUS_VOLTAGE_CURRENT:
      if (frame.can_dlc >= 8) {
        hw_vbus_[joint_idx] = detail::decode_f32_le(frame.data);
        hw_ibus_[joint_idx] = detail::decode_f32_le(frame.data + 4);
      }
      break;
    case detail::CMD_GET_TORQUES:
      if (frame.can_dlc >= 8) {
        hw_torque_setpoints_nm_[joint_idx] =
            static_cast<double>(detail::decode_f32_le(frame.data)) *
            detail::GEAR_RATIO;
        hw_efforts_nm_[joint_idx] =
            static_cast<double>(detail::decode_f32_le(frame.data + 4)) *
            detail::GEAR_RATIO;
      }
      break;
    default:
      break;
    }
  }

  return hardware_interface::return_type::OK;
}
}  // namespace steadywin_can_hardware
