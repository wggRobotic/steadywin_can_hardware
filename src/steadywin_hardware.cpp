#include "steadywin_can_hardware/steadywin_hardware.hpp"

#include "can_utils.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace steadywin_can_hardware
{
SteadyWinHardware::~SteadyWinHardware() {
  stop_spin_thread_.store(true);
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  if (can_socket_ >= 0) {
    close(can_socket_);
    can_socket_ = -1;
  }
}

hardware_interface::CallbackReturn
SteadyWinHardware::on_init(const hardware_interface::HardwareInfo &info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  const size_t n = info_.joints.size();
  node_ids_.reserve(n);
  control_modes_.reserve(n);
  for (size_t i = 0; i < n; ++i) {
    const auto &joint = info_.joints[i];
    const auto has_command = [&joint](const std::string &name) {
      return std::any_of(
          joint.command_interfaces.begin(), joint.command_interfaces.end(),
          [&name](const auto &interface) { return interface.name == name; });
    };

    const bool has_position = has_command(hardware_interface::HW_IF_POSITION);
    const bool has_velocity = has_command(hardware_interface::HW_IF_VELOCITY);
    const bool has_effort = has_command(hardware_interface::HW_IF_EFFORT);
    const bool has_kp = has_command("kp");
    const bool has_kd = has_command("kd");

    if (has_position && !has_velocity && !has_effort && !has_kp && !has_kd) {
      control_modes_.push_back(ControlMode::Position);
    } else if (has_velocity && !has_position && !has_effort && !has_kp &&
               !has_kd) {
      control_modes_.push_back(ControlMode::Velocity);
    } else if (has_position && has_velocity && has_effort && has_kp && has_kd &&
               joint.command_interfaces.size() == 5) {
      control_modes_.push_back(ControlMode::Mit);
    } else {
      RCLCPP_ERROR(
          get_logger(),
          "Joint '%s' must declare position, velocity, or the complete MIT "
          "command set (position, velocity, effort, kp, kd)",
          joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    const auto node_id_it = joint.parameters.find("node_id");
    if (node_id_it == joint.parameters.end()) {
      RCLCPP_ERROR(get_logger(),
                   "Joint '%s' is missing the required 'node_id' parameter",
                   joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    uint32_t node_id = 0;
    const std::string &node_id_text = node_id_it->second;
    const auto parse_result =
        std::from_chars(node_id_text.data(),
                        node_id_text.data() + node_id_text.size(), node_id);
    if (parse_result.ec != std::errc{} ||
        parse_result.ptr != node_id_text.data() + node_id_text.size() ||
        node_id == 0 || node_id > detail::MAX_NODE_ID) {
      RCLCPP_ERROR(get_logger(),
                   "Joint '%s' has invalid node_id '%s' (expected an integer "
                   "from 1 to %u)",
                   joint.name.c_str(), node_id_text.c_str(),
                   detail::MAX_NODE_ID);
      return CallbackReturn::ERROR;
    }

    if (std::find(node_ids_.begin(), node_ids_.end(), node_id) !=
        node_ids_.end()) {
      RCLCPP_ERROR(get_logger(),
                   "Duplicate CAN node_id %u configured for joint '%s'",
                   node_id, joint.name.c_str());
      return CallbackReturn::ERROR;
    }

    node_ids_.push_back(node_id);
  }

  hw_position_commands_rad_.resize(n, 0.0);
  hw_velocity_commands_rad_per_second_.resize(n, 0.0);
  hw_kp_commands_.resize(n, 10.0);
  hw_kd_commands_.resize(n, 0.5);
  hw_torque_commands_nm_.resize(n, 0.0);
  hw_positions_rad_.resize(n, 0.0);
  hw_velocities_rad_per_second_.resize(n, 0.0);
  hw_efforts_nm_.resize(n, 0.0);
  hw_torque_setpoints_nm_.resize(n, 0.0);
  hw_iq_setpoints_.resize(n, 0.0);
  hw_iq_measured_.resize(n, 0.0);
  hw_vbus_.resize(n, 0.0);
  hw_ibus_.resize(n, 0.0);
  hw_axis_errors_.resize(n, 0.0);
  hw_axis_states_.resize(n, 0.0);
  hw_axis_flags_.resize(n, 0.0);
  hw_protocol_versions_.resize(n, 0.0);
  hw_hardware_majors_.resize(n, 0.0);
  hw_hardware_minors_.resize(n, 0.0);
  hw_hardware_revisions_.resize(n, 0.0);
  hw_firmware_majors_.resize(n, 0.0);
  hw_firmware_minors_.resize(n, 0.0);
  hw_firmware_patches_.resize(n, 0.0);
  firmware_version_requested_.assign(n, false);
  hw_system_errors_.resize(n, 0.0);
  hw_motor_errors_.resize(n, 0.0);
  hw_encoder_errors_.resize(n, 0.0);
  hw_controller_errors_.resize(n, 0.0);
  pending_error_types_.assign(n, -1);
  next_error_type_indices_.resize(n, 0);
  error_request_times_.resize(n);

  last_poll_time_ =
      std::chrono::steady_clock::now() - std::chrono::milliseconds(100);

  service_node_ = std::make_shared<rclcpp::Node>("steadywin_hardware_node");
  torque_srv_ = service_node_->create_service<std_srvs::srv::SetBool>(
      "~/set_torque_enabled",
      std::bind(&SteadyWinHardware::handle_set_torque_enabled, this,
                std::placeholders::_1, std::placeholders::_2));

  stop_spin_thread_.store(false);
  spin_thread_ = std::thread([this]() {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(service_node_);
    while (rclcpp::ok() && !stop_spin_thread_.load()) {
      exec.spin_some(std::chrono::milliseconds(10));
    }
  });

  return CallbackReturn::SUCCESS;
}

bool SteadyWinHardware::apply_torque_state(bool enable) {
  std::lock_guard<std::mutex> lock(can_mutex_);
  if (can_socket_ < 0) {
    return false;
  }

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const uint32_t node_id = node_ids_[i];
    if (!enable) {
      if (!detail::send_axis_state(can_socket_, node_id,
                                   detail::AXIS_STATE_IDLE)) {
        RCLCPP_ERROR(get_logger(), "Failed to set CAN node %u to IDLE: %s",
                     node_id, std::strerror(errno));
        return false;
      }
    } else {
      hw_position_commands_rad_[i] = hw_positions_rad_[i];
      hw_velocity_commands_rad_per_second_[i] =
          hw_velocities_rad_per_second_[i];
      if (control_modes_[i] == ControlMode::Mit) {
        hw_torque_commands_nm_[i] = 0.0;
      }

      if (!send_controller_mode(node_id, control_modes_[i])) {
        RCLCPP_ERROR(get_logger(),
                     "Failed to configure control mode for CAN node %u: %s",
                     node_id, std::strerror(errno));
        return false;
      }
      if (!write_command_for_joint(i)) {
        return false;
      }
      if (!detail::send_axis_state(can_socket_, node_id,
                                   detail::AXIS_STATE_CLOSED_LOOP)) {
        RCLCPP_ERROR(get_logger(),
                     "Failed to enable CLOSED_LOOP for CAN node %u: %s",
                     node_id, std::strerror(errno));
        return false;
      }
    }
  }

  torque_enabled_.store(enable);
  return true;
}

bool SteadyWinHardware::send_controller_mode(uint32_t node_id,
                                             ControlMode mode) {
  uint32_t control_mode = detail::MODE_POSITION;
  uint32_t input_mode = detail::MODE_INPUT;
  if (mode == ControlMode::Velocity) {
    control_mode = detail::MODE_VELOCITY;
  } else if (mode == ControlMode::Mit) {
    input_mode = detail::MODE_INPUT_MIT;
  }

  uint8_t mode_data[CAN_MAX_DLEN]{};
  detail::encode_u32_le(control_mode, mode_data);
  detail::encode_u32_le(input_mode, mode_data + 4);
  return detail::send_can_frame(
      can_socket_, (node_id << 5) + detail::CMD_SET_CONTROLLER_MODES,
      mode_data);
}

bool SteadyWinHardware::initialize_setpoints_from_motor_state() {
  std::vector<bool> state_received(info_.joints.size(), false);
  for (const uint32_t node_id : node_ids_) {
    if (!detail::send_rtr_frame(
            can_socket_,
            (node_id << 5) | detail::CMD_GET_ENCODER_ESTIMATES)) {
      RCLCPP_ERROR(get_logger(),
                   "Failed to request startup encoder state from CAN node %u: "
                   "%s",
                   node_id, std::strerror(errno));
      return false;
    }
  }

  const auto timeout = std::chrono::steady_clock::now() +
                       std::chrono::seconds(1);
  while (std::chrono::steady_clock::now() < timeout &&
         std::find(state_received.begin(), state_received.end(), false) !=
             state_received.end()) {
    struct can_frame frame{};
    const ssize_t nbytes =
        ::recv(can_socket_, &frame, sizeof(frame), MSG_DONTWAIT);
    if (nbytes < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      if (errno == EINTR) {
        continue;
      }
      RCLCPP_ERROR(get_logger(),
                   "Failed to receive startup encoder state: %s",
                   std::strerror(errno));
      return false;
    }

    if (static_cast<size_t>(nbytes) < sizeof(struct can_frame) ||
        (frame.can_id & (CAN_RTR_FLAG | CAN_EFF_FLAG)) != 0) {
      continue;
    }

    const uint32_t arbitration_id = frame.can_id & CAN_SFF_MASK;
    const uint32_t node_id = arbitration_id >> 5;
    const uint32_t command_id = arbitration_id & 0x1f;
    if (command_id != detail::CMD_GET_ENCODER_ESTIMATES) {
      continue;
    }

    const auto node_id_it =
        std::find(node_ids_.begin(), node_ids_.end(), node_id);
    if (node_id_it == node_ids_.end() || frame.can_dlc < 8) {
      continue;
    }
    const size_t joint_index =
        static_cast<size_t>(std::distance(node_ids_.begin(), node_id_it));
    const double rotor_position_revolutions =
        detail::decode_f32_le(frame.data);
    const double rotor_velocity_revolutions_per_second =
        detail::decode_f32_le(frame.data + 4);
    if (!std::isfinite(rotor_position_revolutions) ||
        !std::isfinite(rotor_velocity_revolutions_per_second)) {
      continue;
    }

    hw_positions_rad_[joint_index] =
        detail::rotor_revolutions_to_joint_radians(
            rotor_position_revolutions);
    hw_velocities_rad_per_second_[joint_index] =
        detail::rotor_revolutions_per_second_to_joint_radians_per_second(
            rotor_velocity_revolutions_per_second);
    hw_position_commands_rad_[joint_index] = hw_positions_rad_[joint_index];
    hw_velocity_commands_rad_per_second_[joint_index] =
        hw_velocities_rad_per_second_[joint_index];
    if (control_modes_[joint_index] == ControlMode::Mit) {
      hw_torque_commands_nm_[joint_index] = 0.0;
    }
    state_received[joint_index] = true;
  }

  for (size_t i = 0; i < state_received.size(); ++i) {
    if (!state_received[i]) {
      RCLCPP_ERROR(get_logger(),
                   "No valid startup encoder state received from CAN node %u; "
                   "leaving it in IDLE",
                   node_ids_[i]);
      return false;
    }
  }

  for (size_t i = 0; i < control_modes_.size(); ++i) {
    if (!write_command_for_joint(i)) {
      return false;
    }
  }
  return true;
}

void SteadyWinHardware::handle_set_torque_enabled(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
  if (can_socket_ < 0) {
    response->success = false;
    response->message = "CAN socket is not active";
    return;
  }

  const bool ok = apply_torque_state(request->data);
  response->success = ok;
  if (ok) {
    response->message =
        request->data
            ? "Motor torque enabled (CLOSED_LOOP)"
            : "Motor torque disabled (IDLE), encoder telemetry continues";
  } else {
    response->message = "Failed to switch motor torque state over CAN";
  }
}

hardware_interface::CallbackReturn SteadyWinHardware::on_activate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  std::lock_guard<std::mutex> lock(can_mutex_);
  torque_enabled_.store(false);
  bool socket_bound = false;
  const auto fail_activation = [this, &socket_bound]() {
    if (can_socket_ >= 0) {
      if (socket_bound) {
        for (const uint32_t node_id : node_ids_) {
          if (!detail::send_axis_state(can_socket_, node_id,
                                       detail::AXIS_STATE_IDLE)) {
            RCLCPP_ERROR(get_logger(),
                         "Failed to leave CAN node %u in IDLE: %s", node_id,
                         std::strerror(errno));
          }
        }
      }
      close(can_socket_);
      can_socket_ = -1;
    }
    torque_enabled_.store(false);
    return CallbackReturn::ERROR;
  };

  can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (can_socket_ < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to create CAN socket: %s",
                 std::strerror(errno));
    return fail_activation();
  }

  int flags = fcntl(can_socket_, F_GETFL, 0);
  if (flags >= 0) {
    fcntl(can_socket_, F_SETFL, flags | O_NONBLOCK);
  }

  struct ifreq ifr{};
  std::strncpy(ifr.ifr_name, "can0", IFNAMSIZ - 1);
  if (ioctl(can_socket_, SIOCGIFINDEX, &ifr) < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to find CAN interface can0: %s",
                 std::strerror(errno));
    return fail_activation();
  }

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(can_socket_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to bind CAN interface can0: %s",
                 std::strerror(errno));
    return fail_activation();
  }
  socket_bound = true;

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const uint32_t node_id = node_ids_[i];
    firmware_version_requested_[i] = false;
    pending_error_types_[i] = -1;
    if (!detail::send_axis_state(can_socket_, node_id,
                                 detail::AXIS_STATE_IDLE)) {
      RCLCPP_ERROR(get_logger(), "Failed to set CAN node %u to idle: %s",
                   node_id, std::strerror(errno));
      return fail_activation();
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const uint32_t node_id = node_ids_[i];
    if (!send_controller_mode(node_id, control_modes_[i])) {
      RCLCPP_ERROR(get_logger(),
                   "Failed to configure control mode for CAN node %u: %s",
                   node_id, std::strerror(errno));
      return fail_activation();
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  if (!initialize_setpoints_from_motor_state()) {
    return fail_activation();
  }

  for (const uint32_t node_id : node_ids_) {
    if (!detail::send_axis_state(can_socket_, node_id,
                                 detail::AXIS_STATE_CLOSED_LOOP)) {
      RCLCPP_ERROR(get_logger(), "Failed to enable CAN node %u: %s", node_id,
                   std::strerror(errno));
      return fail_activation();
    }
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  torque_enabled_.store(true);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SteadyWinHardware::on_deactivate(
    const rclcpp_lifecycle::State & /*previous_state*/) {
  std::lock_guard<std::mutex> lock(can_mutex_);
  bool success = true;
  if (can_socket_ >= 0) {
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      const uint32_t node_id = node_ids_[i];
      if (!detail::send_axis_state(can_socket_, node_id,
                                   detail::AXIS_STATE_IDLE)) {
        RCLCPP_ERROR(get_logger(), "Failed to set CAN node %u to idle: %s",
                     node_id, std::strerror(errno));
        success = false;
      }
    }
    close(can_socket_);
    can_socket_ = -1;
  }
  torque_enabled_.store(false);
  return success ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

std::vector<hardware_interface::StateInterface>
SteadyWinHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION,
        &hw_positions_rad_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY,
        &hw_velocities_rad_per_second_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_EFFORT,
        &hw_efforts_nm_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "torque_setpoint", &hw_torque_setpoints_nm_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "iq_setpoint", &hw_iq_setpoints_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "iq_measured", &hw_iq_measured_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "bus_voltage", &hw_vbus_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "bus_current", &hw_ibus_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "axis_error", &hw_axis_errors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "axis_state", &hw_axis_states_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "axis_flags", &hw_axis_flags_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "protocol_version", &hw_protocol_versions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "hardware_major", &hw_hardware_majors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "hardware_minor", &hw_hardware_minors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "hardware_revision",
        &hw_hardware_revisions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "firmware_major", &hw_firmware_majors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "firmware_minor", &hw_firmware_minors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "firmware_patch", &hw_firmware_patches_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "system_error", &hw_system_errors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "motor_error", &hw_motor_errors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "encoder_error", &hw_encoder_errors_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        info_.joints[i].name, "controller_error", &hw_controller_errors_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
SteadyWinHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto &joint_name = info_.joints[i].name;
    if (control_modes_[i] == ControlMode::Position) {
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          joint_name, hardware_interface::HW_IF_POSITION,
          &hw_position_commands_rad_[i]));
    } else if (control_modes_[i] == ControlMode::Velocity) {
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          joint_name, hardware_interface::HW_IF_VELOCITY,
          &hw_velocity_commands_rad_per_second_[i]));
    } else {
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          joint_name, hardware_interface::HW_IF_POSITION,
          &hw_position_commands_rad_[i]));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          joint_name, hardware_interface::HW_IF_VELOCITY,
          &hw_velocity_commands_rad_per_second_[i]));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          joint_name, "effort", &hw_torque_commands_nm_[i]));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          joint_name, "kp", &hw_kp_commands_[i]));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          joint_name, "kd", &hw_kd_commands_[i]));
    }
  }
  return command_interfaces;
}
}  // namespace steadywin_can_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(steadywin_can_hardware::SteadyWinHardware,
                       hardware_interface::SystemInterface)
