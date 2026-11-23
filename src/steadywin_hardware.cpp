#include "steadywin_can_hardware/steadywin_hardware.hpp"
#include <net/if.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>
#include <cstring>
#include <cerrno>
#include <chrono>
#include <thread>

namespace steadywin_can_hardware
{
namespace
{
constexpr uint32_t CMD_SET_AXIS_STATE = 0x007;
constexpr uint32_t CMD_SET_CONTROLLER_MODES = 0x00b;
constexpr uint32_t CMD_SET_INPUT_POS = 0x00c;
constexpr uint32_t AXIS_STATE_IDLE = 0x01;
constexpr uint32_t AXIS_STATE_CLOSED_LOOP = 0x08;
constexpr uint32_t MODE_POSITION = 3;
constexpr uint32_t MODE_INPUT = 1;

void encode_u32_le(uint32_t value, uint8_t * data)
{
  data[0] = static_cast<uint8_t>(value);
  data[1] = static_cast<uint8_t>(value >> 8);
  data[2] = static_cast<uint8_t>(value >> 16);
  data[3] = static_cast<uint8_t>(value >> 24);
}

bool send_can_frame(int socket, uint32_t can_id, const uint8_t * data)
{
  struct can_frame frame{};
  frame.can_id = can_id;
  frame.can_dlc = CAN_MAX_DLEN;
  std::memcpy(frame.data, data, CAN_MAX_DLEN);
  return ::write(socket, &frame, sizeof(frame)) == sizeof(frame);
}

bool send_axis_state(int socket, uint32_t node_id, uint32_t state)
{
  uint8_t data[CAN_MAX_DLEN]{};
  encode_u32_le(state, data);
  return send_can_frame(socket, (node_id << 5) + CMD_SET_AXIS_STATE, data);
}
}  // namespace

hardware_interface::CallbackReturn SteadyWinHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  hw_commands_.resize(info_.joints.size(), 0.0);
  hw_positions_.resize(info_.joints.size(), 0.0);
  hw_velocities_.resize(info_.joints.size(), 0.0);

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SteadyWinHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (can_socket_ < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to create CAN socket: %s", std::strerror(errno));
    return CallbackReturn::ERROR;
  }

  struct ifreq ifr{};
  std::strncpy(ifr.ifr_name, "can0", IFNAMSIZ - 1);
  if (ioctl(can_socket_, SIOCGIFINDEX, &ifr) < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to find CAN interface can0: %s", std::strerror(errno));
    close(can_socket_);
    can_socket_ = -1;
    return CallbackReturn::ERROR;
  }

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;

  if (bind(can_socket_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to bind CAN interface can0: %s", std::strerror(errno));
    close(can_socket_);
    can_socket_ = -1;
    return CallbackReturn::ERROR;
  }

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const uint32_t node_id = static_cast<uint32_t>(i + 1);
    if (!send_axis_state(can_socket_, node_id, AXIS_STATE_IDLE)) {
      RCLCPP_ERROR(get_logger(), "Failed to set CAN node %u to idle: %s",
        node_id, std::strerror(errno));
      close(can_socket_);
      can_socket_ = -1;
      return CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    uint8_t mode_data[CAN_MAX_DLEN]{};
    encode_u32_le(MODE_POSITION, mode_data);
    encode_u32_le(MODE_INPUT, mode_data + 4);
    if (!send_can_frame(
        can_socket_, (node_id << 5) + CMD_SET_CONTROLLER_MODES, mode_data))
    {
      RCLCPP_ERROR(get_logger(), "Failed to set position mode for CAN node %u: %s",
        node_id, std::strerror(errno));
      close(can_socket_);
      can_socket_ = -1;
      return CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!send_axis_state(can_socket_, node_id, AXIS_STATE_CLOSED_LOOP)) {
      RCLCPP_ERROR(get_logger(), "Failed to enable CAN node %u: %s",
        node_id, std::strerror(errno));
      close(can_socket_);
      can_socket_ = -1;
      return CallbackReturn::ERROR;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SteadyWinHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  bool success = true;
  if (can_socket_ >= 0) {
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      const uint32_t node_id = static_cast<uint32_t>(i + 1);
      if (!send_axis_state(can_socket_, node_id, AXIS_STATE_IDLE)) {
        RCLCPP_ERROR(get_logger(), "Failed to set CAN node %u to idle: %s",
          node_id, std::strerror(errno));
        success = false;
      }
    }
    close(can_socket_);
    can_socket_ = -1;
  }
  return success ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

std::vector<hardware_interface::StateInterface> SteadyWinHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> SteadyWinHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_[i]));
  }
  return command_interfaces;
}

hardware_interface::return_type SteadyWinHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SteadyWinHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (can_socket_ < 0) {
    RCLCPP_ERROR(get_logger(), "Cannot write motor commands: CAN socket is not open");
    return hardware_interface::return_type::ERROR;
  }

  for (size_t i = 0; i < info_.joints.size(); ++i) {
    double target_load_pos = hw_commands_[i];
    double target_rotor_pos = target_load_pos * 8.0; // 8:1 Getriebeübersetzung

    uint32_t node_id = i + 1;
    uint32_t can_id = (node_id << 5) + CMD_SET_INPUT_POS;

    float val = static_cast<float>(target_rotor_pos);
    uint32_t value_bits;
    std::memcpy(&value_bits, &val, sizeof(value_bits));
    uint8_t data[CAN_MAX_DLEN]{};
    encode_u32_le(value_bits, data);
    if (!send_can_frame(can_socket_, can_id, data)) {
      RCLCPP_ERROR(get_logger(), "Failed to send position command to CAN node %u: %s",
        node_id, std::strerror(errno));
      return hardware_interface::return_type::ERROR;
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace steadywin_can_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  steadywin_can_hardware::SteadyWinHardware,
  hardware_interface::SystemInterface)