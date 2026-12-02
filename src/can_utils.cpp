#include "can_utils.hpp"

#include <algorithm>
#include <cstring>
#include <unistd.h>

namespace steadywin_can_hardware::detail
{
double rotor_revolutions_to_joint_radians(double rotor_revolutions) {
  return rotor_revolutions / GEAR_RATIO * RADIANS_PER_REVOLUTION;
}

double rotor_revolutions_per_second_to_joint_radians_per_second(
    double rotor_revolutions_per_second) {
  return rotor_revolutions_per_second / GEAR_RATIO * RADIANS_PER_REVOLUTION;
}

double joint_radians_to_rotor_revolutions(double joint_radians) {
  return joint_radians / RADIANS_PER_REVOLUTION * GEAR_RATIO;
}

double joint_radians_per_second_to_rotor_revolutions_per_second(
    double joint_radians_per_second) {
  return joint_radians_per_second / RADIANS_PER_REVOLUTION * GEAR_RATIO;
}

void encode_u32_le(uint32_t value, uint8_t *data) {
  data[0] = static_cast<uint8_t>(value);
  data[1] = static_cast<uint8_t>(value >> 8);
  data[2] = static_cast<uint8_t>(value >> 16);
  data[3] = static_cast<uint8_t>(value >> 24);
}

uint32_t decode_u32_le(const uint8_t *data) {
  return static_cast<uint32_t>(data[0]) |
         (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) |
         (static_cast<uint32_t>(data[3]) << 24);
}

uint64_t decode_u64_le(const uint8_t *data) {
  uint64_t value = 0;
  for (size_t i = 0; i < sizeof(value); ++i) {
    value |= static_cast<uint64_t>(data[i]) << (8 * i);
  }
  return value;
}

float decode_f32_le(const uint8_t *data) {
  const uint32_t bits = decode_u32_le(data);
  float value = 0.0f;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void encode_f32_le(double value, uint8_t *data) {
  const float converted = static_cast<float>(value);
  uint32_t bits = 0;
  std::memcpy(&bits, &converted, sizeof(bits));
  encode_u32_le(bits, data);
}

namespace
{
uint32_t float_to_uint(double value, double minimum, double maximum,
                       uint8_t bits) {
  const double clamped = std::clamp(value, minimum, maximum);
  const uint32_t max_int = (1U << bits) - 1U;
  return static_cast<uint32_t>(
      (clamped - minimum) * static_cast<double>(max_int) / (maximum - minimum));
}
}  // namespace

// MIT inputs are already joint-side SI values; no revolutions conversion applies.
void encode_mit_control(double position_rad, double velocity_rad_per_second,
                        double kp, double kd, double torque_nm,
                        uint8_t *data) {
  const uint32_t p = float_to_uint(position_rad, MIT_POSITION_MIN_RAD,
                                   MIT_POSITION_MAX_RAD, 16);
  const uint32_t v = float_to_uint(velocity_rad_per_second,
                                   MIT_VELOCITY_MIN_RAD_PER_SECOND,
                                   MIT_VELOCITY_MAX_RAD_PER_SECOND, 12);
  const uint32_t kp_int = float_to_uint(kp, MIT_KP_MIN, MIT_KP_MAX, 12);
  const uint32_t kd_int = float_to_uint(kd, MIT_KD_MIN, MIT_KD_MAX, 12);
  const uint32_t t =
      float_to_uint(torque_nm, MIT_TORQUE_MIN_NM, MIT_TORQUE_MAX_NM, 12);

  data[0] = static_cast<uint8_t>(p >> 8);
  data[1] = static_cast<uint8_t>(p);
  data[2] = static_cast<uint8_t>(v >> 4);
  data[3] = static_cast<uint8_t>(((v & 0x0f) << 4) | ((kp_int >> 8) & 0x0f));
  data[4] = static_cast<uint8_t>(kp_int);
  data[5] = static_cast<uint8_t>(kd_int >> 4);
  data[6] = static_cast<uint8_t>(((kd_int & 0x0f) << 4) | ((t >> 8) & 0x0f));
  data[7] = static_cast<uint8_t>(t);
}

bool send_can_frame(int socket, uint32_t can_id, const uint8_t *data,
                    uint8_t dlc) {
  struct can_frame frame{};
  frame.can_id = can_id;
  frame.can_dlc = dlc;
  if (data != nullptr && dlc > 0) {
    std::memcpy(frame.data, data, dlc);
  }
  return ::write(socket, &frame, sizeof(frame)) == sizeof(frame);
}

bool send_rtr_frame(int socket, uint32_t can_id) {
  struct can_frame frame{};
  frame.can_id = can_id | CAN_RTR_FLAG;
  frame.can_dlc = 0;
  return ::write(socket, &frame, sizeof(frame)) == sizeof(frame);
}

bool send_axis_state(int socket, uint32_t node_id, uint32_t state) {
  uint8_t data[CAN_MAX_DLEN]{};
  encode_u32_le(state, data);
  return send_can_frame(socket, (node_id << 5) + CMD_SET_AXIS_STATE, data);
}
}  // namespace steadywin_can_hardware::detail
