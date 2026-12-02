#pragma once

#include <array>
#include <cstdint>

#include <linux/can.h>

namespace steadywin_can_hardware::detail
{
inline constexpr uint32_t CMD_SET_AXIS_STATE = 0x007;
inline constexpr uint32_t CMD_HEARTBEAT = 0x001;
inline constexpr uint32_t CMD_GET_ERROR = 0x003;
inline constexpr uint32_t CMD_MIT_CONTROL = 0x008;
inline constexpr uint32_t CMD_GET_VERSION = 0x000;
inline constexpr uint32_t CMD_GET_ENCODER_ESTIMATES = 0x009;
inline constexpr uint32_t CMD_SET_CONTROLLER_MODES = 0x00b;
inline constexpr uint32_t CMD_SET_INPUT_POS = 0x00c;
inline constexpr uint32_t CMD_SET_INPUT_VEL = 0x00d;
inline constexpr uint32_t CMD_GET_IQ = 0x014;
inline constexpr uint32_t CMD_GET_BUS_VOLTAGE_CURRENT = 0x017;
inline constexpr uint32_t CMD_GET_TORQUES = 0x01c;

inline constexpr uint32_t AXIS_STATE_IDLE = 0x01;
inline constexpr uint32_t AXIS_STATE_CLOSED_LOOP = 0x08;
inline constexpr uint32_t MODE_POSITION = 3;
inline constexpr uint32_t MODE_VELOCITY = 2;
inline constexpr uint32_t MODE_INPUT = 1;
inline constexpr uint32_t MODE_INPUT_MIT = 9;
inline constexpr uint32_t MAX_NODE_ID = CAN_SFF_MASK >> 5;

inline constexpr double GEAR_RATIO = 8.0;
inline constexpr double RADIANS_PER_REVOLUTION = 6.28318530717958647692;
inline constexpr std::array<uint8_t, 4> ERROR_TYPES = {4, 0, 1, 3};

inline constexpr double MIT_POSITION_MIN_RAD = -12.5;
inline constexpr double MIT_POSITION_MAX_RAD = 12.5;
inline constexpr double MIT_VELOCITY_MIN_RAD_PER_SECOND = -65.0;
inline constexpr double MIT_VELOCITY_MAX_RAD_PER_SECOND = 65.0;
inline constexpr double MIT_KP_MIN = 0.0;
inline constexpr double MIT_KP_MAX = 500.0;
inline constexpr double MIT_KD_MIN = 0.0;
inline constexpr double MIT_KD_MAX = 5.0;
inline constexpr double MIT_TORQUE_MIN_NM = -50.0;
inline constexpr double MIT_TORQUE_MAX_NM = 50.0;

double rotor_revolutions_to_joint_radians(double rotor_revolutions);
double rotor_revolutions_per_second_to_joint_radians_per_second(
    double rotor_revolutions_per_second);
double joint_radians_to_rotor_revolutions(double joint_radians);
double joint_radians_per_second_to_rotor_revolutions_per_second(
    double joint_radians_per_second);

void encode_u32_le(uint32_t value, uint8_t *data);
uint32_t decode_u32_le(const uint8_t *data);
uint64_t decode_u64_le(const uint8_t *data);
float decode_f32_le(const uint8_t *data);
void encode_f32_le(double value, uint8_t *data);
void encode_mit_control(double position_rad, double velocity_rad_per_second,
                        double kp, double kd, double torque_nm, uint8_t *data);

bool send_can_frame(int socket, uint32_t can_id, const uint8_t *data,
                    uint8_t dlc = CAN_MAX_DLEN);
bool send_rtr_frame(int socket, uint32_t can_id);
bool send_axis_state(int socket, uint32_t node_id, uint32_t state);
}  // namespace steadywin_can_hardware::detail
