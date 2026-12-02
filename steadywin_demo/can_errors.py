import socket
import struct
import sys
import time

CAN_INTERFACE = "can0"
NODE_ID = 1

CMD_HEARTBEAT = 0x001
CMD_GET_ERROR = 0x003

AXIS_STATES = {
    0: "UNDEFINED",
    1: "IDLE",
    3: "FULL_CALIBRATION",
    4: "MOTOR_CALIBRATION",
    7: "ENCODER_OFFSET_CALIBRATION",
    8: "CLOSED_LOOP_CONTROL",
    11: "HOMING",
}

# Fehlercodes aus Handbuch rev2.2, Kapitel 5.7 (S. 95-96)
SYSTEM_ERRORS = {
    0x00000002: "DC_BUS_UNDER_VOLTAGE",
    0x00000004: "DC_BUS_OVER_VOLTAGE",
    0x00000008: "DC_BUS_OVER_REGEN_CURRENT",
    0x00000010: "DC_BUS_OVER_CURRENT",
}

AXIS_ERRORS = {
    0x00000001: "INVALID_STATE",
    0x00000040: "MOTOR_FAILED",
    0x00000100: "ENCODER_FAILED",
    0x00000200: "CONTROLLER_FAILED",
    0x00001000: "MIN_ENDSTOP_PRESSED",
    0x00002000: "MAX_ENDSTOP_PRESSED",
    0x00004000: "ESTOP_REQUESTED",
    0x00020000: "HOMING_WITHOUT_ENDSTOP",
    0x00080000: "UNKNOWN_POSITION",
}

MOTOR_ERRORS = {
    0x00000001: "PHASE_RESISTANCE_OUT_OF_RANGE",
    0x00000002: "PHASE_INDUCTANCE_OUT_OF_RANGE",
    0x00000010: "CONTROL_DEADLINE_MISSED",
    0x00000080: "MODULATION_MAGNITUDE",
    0x00000400: "CURRENT_SENSE_SATURATION",
    0x00001000: "CURRENT_LIMIT_VIOLATION",
    0x00020000: "MOTOR_THERMISTOR_OVER_TEMP",
    0x00040000: "FET_THERMISTOR_OVER_TEMP",
    0x00080000: "TIMER_UPDATE_MISSED",
    0x00100000: "CURRENT_MEASUREMENT_UNAVAILABLE",
    0x00200000: "CONTROLLER_FAILED",
    0x00400000: "I_BUS_OUT_OF_RANGE",
    0x00800000: "BRAKE_RESISTOR_DISARMED",
    0x01000000: "SYSTEM_LEVEL",
    0x02000000: "BAD_TIMING",
    0x04000000: "UNKNOWN_PHASE_ESTIMATE",
    0x08000000: "UNKNOWN_PHASE_VEL",
    0x10000000: "UNKNOWN_TORQUE",
    0x20000000: "UNKNOWN_CURRENT_COMMAND",
    0x40000000: "UNKNOWN_CURRENT_MEASUREMENT",
    0x80000000: "UNKNOWN_VBUS_VOLTAGE",
    0x100000000: "UNKNOWN_VOLTAGE_COMMAND",
    0x200000000: "UNKNOWN_GAINS",
    0x400000000: "CONTROLLER_INITIALIZING",
    0x800000000: "UNBALANCED_PHASES",
}

CONTROLLER_ERRORS = {
    0x00000001: "OVERSPEED",
    0x00000002: "INVALID_INPUT_MODE",
    0x00000004: "UNSTABLE_GAIN",
    0x00000020: "INVALID_ESTIMATE",
    0x00000080: "SPINOUT_DETECTED",
}

ENCODER_ERRORS = {
    0x00000001: "UNSTABLE_GAIN",
    0x00000002: "CPR_POLEPAIRE_MISMATCH",
    0x00000004: "NO_RESPONSE",
    0x00000400: "SEC_ENC_COM_FAIL",
}


def decode_flags(code, table):
  if code == 0:
    return ["NONE"]
  hits = [name for mask, name in table.items() if (code & mask) == mask]
  known_mask = sum(table.keys())
  unknown = code & ~known_mask
  if unknown:
    hits.append(f"UNKNOWN_BITS(0x{unknown:X})")
  return hits


def make_data_frame(can_id, payload=b""):
  padded = payload.ljust(8, b"\x00")[:8]
  return struct.pack("=IB3x8s", can_id, len(payload), padded)


def request_error(sock, node_id, error_type):
  can_id = (node_id << 5) | CMD_GET_ERROR
  sock.send(make_data_frame(can_id, struct.pack("<B", error_type)))


def main():
  try:
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((CAN_INTERFACE,))
    s.settimeout(0.05)
    print(f"[OK] Verbunden mit '{CAN_INTERFACE}' (Node ID: {NODE_ID})")
  except OSError as exc:
    print(f"[FEHLER] Konnte '{CAN_INTERFACE}' nicht öffnen: {exc}")
    sys.exit(1)

  hb_id = (NODE_ID << 5) | CMD_HEARTBEAT
  err_id = (NODE_ID << 5) | CMD_GET_ERROR

  last_state = None
  last_axis_err = None

  print("Warte auf Heartbeat und frage Fehler ab (Strg+C zum Beenden)...\n")
  try:
    while True:
      # Gezielt System (4), Motor (0), Encoder (1), Controller (3) abfragen
      for err_type in (4, 0, 1, 3):
        request_error(s, NODE_ID, err_type)

      start = time.monotonic()
      while time.monotonic() - start < 0.08:
        try:
          raw = s.recv(16)
        except socket.timeout:
          break

        if len(raw) != 16:
          continue

        can_id, dlc, data = struct.unpack("=IB3x8s", raw)
        clean_id = can_id & 0x1FFFFFFF

        if clean_id == hb_id and dlc >= 5:
          axis_err, axis_state = struct.unpack("<IB", data[:5])
          flags = data[5] if dlc >= 6 else 0
          state_name = AXIS_STATES.get(axis_state, f"STATE_{axis_state}")

          if axis_state != last_state or axis_err != last_axis_err:
            print(
                f"[HB] State: {state_name} ({axis_state}) | "
                f"Axis_Error: 0x{axis_err:08X} ({', '.join(decode_flags(axis_err, AXIS_ERRORS))}) | "
                f"Flags: 0x{flags:02X}"
            )
            last_state = axis_state
            last_axis_err = axis_err

        elif clean_id == err_id and dlc >= 4:
          # Byte 0 unterscheidet je nach Firmware-Antwort den Typ; bei 8 Bytes (Motor) uint64, sonst uint32
          if dlc >= 8:
            val = struct.unpack("<Q", data[:8])[0]
            if val != 0:
              print(
                  f"  -> [MOTOR ERR] 0x{val:016X}: {', '.join(decode_flags(val, MOTOR_ERRORS))}"
              )
          else:
            val = struct.unpack("<I", data[:4])[0]
            if val != 0:
              sys_hits = decode_flags(val, SYSTEM_ERRORS)
              enc_hits = decode_flags(val, ENCODER_ERRORS)
              ctl_hits = decode_flags(val, CONTROLLER_ERRORS)
              print(
                  f"  -> [SUB ERR 0x{val:08X}] Sys={sys_hits} | Enc={enc_hits} | Ctl={ctl_hits}"
              )

      time.sleep(0.25)

  except KeyboardInterrupt:
    print("\nBeendet.")


if __name__ == "__main__":
  main()