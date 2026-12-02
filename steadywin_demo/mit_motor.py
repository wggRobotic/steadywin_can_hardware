import socket
import struct
import sys
import time

# CAN-Bus Konfiguration
CAN_INTERFACE = "can0"
NODE_ID = 1

CMD_SET_AXIS_STATE = 0x007
CMD_SET_CONTROLLER_MODES = 0x00B
CMD_MIT_CONTROL = 0x008

AXIS_STATE_IDLE = 0x01
AXIS_STATE_CLOSED_LOOP = 0x08

# GIM6010-8: control_mode = 3 (Position), input_mode = 9 (MIT)
CONTROL_MODE_POSITION = 3
INPUT_MODE_MIT = 9

# Exakte Skalierungsbereiche aus Handbuch rev2.2 (Kapitel 4.1.2, Mit_Control, Host -> Motor)
P_MIN, P_MAX = -12.5, 12.5     # rad (Ausgangswelle)
V_MIN, V_MAX = -65.0, 65.0     # rad/s (Ausgangswelle)
KP_MIN, KP_MAX = 0.0, 500.0
KD_MIN, KD_MAX = 0.0, 5.0
T_MIN, T_MAX = -50.0, 50.0     # Nm (Ausgangswelle)


def create_can_frame(can_id, data_bytes):
  return struct.pack("=IB3x8s", can_id, len(data_bytes), data_bytes.ljust(8, b"\x00"))


def float_to_uint(x, x_min, x_max, bits):
  span = x_max - x_min
  x_clamped = max(min(float(x), x_max), x_min)
  return int(((x_clamped - x_min) * ((1 << bits) - 1)) / span)


def pack_mit_frame(p_des, v_des, kp, kd, t_ff):
  """Packt pos (16b), vel (12b), kp (12b), kd (12b), torque (12b) in 8 Bytes."""
  p_int = float_to_uint(p_des, P_MIN, P_MAX, 16)
  v_int = float_to_uint(v_des, V_MIN, V_MAX, 12)
  kp_int = float_to_uint(kp, KP_MIN, KP_MAX, 12)
  kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12)
  t_int = float_to_uint(t_ff, T_MIN, T_MAX, 12)

  buf = bytearray(8)
  buf[0] = (p_int >> 8) & 0xFF
  buf[1] = p_int & 0xFF
  buf[2] = (v_int >> 4) & 0xFF
  buf[3] = ((v_int & 0xF) << 4) | ((kp_int >> 8) & 0xF)
  buf[4] = kp_int & 0xFF
  buf[5] = (kd_int >> 4) & 0xFF
  buf[6] = ((kd_int & 0xF) << 4) | ((t_int >> 8) & 0xF)
  buf[7] = t_int & 0xFF
  return bytes(buf)


def read_float(prompt, default):
  raw = input(f"{prompt} [Standard: {default}]: ").strip()
  return float(default) if raw == "" else float(raw)


def main():
  try:
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((CAN_INTERFACE,))
    print(f"[OK] Verbunden mit CAN-Schnittstelle '{CAN_INTERFACE}'")
  except OSError:
    print(f"[FEHLER] Konnte '{CAN_INTERFACE}' nicht öffnen.")
    sys.exit(1)

  print("\n--- SteadyWin GIM6010-8 MIT-Modus Steuerung ---")
  print("q: Beenden\n")

  # --- EINMALIGES SETUP ---
  print("[SETUP] Setze Motor in IDLE, MIT-Modus (3 / 9) und CLOSED_LOOP...")

  s.send(create_can_frame(
      (NODE_ID << 5) + CMD_SET_AXIS_STATE,
      struct.pack("<I", AXIS_STATE_IDLE) + b"\x00\x00\x00\x00",
  ))
  time.sleep(0.1)

  mode_data = struct.pack("<II", CONTROL_MODE_POSITION, INPUT_MODE_MIT)
  s.send(create_can_frame((NODE_ID << 5) + CMD_SET_CONTROLLER_MODES, mode_data))
  time.sleep(0.1)

  s.send(create_can_frame(
      (NODE_ID << 5) + CMD_SET_AXIS_STATE,
      struct.pack("<I", AXIS_STATE_CLOSED_LOOP) + b"\x00\x00\x00\x00",
  ))
  time.sleep(0.2)
  print("[OK] Setup abgeschlossen! MIT-Modus aktiv.\n")

  # --- STEUERUNGSSCHLEIFE ---
  while True:
    first = input("Zielposition p_des [rad] (oder 'q' zum Beenden, Enter = 0.0): ").strip()
    if first.lower() == "q":
      s.send(create_can_frame(
          (NODE_ID << 5) + CMD_SET_AXIS_STATE,
          struct.pack("<I", AXIS_STATE_IDLE) + b"\x00\x00\x00\x00",
      ))
      print("Motor in IDLE versetzt. Tschüss!")
      break

    try:
      p_des = 0.0 if first == "" else float(first)
      v_des = read_float("Zielgeschwindigkeit v_des [rad/s]", 0.0)
      kp = read_float("Positionsgain kp", 10.0)
      kd = read_float("Dämpfung kd", 0.5)
      t_ff = read_float("Feed-Forward-Drehmoment t_ff [Nm]", 0.0)
    except ValueError:
      print("Ungültige Zahl! Bitte erneut versuchen.")
      continue

    payload = pack_mit_frame(p_des, v_des, kp, kd, t_ff)
    can_id = (NODE_ID << 5) + CMD_MIT_CONTROL
    s.send(create_can_frame(can_id, payload))
    print(
        f">> MIT gesendet: p_des={p_des} rad, v_des={v_des} rad/s, "
        f"kp={kp}, kd={kd}, t_ff={t_ff} Nm\n"
    )


if __name__ == "__main__":
  main()