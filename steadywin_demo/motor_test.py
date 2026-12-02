import socket
import struct
import sys
import time

# CAN-Bus Konfiguration (Standard für can0)
CAN_INTERFACE = "can0"
NODE_ID = 1

CMD_SET_AXIS_STATE = 0x007
CMD_SET_CONTROLLER_MODES = 0x00b
CMD_SET_INPUT_POS = 0x00c
CMD_SET_INPUT_VEL = 0x00d

AXIS_STATE_IDLE = 0x01
AXIS_STATE_CLOSED_LOOP = 0x08

MODE_POSITION = 3
MODE_VELOCITY = 2


def create_can_frame(can_id, data_bytes):
  return struct.pack("=IB3x8s", can_id, len(data_bytes), data_bytes.ljust(8, b"\x00"))


def float_to_bytes(val):
  return struct.pack("<f", float(val))


def main():
  try:
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((CAN_INTERFACE,))
    print(f"[OK] Verbunden mit CAN-Schnittstelle '{CAN_INTERFACE}'")
  except OSError:
    print(f"[FEHLER] Konnte '{CAN_INTERFACE}' nicht öffnen.")
    sys.exit(1)

  print("\n--- SteadyWin / ODrive CAN Terminal Steuerung ---")
  print("1: Positions-Modus (Einmaliges Setup + Endlos-Positionen)")
  print("2: Geschwindigkeits-Modus (Einmaliges Setup + Endlos-Geschwindigkeiten)")
  print("q: Beenden\n")

  choice = input("Wähle den Grundmodus (1 = Position, 2 = Geschwindigkeit, q = Quit): ").strip()
  if choice.lower() == "q":
    sys.exit(0)

  if choice not in ["1", "2"]:
    print("Ungültige Auswahl!")
    sys.exit(1)

  # --- EINMALIGES SETUP BEIM START ---
  print("[SETUP] Bereite Motor vor...")
  
  # 1. Idle
  s.send(create_can_frame((NODE_ID << 5) + CMD_SET_AXIS_STATE, struct.pack("<I", AXIS_STATE_IDLE) + b"\x00\x00\x00\x00"))
  time.sleep(0.1)

  if choice == "1":
    # Modus auf Position stellen (Control=3, Input_Mode=2 für Rampe)
    mode_data = struct.pack("<II", MODE_POSITION, 1)
    s.send(create_can_frame((NODE_ID << 5) + CMD_SET_CONTROLLER_MODES, mode_data))
    active_cmd_id = CMD_SET_INPUT_POS
    mode_name = "Position (Umdrehungen)"
  else:
    # Modus auf Velocity stellen (Control=2, Input_Mode=1)
    mode_data = struct.pack("<II", MODE_VELOCITY, 1)
    s.send(create_can_frame((NODE_ID << 5) + CMD_SET_CONTROLLER_MODES, mode_data))
    active_cmd_id = CMD_SET_INPUT_VEL
    mode_name = "Geschwindigkeit (U/s)"

  time.sleep(0.1)

  # 2. Closed Loop (Einrasten)
  s.send(create_can_frame((NODE_ID << 5) + CMD_SET_AXIS_STATE, struct.pack("<I", AXIS_STATE_CLOSED_LOOP) + b"\x00\x00\x00\x00"))
  time.sleep(0.2)
  print(f"[OK] Setup abgeschlossen! Aktiver Modus: {mode_name}\n")

  # --- DAUERHAFTE STEUERUNGSSCHLEIFE ---
  while True:
    val_input = input(f"Gib den Zielwert ein [{mode_name}] (oder 'q' zum Beenden): ").strip()
    if val_input.lower() == "q":
      # Sicherer Stop beim Beenden
      s.send(create_can_frame((NODE_ID << 5) + CMD_SET_AXIS_STATE, struct.pack("<I", AXIS_STATE_IDLE) + b"\x00\x00\x00\x00"))
      print("Motor in Idle versetzt. Tschüss!")
      break

    try:
      target_val = float(val_input)
    except ValueError:
      print("Das war keine gültige Zahl! Bitte nochmal versuchen.")
      continue

    # Nur noch den reinen Befehl senden (ohne das Setup neu zu triggern!)
    val_bytes = float_to_bytes(target_val)
    can_id = (NODE_ID << 5) + active_cmd_id
    frame_data = val_bytes + b"\x00\x00\x00\x00"
    
    s.send(create_can_frame(can_id, frame_data))
    print(f">> Befehl gesendet: {target_val}\n")


if __name__ == "__main__":
  main()