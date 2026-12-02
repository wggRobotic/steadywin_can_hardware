import socket
import struct
import sys
import time

CAN_INTERFACE = "can0"
NODE_ID = 1
CAN_RTR_FLAG = 0x40000000

# Command IDs nach SteadyWin / ODrive CANSimple Protokoll
CMD_GET_ENCODER_ESTIMATES = 0x009   # Position & Geschwindigkeit[cite: 48]
CMD_GET_IQ = 0x014                  # Strom (Setpoint & Measured)[cite: 50]
CMD_GET_BUS_VOLTAGE_CURRENT = 0x017 # Bus-Spannung & Bus-Strom[cite: 51]
CMD_GET_TORQUES = 0x01C             # Drehmoment (Setpoint & Measured)[cite: 51, 52]

def main():
    try:
        s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.bind((CAN_INTERFACE,))
        s.settimeout(0.1)  # Kurzer Timeout für schnelles Polling
        print(f"[OK] Verbunden mit CAN-Schnittstelle '{CAN_INTERFACE}'")
    except OSError:
        print(f"[FEHLER] Konnte '{CAN_INTERFACE}' nicht öffnen.")
        sys.exit(1)

    # Abfragen vorbereiten
    queries = {
        CMD_GET_ENCODER_ESTIMATES: "Encoder",
        CMD_GET_IQ: "Iq-Strom",
        CMD_GET_BUS_VOLTAGE_CURRENT: "Netzteil",
        CMD_GET_TORQUES: "Drehmoment"
    }

    frames = {}
    target_ids = {}
    for cmd_id in queries.keys():
        rx_id = (NODE_ID << 5) | cmd_id
        target_ids[rx_id] = cmd_id
        frames[cmd_id] = struct.pack("=IB3x8s", rx_id | CAN_RTR_FLAG, 0, b"\x00" * 8)

    print("\n--- Erweiterter Live-Telemetrie Monitor (Strg+C zum Beenden) ---")
    print(f"{'Position':<12} | {'Geschwindigkeit':<16} | {'Strom (Iq)':<12} | {'Bus-Spannung':<12} | {'Bus-Strom':<12} | {'Drehmoment':<12}")
    print("-" * 90)

    # Speicher für die Telemetriewerte
    telemetry = {
        "pos": 0.0, "vel": 0.0,
        "iq_meas": 0.0,
        "vbus": 0.0, "ibus": 0.0,
        "torque": 0.0
    }

    try:
        while True:
            # 1. Alle Abfragen nacheinander abschicken
            for cmd_id in frames.keys():
                s.send(frames[cmd_id])

            # 2. Auf Antworten im Socket lauschen
            start_time = time.time()
            while time.time() - start_time < 0.1:
                try:
                    raw_packet = s.recv(16)
                    if len(raw_packet) == 16:
                        rx_id, length, data = struct.unpack("=IB3x8s", raw_packet)
                        clean_rx_id = rx_id & 0x1FFFFFFF
                        
                        if clean_rx_id in target_ids:
                            cmd_id = target_ids[clean_rx_id]
                            val1, val2 = struct.unpack("<ff", data[:8])
                            
                            if cmd_id == CMD_GET_ENCODER_ESTIMATES:
                                telemetry["pos"], telemetry["vel"] = val1, val2
                            elif cmd_id == CMD_GET_IQ:
                                _, telemetry["iq_meas"] = val1, val2 # Iq_Setpoint, Iq_Measured[cite: 50]
                            elif cmd_id == CMD_GET_BUS_VOLTAGE_CURRENT:
                                telemetry["vbus"], telemetry["ibus"] = val1, val2
                            elif cmd_id == CMD_GET_BUS_VOLTAGE_CURRENT:
                                telemetry["vbus"], telemetry["ibus"] = val1, val2
                            elif cmd_id == CMD_GET_TORQUES:
                                _, telemetry["torque"] = val1, val2 # Torque_Setpoint, Torque[cite: 51, 52]
                except socket.timeout:
                    break

            # 3. Live-Ausgabe in einer Zeile überschreiben
            print(
                f"Pos: {telemetry['pos']:7.3f}rev | "
                f"Vel: {telemetry['vel']:6.2f}rev/s | "
                f"Iq: {telemetry['iq_meas']:6.2f}A | "
                f"Vbus: {telemetry['vbus']:5.2f}V | "
                f"Ibus: {telemetry['ibus']:5.2f}A | "
                f"T: {telemetry['torque']:5.2f}Nm",
                end="\r", flush=True
            )

            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\n\nMonitor beendet.")

if __name__ == "__main__":
    main()