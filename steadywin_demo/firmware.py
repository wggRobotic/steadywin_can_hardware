import socket
import struct
import sys

CAN_INTERFACE = "can0"
NODE_ID = 1
CMD_GET_VERSION = 0x000  # Command ID für Versionsinfo
CAN_RTR_FLAG = 0x40000000

def main():
    try:
        s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        s.bind((CAN_INTERFACE,))
        s.settimeout(1.0)
    except OSError:
        print(f"[FEHLER] Konnte '{CAN_INTERFACE}' nicht öffnen.")
        sys.exit(1)

    target_rx_id = (NODE_ID << 5) | CMD_GET_VERSION
    frame = struct.pack("=IB3x8s", target_rx_id | CAN_RTR_FLAG, 0, b"\x00" * 8)

    print("Frage Motor-Version über CAN ab...")
    s.send(frame)

    try:
        raw_packet = s.recv(16)
        if len(raw_packet) == 16:
            rx_id, length, data = struct.unpack("=IB3x8s", raw_packet)
            if (rx_id & 0x1FFFFFFF) == target_rx_id:
                # ODrive Get_Version liefert typischerweise:
                # Protocol version (1 byte), Hardware major/minor (2 bytes), Firmware major/minor/patch (3 bytes)
                proto = data[0]
                hw_major = data[1]
                hw_minor = data[2]
                hw_v_rev = data[3]
                fw_major = data[4]
                fw_minor = data[5]
                fw_patch = data[6]
                
                print(f"\n[ERFOLG] Motor-Version empfangen:")
                print(f"  - Protokoll-Version: {proto}")
                print(f"  - Hardware: v{hw_major}.{hw_minor} (Rev {hw_v_rev})")
                print(f"  - Firmware: v{fw_major}.{fw_minor}.{fw_patch}")
            else:
                print("Ungültige Antwort-ID erhalten.")
    except socket.timeout:
        print("[TIMEOUT] Der Motor hat nicht auf die Versions-Abfrage geantwortet (evtl. blockiert die Firmware diesen Befehl im CANSimple-Modus).")

if __name__ == "__main__":
    main()