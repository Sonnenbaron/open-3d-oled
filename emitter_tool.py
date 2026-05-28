#!/usr/bin/env python3
"""
Open3DOLED Emitter Tool
Liest und schreibt Parameter des IR-Emitters über USB/Serial.
Verwendung: python3 emitter_tool.py
"""

import sys
import glob
import time

try:
    import serial
except ImportError:
    print("pyserial fehlt. Installiere es mit:")
    print("  pip3 install pyserial --break-system-packages")
    sys.exit(1)

BAUD = 115200

PARAM_NAMES = [
    ("ir_glasses_selected",                 "IR-Brillen-Protokoll (0=Samsung, 1=Xpand, 2=3DVision, 3=Sharp, 4=Sony, 5=Panasonic, 6=PanasonicCustom)"),
    ("ir_frame_delay",                      "Frame Delay in µs (Verzögerung nach TV-Signal bis Brillen-Trigger)"),
    ("ir_frame_duration",                   "Frame Duration in µs (Dauer des Brillen-Triggers)"),
    ("ir_signal_spacing",                   "IR Signal Spacing in µs (Min. Zeit zwischen Signalen, Standard: 30)"),
    ("opt_sensor_block_signal_detection_delay", "Block Signal Detection Delay in µs (~90% der Framerate, z.B. 6500 bei 120Hz)"),
    ("opt_sensor_min_threshold_value",      "Minimaler Helligkeitsschwellwert zum Aktivieren (Standard: 10)"),
    ("opt_sensor_detection_threshold_high", "Oberer Erkennungsschwellwert 1–255 (Standard: 128)"),
    ("opt_sensor_enable_ignore_during_ir",  "IR-Sensor während IR-Senden deaktivieren (0=Nein, 1=Ja)"),
    ("opt_sensor_enable_duplicate_reporting","Duplikat-Frames an PC melden (0=Nein, 1=Ja)"),
    ("opt_sensor_output_stats",             "Statistik ausgeben (0=Nein, 1=Ja)"),
    ("opt_sensor_ignore_all_duplicates",    "Alle Duplikate ignorieren – für LCD/PWM-Displays empfohlen (0=Nein, 1=Ja)"),
    ("opt_sensor_filter_mode",              "Filter-Modus (0=Aus, 1=Trending-Filter)"),
    ("ir_flip_eyes",                        "Augen tauschen – Links/Rechts invertieren (0=Nein, 1=Ja)"),
    ("opt_sensor_detection_threshold_low",  "Unterer Erkennungsschwellwert 1–255 (Standard: 32)"),
    ("ir_average_timing_mode",              "Average Timing Modus (0=Aus, 1=An)"),
    ("target_frametime",                    "Ziel-Framezeit in µs (1000000/Hz, z.B. 8333 bei 120Hz, 0=deaktiviert)"),
    ("ir_drive_mode",                       "Antriebsmodus (0=Optisch, 1=PC-Serial, 2=MiniDIN3, 3=RF, 4=DLP-Link, 5=DLP-Link-Trigger, 6=FreeRun, 7=FreeRunSync)"),
    ("opt_sync_open_offset_us",             "Offset dip_start → OPEN_LEFT in µs (Standard: 11600 = 6.6ms Scanout + 5ms Hold-Mitte; kleiner = früher öffnen)"),
]


def find_ports():
    """Sucht nach möglichen seriellen Ports auf macOS."""
    ports = glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.usbserial*")
    return sorted(ports)


def choose_port():
    ports = find_ports()
    if not ports:
        print("Kein USB-Gerät gefunden. Emitter eingesteckt?")
        sys.exit(1)
    if len(ports) == 1:
        print(f"Port gefunden: {ports[0]}")
        return ports[0]
    print("Mehrere Ports gefunden:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p}")
    idx = int(input("Welchen Port verwenden? [0]: ") or "0")
    return ports[idx]


def connect(port):
    ser = serial.Serial(port, BAUD, timeout=2)
    time.sleep(2)  # Arduino braucht kurz zum Starten
    ser.reset_input_buffer()
    return ser


def read_params(ser):
    """Aktuelle Parameter vom Emitter lesen."""
    ser.write(b"0\n")
    time.sleep(0.3)
    lines = []
    while ser.in_waiting:
        lines.append(ser.readline().decode("utf-8", errors="replace").strip())
    for line in lines:
        if line.startswith("parameters "):
            vals = line[len("parameters "):].split(",")
            return vals
    return None


def print_params(vals):
    if not vals or len(vals) < 2:
        print("Keine Parameter empfangen.")
        return
    version = vals[0]
    params = vals[1:]
    print(f"\n{'='*60}")
    print(f"  Emitter Firmware Version: {version}")
    print(f"{'='*60}")
    for i, (name, desc) in enumerate(PARAM_NAMES):
        val = params[i] if i < len(params) else "?"
        print(f"  [{i+1:2d}] {name}")
        print(f"       Wert: {val}  ({desc})")
    print(f"{'='*60}\n")


def send_params(ser, params):
    cmd = "0," + ",".join(str(p) for p in params) + "\n"
    print(f"\nSende: {cmd.strip()}")
    ser.write(cmd.encode())
    time.sleep(0.3)
    while ser.in_waiting:
        print(" >", ser.readline().decode("utf-8", errors="replace").strip())


def save_eeprom(ser):
    print("\nSpeichere ins EEPROM...")
    ser.write(b"8\n")
    time.sleep(0.3)
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        print(" >", line)
    print("Gespeichert. Parameter bleiben auch nach Neustart erhalten.")


def interactive(ser):
    print("\n=== Open3DOLED Emitter Tool ===")
    print("  [r] Parameter lesen")
    print("  [s] Parameter setzen")
    print("  [e] EEPROM speichern")
    print("  [q] Beenden\n")

    current_params = None

    while True:
        cmd = input("Befehl [r/s/e/q]: ").strip().lower()

        if cmd == "q":
            break

        elif cmd == "r":
            vals = read_params(ser)
            if vals:
                current_params = vals[1:]
                print_params(vals)
            else:
                print("Keine Antwort vom Emitter erhalten.")

        elif cmd == "s":
            if current_params is None:
                print("Erst [r] ausführen um aktuelle Werte zu laden.")
                continue
            print("\nAktuelle Werte werden angezeigt. Einfach Enter drücken um Wert zu behalten.\n")
            new_params = list(current_params)
            for i, (name, desc) in enumerate(PARAM_NAMES):
                cur = current_params[i] if i < len(current_params) else "0"
                inp = input(f"  {name} [{cur}]: ").strip()
                if inp:
                    new_params[i] = inp
            print()
            send_params(ser, new_params)
            current_params = new_params
            save_now = input("EEPROM speichern? [J/n]: ").strip().lower()
            if save_now != "n":
                save_eeprom(ser)

        elif cmd == "e":
            save_eeprom(ser)

        else:
            print("Unbekannter Befehl.")


def main():
    port = choose_port()
    print(f"Verbinde mit {port} bei {BAUD} Baud...")
    try:
        ser = connect(port)
    except serial.SerialException as e:
        print(f"Fehler beim Öffnen: {e}")
        sys.exit(1)
    print("Verbunden.")
    try:
        interactive(ser)
    finally:
        ser.close()
        print("Verbindung getrennt.")


if __name__ == "__main__":
    main()
