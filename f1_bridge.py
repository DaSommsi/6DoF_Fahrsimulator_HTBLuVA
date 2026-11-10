import socket
import struct
import serial
import sys
import time

# ==========================================
# KONFIGURATION
# ==========================================
SERIAL_PORT = "COM6"
BAUD_RATE   = 115200
UDP_IP      = "0.0.0.0"   # Hört auf alle lokalen Schnittstellen
UDP_PORT    = 4123        # Dein eingestellter F1-Port

# Skalierung (Feinabstimmung für dein Fahrgefühl):
MAX_G_SURGE  = 1.0   # Bremsen / Gas (+/- 2.0 G -> Vollausschlag 0 bzw. 4095)
MAX_G_SWAY   = 1.0   # Kurvenquerkräfte (+/- 2.5 G)
MAX_G_HEAVE  = 0.6   # Randsteine / Bodenwellen (+/- 1.5 G)
MAX_ROLL     = 0.15  # ~20 Grad Roll
MAX_PITCH    = 0.15  # ~20 Grad Pitch
MAX_YAW_RATE = 2.0   # Giergeschwindigkeit in rad/s (Einlenk-Dynamik)

# ==========================================
# HILFSFUNKTIONEN
# ==========================================
def to_12bit(val, max_val):
    """Mappt einen zentrierten Float (-max_val bis +max_val) auf 0 bis 4095 (Mitte 2048)."""
    if max_val == 0:
        return 2048
    norm = val / max_val
    clamped = max(-1.0, min(norm, 1.0))
    return int(round(2048 + (clamped * 2047)))

# ==========================================
# INITIALISIERUNG
# ==========================================
# COM-Port verbinden
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
    print(f"[OK] Verbunden mit {SERIAL_PORT} @ {BAUD_RATE} Baud.")
except Exception as e:
    print(f"[FEHLER] COM-Port {SERIAL_PORT} konnte nicht geoeffnet werden: {e}")
    sys.exit(1)

# UDP-Socket binden
try:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((UDP_IP, UDP_PORT))
    print(f"[OK] UDP-Server lauscht auf Port {UDP_PORT}...")
    print("Starte F1 24 und fahre auf die Strecke. Druecke Strg+C zum Beenden.\n")
except Exception as e:
    print(f"[FEHLER] UDP-Socket auf Port {UDP_PORT} fehlgeschlagen: {e}")
    ser.close()
    sys.exit(1)

last_print = time.time()
last_yaw   = 0.0
last_time  = time.time()

# ==========================================
# HAUPTSCHLEIFE
# ==========================================
try:
    while True:
        data, _ = sock.recvfrom(2048)

        # Header in F1 23 / F1 24 ist genau 29 Bytes lang
        if len(data) < 29:
            continue

        header = struct.unpack_from("<HBBBBBQfIIBB", data, 0)
        packet_id        = header[5]   # Packet ID (0 = Motion)
        player_car_index = header[10]  # Index des eigenen Autos (0-21)

        if packet_id == 0:  # Motion Packet
            # Struktur pro Auto in m_carMotionData[22]: genau 60 Bytes
            # 29 Bytes Header + (Fahrzeug-Index * 60)
            car_offset = 29 + (player_car_index * 60)

            # Ab Byte 36 im jeweiligen Auto-Block liegen die Dynamik-Werte:
            # gForceLateral, gForceLongitudinal, gForceVertical, yaw, pitch, roll
            motion = struct.unpack_from("<ffffff", data, car_offset + 36)
            g_lat, g_long, g_vert, yaw, pitch, roll = motion

            # Zeitdifferenz und Gierrate (Drehgeschwindigkeit) statt absolutem Winkel berechnen
            now_time = time.time()
            dt = now_time - last_time if (now_time - last_time) > 0 else 0.01
            last_time = now_time

            # Sprung bei -PI / +PI (Rundumsprung auf der Weltkarte) glätten
            delta_yaw = yaw - last_yaw
            if delta_yaw > 3.14159:
                delta_yaw -= 2.0 * 3.14159
            elif delta_yaw < -3.14159:
                delta_yaw += 2.0 * 3.14159
            last_yaw = yaw

            yaw_rate = delta_yaw / dt

            # Auf 12-Bit-Bereich [0, 4095] mit Mitte 2048 umrechnen
            # Axis-Reihenfolge passend zu deinem ESP32-Mapping:
            a1 = to_12bit(g_long,   MAX_G_SURGE)   # Axis 0: Surge (Y)
            a2 = to_12bit(g_lat,    MAX_G_SWAY)    # Axis 1: Sway (X)
            a3 = to_12bit(g_vert,   MAX_G_HEAVE)   # Axis 2: Heave (Z)
            a4 = to_12bit(roll,     MAX_ROLL)      # Axis 3: Roll
            a5 = to_12bit(pitch,    MAX_PITCH)     # Axis 4: Pitch
            a6 = to_12bit(yaw_rate, MAX_YAW_RATE)  # Axis 5: Yaw (Gierrate)

            # Format genau wie von deinem MCU-Parser erwartet (reines CSV mit 'X'):
            packet_str = f"{a1},{a2},{a3},{a4},{a5},{a6}X"
            ser.write(packet_str.encode("ascii"))

            # Live-Anzeige in der Konsole (ca. 5x pro Sekunde)
            now = time.time()
            if now - last_print > 0.2:
                print(f"G_Long: {g_long:+5.2f} | G_Lat: {g_lat:+5.2f} | YawRate: {yaw_rate:+5.2f} -> {packet_str}", end="\r")
                last_print = now

except KeyboardInterrupt:
    print("\n\nBeende Skript...")
finally:
    # Plattform vor dem Schließen sicher in die Nullage (2048) stellen
    neutral = "2048,2048,2048,2048,2048,2048X"
    try:
        ser.write(neutral.encode("ascii"))
        time.sleep(0.05)
    except:
        pass
    ser.close()
    sock.close()
    print("Verbindungen geschlossen.")