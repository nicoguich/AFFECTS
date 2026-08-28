# ======================================================
# odrive_velocity_simple.py
# Version : v1.0.0
#
# Contrôle en vitesse des ODrives — version simplifiée.
# Pré-requis ODrive (à configurer une fois via odrivetool) :
#   odrv0.axis0.controller.config.control_mode = CONTROL_MODE_VELOCITY_CONTROL
#   odrv0.axis0.controller.config.input_mode   = INPUT_MODE_PASSTHROUGH
#   (ou INPUT_MODE_VEL_RAMP + vel_ramp_rate si rampe souhaitée)
#
# Fonctions :
#   - Réception /vitesse [vg, vd] → envoi immédiat "v 0 <vitesse>" en série
#   - Statut /voltage et /error à 1 Hz sur port 9002
#   - Shutdown Raspberry Pi automatique sur sous-tension bus DC
#
# OSC reçus sur port 9003 :
#   /vitesse [vg, vd]  — vitesse roue gauche / droite (tours/s)
#   /enable [0|1]      — active (8) / désactive (1) les axes
#   /clear_error       — efface erreurs ODrive (sc)
#   /shutdown          — arrête le Raspberry Pi proprement
# ======================================================

import json
import os
import serial
import threading
import time
from serial.tools import list_ports
from pythonosc.udp_client import SimpleUDPClient
from pythonosc.dispatcher import Dispatcher
from pythonosc.osc_server import ThreadingOSCUDPServer

# ======================================================
# PARAMÈTRES MATÉRIEL
# ======================================================
BAUDRATE    = 921600
CONFIG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "odrive_config.json")

def _load_odrive_ids():
    try:
        with open(CONFIG_FILE) as f:
            cfg = json.load(f)
        return cfg["left_id"], cfg["right_id"]
    except Exception as e:
        print(f"[CONFIG] Erreur lecture {CONFIG_FILE} : {e}")
        raise

# ======================================================
# OSC
# ======================================================
OSC_IP         = "127.0.0.1"
OSC_PORT_SPLIT = 9002   # envoi monitoring (voltage/error)
OSC_RECV_PORT  = 9003   # réception commandes

osc_split_client = SimpleUDPClient(OSC_IP, OSC_PORT_SPLIT)

# ======================================================
# ÉTAT GLOBAL
# ======================================================
ser_left  = None
ser_right = None
lock_left  = threading.Lock()
lock_right = threading.Lock()

# ======================================================
# SÉRIE — UTILITAIRES
# ======================================================
def find_odrive(serial_number):
    for port in list_ports.comports():
        if port.serial_number == serial_number:
            return port.device
    return None

def open_serial(port):
    return serial.Serial(port, BAUDRATE, timeout=1)

def write_both(cmd):
    if ser_left:
        with lock_left:
            ser_left.write(cmd.encode())
    if ser_right:
        with lock_right:
            ser_right.write(cmd.encode())

def read_odrive_var(ser, lock, variable):
    with lock:
        ser.write(f"r {variable}\n".encode())
        line = ser.readline().decode().strip()
    if not line:
        return None
    try:
        return float(line)
    except ValueError:
        return None

# ======================================================
# STATUT ODRIVE — tension et erreurs (1 Hz)
# ======================================================
def _lire_statut(ser, lock):
    # Lock tenu pour les deux lectures : évite qu'une écriture concurrente
    # (ex: /vitesse) ne s'intercale et corrompe la réponse.
    with lock:
        ser.write(b"r vbus_voltage\n")
        line1 = ser.readline().decode().strip()
        ser.write(b"r axis0.error\n")
        line2 = ser.readline().decode().strip()
    try:
        tension = round(float(line1), 2)
    except ValueError:
        tension = -1.0
    try:
        erreur = int(float(line2))
    except ValueError:
        erreur = -1
    return tension, erreur

def status_loop():
    """Thread daemon : envoie /voltage et /error sur port 9002 toutes les secondes."""
    while True:
        time.sleep(1.0)
        if ser_left is None or ser_right is None:
            continue

        _,       e_left  = _lire_statut(ser_left,  lock_left)
        v_right, e_right = _lire_statut(ser_right, lock_right)
        osc_split_client.send_message("/voltage", v_right)
        osc_split_client.send_message("/error",   [e_left,  e_right])

        # DC_BUS_UNDER_VOLTAGE (0x02) → arrêt immédiat du Raspberry Pi
        uv_left  = e_left  > 0 and e_left  & 0x02
        uv_right = e_right > 0 and e_right & 0x02
        if uv_left or uv_right:
            side = "gauche" if uv_left else "droite"
            print(f"[CRITICAL] Sous-tension bus DC ({side}) → shutdown Raspberry Pi")
            write_both("w axis0.requested_state 1\n")
            osc_split_client.send_message("/shutdown", "undervoltage")
            time.sleep(0.5)
            os.system("sudo shutdown -h now")
            return

        if e_left not in (0, -1) or e_right not in (0, -1):
            print(f"[ODrive] ERREUR  gauche=0x{e_left:02X}  droite=0x{e_right:02X}")

# ======================================================
# OSC HANDLERS
# ======================================================
def osc_vitesse_handler(addr, vg, vd):
    """/vitesse [vg, vd] — envoie v 0 <vitesse> sur chaque ODrive."""
    if ser_left:
        with lock_left:
            ser_left.write(f"v 0 {vg:.4f}\n".encode())
    if ser_right:
        with lock_right:
            ser_right.write(f"v 0 {vd:.4f}\n".encode())

def osc_enable_handler(addr, value):
    cmd = "w axis0.requested_state 8\n" if int(value) == 1 else "w axis0.requested_state 1\n"
    write_both(cmd)

def osc_clear_error_handler(*_):
    write_both("sc\n")

def osc_shutdown_handler(*_):
    print("[SHUTDOWN] Arret du Raspberry Pi via OSC /shutdown")
    write_both("w axis0.requested_state 1\n")
    osc_split_client.send_message("/shutdown", "osc")
    time.sleep(0.5)
    os.system("sudo shutdown -h now")

def start_osc_server():
    dispatcher = Dispatcher()
    dispatcher.map("/vitesse",     osc_vitesse_handler)
    dispatcher.map("/enable",      osc_enable_handler)
    dispatcher.map("/clear_error", osc_clear_error_handler)
    dispatcher.map("/shutdown",    osc_shutdown_handler)

    server = ThreadingOSCUDPServer((OSC_IP, OSC_RECV_PORT), dispatcher)
    print(f"[OSC] Commandes sur port {OSC_RECV_PORT}")
    server.serve_forever()

# ======================================================
# MAIN
# ======================================================
def main():
    global ser_left, ser_right

    LEFT_ID, RIGHT_ID = _load_odrive_ids()
    left_port  = find_odrive(LEFT_ID)
    right_port = find_odrive(RIGHT_ID)

    if not left_port or not right_port:
        print("❌ ODrive non détecté")
        return

    ser_left  = open_serial(left_port)
    ser_right = open_serial(right_port)

    threading.Thread(target=start_osc_server, daemon=True).start()
    threading.Thread(target=status_loop,      daemon=True).start()

    print("=" * 60)
    print("odrive_velocity_simple.py v1.0.0 — Contrôle vitesse ODrive")
    print(f"  /vitesse [vg, vd]  → v 0 <vitesse> en série")
    print(f"  Tension/erreurs : /voltage /error → port {OSC_PORT_SPLIT} (1 Hz)")
    print(f"  Commandes OSC reçues sur port {OSC_RECV_PORT}")
    print("=" * 60)

    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\nArrêt odrive_velocity_simple")
    finally:
        write_both("w axis0.requested_state 1\n")
        if ser_left:
            ser_left.close()
        if ser_right:
            ser_right.close()


if __name__ == "__main__":
    main()
