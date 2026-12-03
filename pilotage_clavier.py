import re
import time
from pynput import keyboard

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander

URI = 'radio://0/30/2M/E7E7E7E7E7'

HAUTEUR = 0.20       # Hauteur de décollage en mètres (20 cm)
VITESSE = 0.4        # Vitesse de déplacement en m/s
VITESSE_ROT = 60     # Vitesse de rotation en degrés/s
VITESSE_DECOLLAGE = 0.2   # m/s
VITESSE_ATTERRISSAGE = 0.1  # m/s (douce)

# Validation des messages console
PATTERN = re.compile(r'^([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),(\d+\.\d{2})$')
console_buffer = ""

# État du clavier
touches_actives = set()
actions = set()      # actions ponctuelles : 'takeoff', 'land', 'stop'
quitter = False


# 1. LECTURE RADIO EN ARRIÈRE-PLAN
def console_callback(text):
    global console_buffer
    console_buffer += text

    while '\n' in console_buffer:
        line, console_buffer = console_buffer.split('\n', 1)
        line = line.strip()
        match = PATTERN.match(line)
        if match:
            src, dst, dist = match.groups()
            # print(f"[DIST] {src} -> {dst} : {dist} m")


# 2. GESTION DU CLAVIER
def on_press(key):
    global quitter
    try:
        k = key.char.lower()
        touches_actives.add(k)
        if k == 't':
            actions.add('takeoff')
        elif k == 'l':
            actions.add('land')
        elif k == 'k':
            actions.add('stop')      # arrêt d'urgence moteurs
        elif k == 'x':
            quitter = True
    except AttributeError:
        touches_actives.add(key)
        if key == keyboard.Key.esc:
            quitter = True


def on_release(key):
    try:
        touches_actives.discard(key.char.lower())
    except AttributeError:
        touches_actives.discard(key)


def shift_enfonce():
    return any(k in touches_actives for k in (
        keyboard.Key.shift, keyboard.Key.shift_l, keyboard.Key.shift_r))


def armer(scf, etat):
    """Arme / désarme si la version de cflib le permet."""
    try:
        scf.cf.platform.send_arming_request(etat)
    except AttributeError:
        pass  # cflib/firmware ancien : armement automatique


# 3. BOUCLE DE PILOTAGE
def pilotage_clavier(scf):
    print("\n--- COMMANDES CLAVIER ---")
    print("T                  : Armer + décoller (20 cm)")
    print("L                  : Atterrir + désarmer")
    print("Z/S/Q/D (ou flèches): Avancer / Reculer / Gauche / Droite")
    print("A / E              : Pivoter gauche / droite")
    print("Espace / Shift     : Monter / Descendre")
    print("K                  : ARRÊT D'URGENCE (coupe les moteurs)")
    print("X ou Échap         : Quitter (atterrit si en vol)\n")

    mc = MotionCommander(scf, default_height=HAUTEUR)
    vole = False

    try:
        while not quitter:
            # --- Arrêt d'urgence ---
            if 'stop' in actions:
                actions.discard('stop')
                print("ARRÊT D'URGENCE !")
                scf.cf.commander.send_stop_setpoint()
                vole = False
                armer(scf, False)
                continue

            # --- Décollage ---
            if 'takeoff' in actions:
                actions.discard('takeoff')
                if not vole:
                    print("Armement + décollage...")
                    armer(scf, True)
                    time.sleep(0.5)
                    mc.take_off(height=HAUTEUR, velocity=VITESSE_DECOLLAGE)
                    vole = True
                    print("En vol.")

            # --- Atterrissage ---
            if 'land' in actions:
                actions.discard('land')
                if vole:
                    print("Atterrissage...")
                    mc.land(velocity=VITESSE_ATTERRISSAGE)
                    vole = False
                    armer(scf, False)
                    print("Au sol, désarmé.")

            # --- Pilotage (uniquement si en vol) ---
            if vole:
                vx = vy = vz = yaw_rate = 0.0

                if 'z' in touches_actives or keyboard.Key.up in touches_actives:
                    vx += VITESSE
                if 's' in touches_actives or keyboard.Key.down in touches_actives:
                    vx -= VITESSE
                if 'q' in touches_actives or keyboard.Key.left in touches_actives:
                    vy += VITESSE
                if 'd' in touches_actives or keyboard.Key.right in touches_actives:
                    vy -= VITESSE
                if keyboard.Key.space in touches_actives:
                    vz += VITESSE
                if shift_enfonce():
                    vz -= VITESSE
                if 'a' in touches_actives:
                    yaw_rate -= VITESSE_ROT
                if 'e' in touches_actives:
                    yaw_rate += VITESSE_ROT

                mc.start_linear_motion(vx, vy, vz, rate_yaw=yaw_rate)

            time.sleep(0.05)  # 20 Hz

    finally:
        # Sécurité : on atterrit toujours à la sortie
        if vole:
            print("Atterrissage de sécurité...")
            mc.land(velocity=VITESSE_ATTERRISSAGE)
        armer(scf, False)


if __name__ == '__main__':
    cflib.crtp.init_drivers()
    cf = Crazyflie(rw_cache='./cache')
    cf.console.receivedChar.add_callback(console_callback)

    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()

    try:
        with SyncCrazyflie(URI, cf=cf) as scf:
            pilotage_clavier(scf)
    except Exception as e:
        print(f"Erreur : {e}")
    finally:
        listener.stop()