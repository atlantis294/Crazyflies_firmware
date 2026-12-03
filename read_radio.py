import time
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

URI = 'radio://0/30/2M/E7E7E7E7E7'

# Fonction appelée chaque fois que le drone envoie un morceau de texte
def console_callback(text):
    print(text, end='', flush=True)

if __name__ == '__main__':
    cflib.crtp.init_drivers()
    cf = Crazyflie(rw_cache='./cache')
    
    # Abonnement aux messages de la console
    cf.console.receivedChar.add_callback(console_callback)

    with SyncCrazyflie(URI, cf=cf) as scf:
        print("Connecté. En attente des messages TOF_JF...")
        time.sleep(10)  # Écoute pendant 10 secondes
