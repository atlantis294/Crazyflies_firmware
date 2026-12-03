import re
import time
import threading
from io import BytesIO
from PIL import Image
import graphviz
import matplotlib.pyplot as plt

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

# Configuration Crazyflie
URI = 'radio://0/30/2M/E7E7E7E7E7'
PATTERN = re.compile(r'^([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),(\d+\.\d{2})$')

T0 = time.time()
L_tag = []
Dict_distance = {}

# Gestion de la concurrence entre le thread radio et Matplotlib
console_buffer = ""
data_lock = threading.Lock()
besoin_maj = False


def creer_graphe():
    graphique = graphviz.Digraph(
        'graphe',
        format='png',
        graph_attr={
            'rankdir': 'LR',
            'overlap': 'false',
            'splines': 'true'
        },
        node_attr={
            'shape': 'circle',
            'color': 'black',
            'fontname': 'Arial',
            'width': '1',
            'height': '1'
        },
        edge_attr={
            'fontname': 'Arial',
            'fontsize': '10',
            'arrowsize': '1'
        }
    )

    with data_lock:
        for tag in L_tag:
            graphique.node(tag, tag)

        for paire, distance in Dict_distance.items():
            source, destinataire = paire.split(",")
            graphique.edge(
                source,
                destinataire,
                label=f"{distance:.2f} m"
            )

    return graphique


def console_callback(text):
    global console_buffer, besoin_maj
    console_buffer += text

    while '\n' in console_buffer:
        line, console_buffer = console_buffer.split('\n', 1)
        line = line.strip()

        match = PATTERN.match(line)
        if match:
            source, destinataire, dist_str = match.groups()
            source = source.upper()
            destinataire = destinataire.upper()
            distance = float(dist_str)

            dt = time.time() - T0
            print(f"t = {dt:.2f} s : {source} -> {destinataire} : {distance:.2f} m")

            with data_lock:
                if source not in L_tag:
                    L_tag.append(source)
                if destinataire not in L_tag:
                    L_tag.append(destinataire)

                Dict_distance[f"{source},{destinataire}"] = distance
                besoin_maj = True


if __name__ == '__main__':
    # Initialisation de la fenêtre Matplotlib (Thread principal)
    plt.ion()
    fig, ax = plt.subplots(figsize=(12, 8))
    fig.canvas.manager.set_window_title("Réseau Crazyflie UWB / ToF")
    ax.set_title("En attente des données du Crazyflie...")
    ax.axis("off")
    plt.show(block=False)

    # Initialisation Crazyflie
    cflib.crtp.init_drivers()
    cf = Crazyflie(rw_cache='./cache')
    cf.console.receivedChar.add_callback(console_callback)

    try:
        with SyncCrazyflie(URI, cf=cf) as scf:
            print(f"Connecté à {URI}. Écoute des distances...")

            # Boucle d'affichage tant que la fenêtre est ouverte
            while plt.fignum_exists(fig.number):
                if besoin_maj:
                    with data_lock:
                        besoin_maj = False

                    graphique = creer_graphe()
                    image_bytes = graphique.pipe(format='png')
                    image = Image.open(BytesIO(image_bytes))

                    ax.clear()
                    ax.imshow(image)
                    ax.axis("off")
                    ax.set_title("Réseau des tags Crazyflie")

                    fig.canvas.draw_idle()
                    fig.canvas.flush_events()

                plt.pause(0.05)

    except KeyboardInterrupt:
        print("\nArrêt demandé par l'utilisateur.")
    except Exception as e:
        print(f"Erreur de connexion : {e}")
    finally:
        plt.close('all')
