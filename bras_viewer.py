#!/usr/bin/env python3
"""Serveur local qui rejoue en 3D la pose courante du bras.

La carte sert le simulateur et une route /etat qui rend les angles servo
envoyes au STM32. La page, servie par la carte, bascule toute seule en suivi
direct : les curseurs se verrouillent et le modele suit le bras.

Ouvert depuis claude.ai, le meme fichier reste pilotable au curseur : /etat
n'y repond pas, la page le constate et ne change rien.

    from bras_viewer import Visualiseur
    v = Visualiseur()
    v.demarrer()                      # http://<ip de la carte>:8080
    v.publier(sol.servos, ouverture=12.0)

Demonstration sans materiel :   python3 bras_viewer.py --demo
Service seul :                  python3 bras_viewer.py
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
from typing import Optional, Sequence

RACINE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "viewer")
# doit suivre REPOS[] du sketch, sans la pince. Epaule 180 = bras replie
# (convention relevee le 22/12/2026 : ref 180, sens +1).
POSE_REPOS = [90.0, 180.0, 0.0, 0.0, 90.0]


class _Etat:
    """Pose courante, avec un numero d'ordre pour la livrer sans sondage.

    La page interrogeait toutes les 50 ms une boucle qui publie toutes les
    57 : les deux cadences battent l'une contre l'autre et la page apprenait
    l'existence d'une pose tantot apres 50 ms, tantot apres 100. Mesure dans
    le navigateur : 16,2 poses par seconde pour 29 ms de gigue sur un
    intervalle moyen de 62 - le bras se figeait une image puis rattrapait.

    Avec un numero d'ordre, la page demande "la pose apres la numero N" et le
    serveur attend qu'elle existe avant de repondre. Chaque pose part donc a
    l'instant ou elle est publiee, sans battement et sans attente inutile.
    """

    def __init__(self):
        self.verrou = threading.Lock()
        self.numero = 0
        self.signal = threading.Condition(self.verrou)
        self.servos = list(POSE_REPOS)
        self.ouverture = 0.0
        self.source = "au repos"
        self.horodatage = time.time()
        self.jpeg = None          # derniere image camera annotee
        self.mesures = {}         # x, y, distance, R, Z, pince
        self.reglages = {}        # molettes posees depuis la page

    def lire(self) -> dict:
        with self.verrou:
            return {"servos": list(self.servos), "ouverture": self.ouverture,
                    "arret": bool(_arret_urgence[0]),
                    "source": self.source, "mesures": dict(self.mesures),
                    "reglages": dict(self.reglages),
                    "numero": self.numero,
                    "age": round(time.time() - self.horodatage, 2)}

    def lire_apres(self, numero: int, attente: float = 1.0) -> dict:
        """La pose suivante. Attend qu'elle existe, au plus `attente`."""
        fin = time.time() + attente
        with self.verrou:
            while self.numero <= numero:
                reste = fin - time.time()
                if reste <= 0:
                    break
                self.signal.wait(reste)
            return {"servos": list(self.servos), "ouverture": self.ouverture,
                    "arret": bool(_arret_urgence[0]),
                    "source": self.source, "mesures": dict(self.mesures),
                    "reglages": dict(self.reglages),
                    "numero": self.numero,
                    "age": round(time.time() - self.horodatage, 2)}

    def ecrire(self, servos: Sequence[float], ouverture: Optional[float],
               source: Optional[str]) -> None:
        with self.verrou:
            self.servos = [float(v) for v in list(servos)[:5]]
            if ouverture is not None:
                self.ouverture = float(ouverture)
            if source is not None:
                self.source = source
            self.horodatage = time.time()
            self.numero += 1
            self.signal.notify_all()

    def image(self, jpeg, mesures=None) -> None:
        """Publie l'image camera annotee et les grandeurs mesurees."""
        with self.verrou:
            if jpeg is not None:
                self.jpeg = jpeg
            if mesures is not None:
                self.mesures = dict(mesures)

    def regler(self, d) -> None:
        with self.verrou:
            self.reglages.update({k: float(v) for k, v in d.items()})

    def lire_reglages(self) -> dict:
        with self.verrou:
            return dict(self.reglages)

    def lire_image(self):
        with self.verrou:
            return self.jpeg


_etat = _Etat()

# Pose par la page (bouton Fermer) et relu par la boucle de pilotage.
# Meme principe que le trieur : on ne tue pas le processus depuis le
# serveur, on demande l'arret et la boucle sort par son chemin normal,
# qui remet les servos au repos et ferme la camera.
_arret = [False]

# Derniere pose demandee par la page, en angles servo : [5 axes, pince].
# Remplie par la route /commande et relue par bras_manuel.py. None tant
# que la page n'a rien demande, pour ne pas bouger le bras au demarrage.
_commande = [None]

# La route /commande n'est ouverte que par bras_manuel.py. En mode camera
# elle doit rester fermee : la page qui la voit repondre se croit aux
# commandes, leve le verrou des curseurs et cesse de suivre le bras.
_pilotage = [False]

# Etat du bouton d'urgence, publie a la page, et demande de reamorcage
# faite par elle. Le reamorcage reste manuel cote firmware : la page ne
# fait que transmettre une intention, le programme de pilotage decide.
_arret_urgence = [False]
_demande_rearmer = [False]


class _Handler(SimpleHTTPRequestHandler):
    racine = RACINE

    # HTTP/1.1, donc connexions persistantes. En HTTP/1.0 - le defaut de
    # SimpleHTTPRequestHandler - chaque requete ferme sa connexion TCP. Avec
    # les poses, le retour camera et l'etat, cela faisait une quarantaine de
    # connexions neuves par seconde, et ThreadingHTTPServer cree un fil pour
    # chacune : du travail et surtout de l'irregularite, sur un processeur
    # qui a mieux a faire. Toutes les reponses d'ici portent deja un
    # Content-Length exact, ce que la persistance exige.
    protocol_version = "HTTP/1.1"

    # TCP_NODELAY. L'algorithme de Nagle retient une petite ecriture jusqu'a
    # l'acquittement de la precedente : sur une connexion qui se fermait a
    # chaque reponse, la fermeture forcait l'envoi, mais des qu'elle persiste
    # le retard apparait - mesure, le pire cas passait de 59 a 96 ms. Les
    # poses font quelques centaines d'octets et doivent partir tout de suite.
    disable_nagle_algorithm = True

    def end_headers(self):  # noqa: N802
        """Force la revalidation des fichiers servis.

        Sans en-tete de cache, Chrome applique son cache heuristique : il
        garde index.html et les .js pendant des heures sans redemander. Une
        correction poussee sur la carte restait alors invisible dans le
        navigateur, et on croyait le depot pas a jour. `no-cache` ne desactive
        pas le cache : il impose seulement de revalider, donc geometry.js
        (5 Mo) repond 304 tant qu'il n'a pas change.
        """
        if not self.path.split("?")[0].rstrip("/").endswith(("/etat", "/reglage",
                                                             "/quitter")):
            self.send_header("Cache-Control", "no-cache, must-revalidate")
        super().end_headers()

    def __init__(self, *a, **kw):
        super().__init__(*a, directory=self.racine, **kw)

    def do_GET(self):  # noqa: N802
        if self.path.split("?")[0].rstrip("/") == "/camera.jpg":
            corps = _etat.lire_image() or b""
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(corps)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(corps)
            return
        if self.path.split("?")[0].rstrip("/") == "/etat":
            # ?apres=N : on attend qu'une pose plus recente existe, au lieu de
            # rendre aussitot la pose courante. La page redemande alors sans
            # delai, et chaque pose lui parvient a l'instant ou elle est
            # publiee. Sans ce parametre, comportement d'avant.
            requete = parse_qs(urlparse(self.path).query)
            apres = requete.get("apres", [None])[0]
            if apres is not None and apres.lstrip("-").isdigit():
                etat = _etat.lire_apres(int(apres))
            else:
                etat = _etat.lire()
            corps = json.dumps(etat).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(corps)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(corps)
            return
        super().do_GET()

    def guess_type(self, path):
        """Declare l'encodage. Sans ca le navigateur lit l'UTF-8 en Latin-1
        et affiche les accents en charabia."""
        t = super().guess_type(path)
        if t in ("text/html", "text/plain", "text/css",
                 "application/javascript", "text/javascript"):
            return t + "; charset=utf-8"
        return t

    def do_POST(self):  # noqa: N802
        """Pose une molette, ou demande l'arret du pilotage."""
        route = self.path.split("?")[0].rstrip("/")
        if route == "/rearmer":
            _demande_rearmer[0] = True
            corps = b'{"rearmer":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(corps)))
            self.end_headers()
            self.wfile.write(corps)
            return
        if route == "/quitter":
            _arret[0] = True
            corps = b'{"arret":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(corps)))
            self.end_headers()
            self.wfile.write(corps)
            return
        if route not in ("/reglage", "/commande"):
            self.send_error(404)
            return
        if route == "/commande" and not _pilotage[0]:
            self.send_error(404)
            return
        try:
            n = int(self.headers.get("Content-Length", 0))
            recu = json.loads(self.rfile.read(n).decode("utf-8"))
            if route == "/commande":
                _commande[0] = recu
            else:
                _etat.regler(recu)
        except Exception as e:
            self.send_error(400, str(e))
            return
        corps = json.dumps({"ok": True} if route == "/commande"
                           else _etat.lire_reglages()).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(corps)))
        self.end_headers()
        self.wfile.write(corps)

    def log_message(self, *a):  # silence
        pass


def _ip_locale() -> str:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


class Visualiseur:
    """Sert le simulateur et publie la pose courante."""

    @staticmethod
    def arret_demande() -> bool:
        """Vrai des que la page a demande l'arret (bouton Fermer)."""
        return _arret[0]

    @staticmethod
    def publier_image(jpeg, mesures=None):
        _etat.image(jpeg, mesures)

    @staticmethod
    def signaler_arret(actif: bool):
        """Dit a la page si le bouton d'urgence a coupe."""
        _arret_urgence[0] = bool(actif)

    @staticmethod
    def rearmement_demande() -> bool:
        """Vrai une seule fois, quand la page a demande le reamorcage."""
        if _demande_rearmer[0]:
            _demande_rearmer[0] = False
            return True
        return False

    @staticmethod
    def ouvrir_pilotage():
        """Ouvre la route /commande. Appelee par bras_manuel.py seul."""
        _pilotage[0] = True

    @staticmethod
    def commande():
        """Derniere pose demandee par la page, ou None."""
        return _commande[0]

    @staticmethod
    def reglages():
        return _etat.lire_reglages()

    @staticmethod
    def poser_reglages(d):
        _etat.regler(d)

    def __init__(self, port: int = 8080, racine: str = RACINE):
        if not os.path.isdir(racine):
            raise FileNotFoundError(
                f"dossier {racine} introuvable - il doit contenir index.html, "
                "geometry.js, collide.js et three.min.js")
        _Handler.racine = racine
        self.port = port
        self.serveur: Optional[ThreadingHTTPServer] = None
        self.fil: Optional[threading.Thread] = None

    def demarrer(self, silencieux: bool = False) -> str:
        self.serveur = ThreadingHTTPServer(("0.0.0.0", self.port), _Handler)
        self.fil = threading.Thread(target=self.serveur.serve_forever, daemon=True)
        self.fil.start()
        url = f"http://{_ip_locale()}:{self.port}/"
        if not silencieux:
            print(f"simulateur servi sur {url}")
        return url

    def arreter(self) -> None:
        if self.serveur:
            self.serveur.shutdown()
            self.serveur.server_close()
            self.serveur = None

    @staticmethod
    def publier(servos: Sequence[float], ouverture: Optional[float] = None,
                source: Optional[str] = None) -> None:
        """Pose a afficher. Appelable depuis n'importe quel fil."""
        _etat.ecrire(servos, ouverture, source)

    def __enter__(self) -> "Visualiseur":
        self.demarrer()
        return self

    def __exit__(self, *exc) -> None:
        self.arreter()


# ------------------------------------------------------------ demonstration

def _demo(port: int) -> int:
    from bras_ik import Bras
    try:
        from bras_collision import Collisions
        filtre = Collisions().verifier
    except Exception:
        filtre = None
        print("bras_collision absent : trajectoire non verifiee")

    b = Bras()
    v = Visualiseur(port=port)
    url = v.demarrer()
    print("ouvre cette adresse depuis ton PC, puis laisse tourner\n")

    etapes = [(-120.0, 150.0, 0.0), (-120.0, 95.0, 0.0), (-120.0, 95.0, 24.0),
              (-120.0, 150.0, 24.0), (-260.0, 190.0, 24.0), (-260.0, 97.0, 24.0),
              (-260.0, 97.0, 0.0), (-260.0, 190.0, 0.0)]
    try:
        while True:
            for rayon, z, ouv in etapes:
                cible = (b.base[0] + rayon, b.base[1], z)
                sol = b.ik(*cible, filtre=filtre)
                if sol is None:
                    print(f"  R={abs(rayon):.0f} Z={z:.0f} : hors d'atteinte")
                    continue
                v.publier(sol.servos, ouverture=ouv,
                          source=f"demo  R {abs(rayon):.0f} mm  Z {z:.0f} mm")
                time.sleep(1.2)
    except KeyboardInterrupt:
        print("\narret")
        v.arreter()
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--demo", action="store_true",
                   help="parcourt une sequence de prise et depose, sans materiel")
    a = p.parse_args()
    if a.demo:
        raise SystemExit(_demo(a.port))
    v = Visualiseur(port=a.port)
    v.demarrer()
    print("Ctrl+C pour arreter. La pose reste au repos tant que rien ne publie.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        v.arreter()
