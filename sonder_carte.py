#!/usr/bin/env python3
"""Releve ce qu'il faut a une carte neuve pour faire tourner le simulateur.

Ecrit pour la Grinn GenioBoard - MediaTek Genio 510 ou 700, aarch64 - mais
il ne suppose rien d'elle : il regarde, et le resultat dit quoi installer.

Ce qu'il faut, et pourquoi chaque ligne est la :

  - architecture aarch64 et une version de Python que les roues couvrent.
    MediaPipe ne publie pas pour toutes les versions, et une version trop
    recente se traduit par un "no matching distribution" qui ressemble a un
    probleme de reseau ;
  - mediapipe, opencv, numpy, et surtout leur version : la chaine tourne sur
    mediapipe 0.10.18, numpy 1.26.4, opencv-contrib 4.11 ;
  - une camera USB qui rende vraiment une image, pas seulement un /dev/video
    present - la carte a aussi des noeuds video pour ses codecs materiels,
    qui s'ouvrent et ne filment rien ;
  - un navigateur pour le simulateur en plein ecran, et un serveur
    graphique ou le mettre ;
  - de quoi mesurer ce que vaut la carte : nombre et type de coeurs.

    python3 sonder_carte.py
"""

from __future__ import annotations

import glob
import os
import platform
import shutil
import subprocess
import sys


def titre(t: str) -> None:
    print("\n=== %s" % t)


def commande(cmd, defaut="(absent)") -> str:
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        return (r.stdout + r.stderr).strip() or defaut
    except FileNotFoundError:
        return defaut
    except Exception as e:
        return "(echec : %s)" % e


def lire(chemin: str, defaut="(illisible)") -> str:
    try:
        with open(chemin, encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except Exception:
        return defaut


def main() -> int:
    titre("la machine")
    print("  systeme           %s" % commande(["uname", "-sr"]))
    print("  architecture      %s" % platform.machine())
    nom = [l for l in lire("/etc/os-release").splitlines()
           if l.startswith("PRETTY_NAME")]
    print("  distribution      %s" % (nom[0].split("=", 1)[1].strip('"')
                                      if nom else "(inconnue)"))
    print("  modele            %s" % lire("/proc/device-tree/model", "(inconnu)")
          .replace("\x00", ""))
    print("  python            %s" % sys.version.split()[0])

    titre("processeur")
    # Les grappes A78 et A55 n'ont pas la meme frequence : MediaPipe profite
    # des grosses, et savoir combien il y en a dit ce qu'on peut esperer.
    freqs = {}
    for c in sorted(glob.glob("/sys/devices/system/cpu/cpu[0-9]*")):
        f = lire(os.path.join(c, "cpufreq/cpuinfo_max_freq"), "")
        if f.isdigit():
            freqs.setdefault(int(f) // 1000, []).append(os.path.basename(c))
    for mhz, lst in sorted(freqs.items(), reverse=True):
        print("  %4d MHz          %d coeurs (%s)" % (mhz, len(lst),
                                                     ", ".join(lst)))
    if not freqs:
        print("  (pas de cpufreq)  %s coeurs" % os.cpu_count())
    print("  gouverneur        %s" % lire(
        "/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor", "(aucun)"))

    titre("paquets de la chaine")
    attendus = {"mediapipe": "0.10.18", "numpy": "1.26.4",
                "opencv-contrib-python": "4.11", "opencv-python": "-"}
    liste = commande([sys.executable, "-m", "pip", "list"], "")
    vus = {}
    for l in liste.splitlines():
        p = l.split()
        if len(p) >= 2:
            vus[p[0].lower()] = p[1]
    for nom_p, ref in attendus.items():
        v = vus.get(nom_p)
        etat = ("%-10s (teste avec %s)" % (v, ref)) if v else "ABSENT"
        print("  %-24s %s" % (nom_p, etat))
    for mod in ("cv2", "mediapipe", "numpy"):
        try:
            m = __import__(mod)
            print("  import %-17s ok, version %s"
                  % (mod, getattr(m, "__version__", "?")))
        except Exception as e:
            print("  import %-17s ECHEC : %s" % (mod, str(e).split("\n")[0]))

    titre("cameras")
    # Un /dev/video qui s'ouvre ne filme pas forcement : les codecs
    # materiels de la carte en exposent aussi. On lit donc une image.
    try:
        import cv2
        for dev in sorted(glob.glob("/dev/video*")):
            n = int(dev.replace("/dev/video", ""))
            cap = cv2.VideoCapture(n, cv2.CAP_V4L2)
            ok = False
            taille = ""
            if cap.isOpened():
                ok, img = cap.read()
                if ok and img is not None:
                    taille = "%dx%d" % (img.shape[1], img.shape[0])
            cap.release()
            print("  %-14s %s %s" % (dev, "IMAGE LUE" if ok else "rien", taille))
    except Exception as e:
        print("  essai impossible sans cv2 : %s" % e)
    print("  v4l2-ctl         %s" % ("present" if shutil.which("v4l2-ctl")
                                     else "absent (apt install v4l-utils)"))

    titre("affichage et navigateur")
    for v in ("DISPLAY", "WAYLAND_DISPLAY", "XDG_SESSION_TYPE"):
        print("  %-18s %s" % (v, os.environ.get(v) or "(vide)"))
    for c in sorted(glob.glob("/sys/class/drm/card*-*")):
        print("  %-18s %s" % (os.path.basename(c),
                              lire(os.path.join(c, "status"))))
    for nav in ("chromium", "chromium-browser", "google-chrome", "firefox",
                "epiphany-browser", "midori"):
        ou = shutil.which(nav)
        if ou:
            print("  navigateur        %s" % ou)
            break
    else:
        print("  navigateur        AUCUN (apt install chromium-browser)")

    titre("reseau et outils")
    for outil in ("git", "pip3", "python3"):
        print("  %-18s %s" % (outil, shutil.which(outil) or "absent"))

    titre("ce que ce releve decide")
    print("""  1. architecture aarch64 et import de mediapipe reussi
     -> la chaine tourne, il n'y a qu'a cloner et lancer ;
  2. un /dev/video qui rend IMAGE LUE
     -> c'est celui a passer en --device ;
  3. un navigateur et un serveur graphique
     -> le simulateur s'affiche en plein ecran sur le HDMI ;
  4. le nombre de gros coeurs
     -> ce qu'on peut esperer de la detection, et donc --fils.""")
    return 0


if __name__ == "__main__":
    sys.exit(main())
