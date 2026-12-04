#!/usr/bin/env python3
"""Releve ce que la carte sait afficher sur HDMI.

Pourquoi ce script existe. Faire sortir le retour camera sur HDMI peut
s'ecrire de quatre facons tres differentes, et le choix ne se devine pas :

  - cv2.imshow, si et seulement si l'OpenCV installe a ete compile avec le
    support d'affichage. Les roues `opencv-contrib-python` l'ont, les
    `*-headless` ne l'ont pas, et les deux s'importent pareil ;
  - une fenetre dans un serveur graphique deja lance, X11 ou Wayland ;
  - pygame ou SDL sur le pilote kmsdrm ou fbcon, sans serveur graphique ;
  - l'ecriture directe dans /dev/fb0, qui marche partout ou il existe mais
    demande de convertir les pixels a la main.

Le script ne choisit rien : il releve, et le resultat decide.

    python3 sonder_affichage.py
"""

from __future__ import annotations

import glob
import os
import subprocess
import sys


def titre(t: str) -> None:
    print("\n=== %s" % t)


def lire(chemin: str) -> str:
    try:
        with open(chemin, encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except Exception as e:
        return "(illisible : %s)" % e


def commande(cmd: list) -> str:
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        return (r.stdout + r.stderr).strip() or "(rien)"
    except FileNotFoundError:
        return "(commande absente)"
    except Exception as e:
        return "(echec : %s)" % e


def main() -> int:
    titre("serveur graphique")
    for v in ("DISPLAY", "WAYLAND_DISPLAY", "XDG_SESSION_TYPE",
              "XDG_RUNTIME_DIR", "SDL_VIDEODRIVER"):
        print("  %-18s %s" % (v, os.environ.get(v) or "(vide)"))
    socles = sorted(glob.glob("/tmp/.X11-unix/*")) + \
             sorted(glob.glob(os.environ.get("XDG_RUNTIME_DIR", "/run/user/1000")
                              + "/wayland-*"))
    print("  sockets           %s" % (", ".join(socles) or "aucun"))
    print("  cible systemd     %s" % commande(["systemctl", "get-default"]))

    titre("sorties video : DRM et framebuffer")
    cartes = sorted(glob.glob("/sys/class/drm/card*-*"))
    if not cartes:
        print("  aucun connecteur DRM")
    for c in cartes:
        nom = os.path.basename(c)
        etat = lire(os.path.join(c, "status"))
        modes = lire(os.path.join(c, "modes")).splitlines()
        print("  %-24s %-12s %s" % (nom, etat,
                                    modes[0] if modes else "(aucun mode)"))
    print("  /dev/dri          %s" % (", ".join(sorted(
        os.path.basename(p) for p in glob.glob("/dev/dri/*"))) or "absent"))
    for fb in sorted(glob.glob("/dev/fb*")):
        base = "/sys/class/graphics/" + os.path.basename(fb)
        print("  %-18s %s pixels, %s bits, acces %s"
              % (fb, lire(base + "/virtual_size"),
                 lire(base + "/bits_per_pixel"),
                 "oui" if os.access(fb, os.W_OK) else "NON"))
    if not glob.glob("/dev/fb*"):
        print("  /dev/fb*          absent")

    titre("OpenCV : support d'affichage")
    try:
        import cv2
        print("  version           %s" % cv2.__version__)
        infos = cv2.getBuildInformation()
        garde = ("GUI", "GTK", "QT", "Qt", "Win32 UI", "Cocoa", "VTK",
                 "GStreamer", "FFMPEG")
        for ligne in infos.splitlines():
            if any(g in ligne for g in garde) and ":" in ligne:
                print("   ", ligne.strip())
    except Exception as e:
        print("  import cv2 echoue : %s" % e)

    # L'essai d'ouverture de fenetre est fait dans un SOUS-PROCESSUS, parce
    # que Qt n'y leve pas une exception : il appelle abort() et tue le
    # processus. Teste en direct, cette sonde mourait avant d'avoir affiche
    # le reste de son releve, c'est-a-dire precisement quand on en a besoin.
    essai = subprocess.run(
        [sys.executable, "-c",
         "import cv2; cv2.namedWindow('sonde', cv2.WINDOW_NORMAL);"
         " cv2.destroyWindow('sonde'); print('ok')"],
        capture_output=True, text=True)
    if "ok" in essai.stdout:
        print("  namedWindow       ACCEPTE - cv2.imshow suffit")
    else:
        motif = (essai.stderr or essai.stdout).strip().splitlines()
        print("  namedWindow       REFUSE (code %d)" % essai.returncode)
        for l in motif[:4]:
            print("     ", l.strip())

    titre("paquets qui touchent a l'affichage")
    liste = commande([sys.executable, "-m", "pip", "list"])
    garde = ("opencv", "mediapipe", "numpy", "pygame", "PyQt", "pyqt",
             "sdl", "SDL", "pillow", "Pillow", "kms", "drm")
    vus = [l for l in liste.splitlines() if any(g in l for g in garde)]
    print("  " + "\n  ".join(vus) if vus else "  (aucun)")

    titre("ce que ce releve doit permettre de decider")
    print("""  1. un serveur graphique tourne-t-il, ou faut-il s'en passer ;
  2. namedWindow est-il ACCEPTE - alors cv2.imshow suffit ;
  3. sinon, /dev/fb0 existe-t-il et est-il accessible en ecriture ;
  4. sinon, /dev/dri existe-t-il, pour pygame sur kmsdrm.""")
    return 0


if __name__ == "__main__":
    sys.exit(main())
