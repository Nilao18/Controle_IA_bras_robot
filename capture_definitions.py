#!/usr/bin/env python3
"""Banc des definitions de la camera (demo B, trieur).

Capture la MEME scene immobile dans chaque definition MJPG annoncee par la
camera, et mesure si les grandes definitions portent vraiment plus de detail
que le 640 x 480 -- beaucoup de cameras USB annoncent du 1080p interpole.

Indice de detail : on reduit l'image a 640 de large puis on la remet a
sa taille. Ce que cet aller-retour efface est le detail que le
640 ne peut pas porter. Indice seulement : le verdict se fait sur les images.

Usage (bras_main arrete : la camera ne s'ouvre qu'une fois) :
    python3 ~/capture_definitions.py
    python3 ~/capture_definitions.py --device 0 --dossier ~/definitions

Scene conseillee : un regle et quelques composants sur fond blanc, camera
au-dessus, rien ne bouge pendant la mesure.
"""

import argparse
import os
import time

import cv2
import numpy as np

DEFINITIONS = [(1920, 1080), (1280, 720), (640, 480)]


def ouvrir(device, largeur, hauteur):
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)
    cap.set(cv2.CAP_PROP_FPS, 30)
    return cap


def capturer(device, largeur, hauteur, attente_s, moyenne):
    """Laisse l'exposition se poser, puis moyenne quelques images
    pour que le bruit du capteur ne passe pas pour du detail."""
    cap = ouvrir(device, largeur, hauteur)
    if not cap.isOpened():
        raise SystemExit(f"camera {device} introuvable")
    t0 = time.monotonic()
    while time.monotonic() - t0 < attente_s:
        cap.read()
    images = []
    while len(images) < moyenne:
        ok, img = cap.read()
        if ok:
            images.append(img.astype(np.float32))
    cap.release()
    return np.mean(images, axis=0)


def detail_au_dela_de_640(img):
    """Ecart moyen (niveaux de gris, 0-255) entre l'image et son
    aller-retour par 640 de large. ~0 : aucune information en plus."""
    gris = cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_BGR2GRAY).astype(np.float32)
    h, w = gris.shape
    if w <= 640:
        return 0.0
    petit = cv2.resize(gris, (640, round(h * 640 / w)), interpolation=cv2.INTER_AREA)
    retour = cv2.resize(petit, (w, h), interpolation=cv2.INTER_CUBIC)
    return float(np.mean(np.abs(gris - retour)))


def nettete(img):
    """Variance du laplacien, a la taille native."""
    gris = cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gris, cv2.CV_64F).var())


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--device", type=int, default=0)
    p.add_argument("--dossier", default=os.path.expanduser("~/definitions"))
    p.add_argument("--attente", type=float, default=2.0,
                   help="secondes laissees a l'exposition automatique")
    p.add_argument("--moyenne", type=int, default=8,
                   help="images moyennees par definition")
    a = p.parse_args()
    os.makedirs(a.dossier, exist_ok=True)

    print(f"{'demandee':>11}  {'obtenue':>11}  {'detail>640':>10}  {'nettete':>8}  fichier")
    for largeur, hauteur in DEFINITIONS:
        img = capturer(a.device, largeur, hauteur, a.attente, a.moyenne)
        h, w = img.shape[:2]
        chemin = os.path.join(a.dossier, f"def_{w}x{h}.png")
        cv2.imwrite(chemin, img.astype(np.uint8))
        print(f"{largeur:>5}x{hauteur:<5}  {w:>5}x{h:<5}  "
              f"{detail_au_dela_de_640(img):>10.2f}  {nettete(img):>8.1f}  {chemin}")

    print("\n'detail>640' depend de la scene et du bruit : il ne se lit pas dans")
    print("l'absolu, seulement en comparant les definitions entre elles sur la")
    print("meme scene. Le verdict se fait en regardant les images.")


if __name__ == "__main__":
    main()
