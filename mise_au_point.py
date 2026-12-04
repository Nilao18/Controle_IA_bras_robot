#!/usr/bin/env python3
"""Mise au point de l'objectif, en plein ecran sur le HDMI, sans navigateur.

Lance depuis l'icone du bureau. On tourne la bague de l'objectif en regardant
le score de nettete de la zone verte : il faut DEPASSER le pic puis revenir
dessus. Le panneau garde le meilleur score atteint et affiche ou l'on en est.

    trieur : plateau a ~30 cm, viser le plateau (un reglet, des composants)
    bras   : main a 1 m et plus, viser la main ou un objet a cette distance

Le score ne se compare qu'a scene et eclairage egaux : on remet le maximum a
zero quand on change de scene.

Commandes : clic sur ZERO / TOURNER / FERMER, ou touches R, T et Q / Echap.
TOURNER fait defiler les quatre orientations ; le choix est garde dans
~/mise_au_point.json. Par defaut, celle de la demo A (retournement vertical).
Erreurs ecrites dans ~/mise_au_point.log (il n'y a pas de terminal).
"""

import json
import os
import re
import subprocess
import sys
import time
import traceback
from collections import deque

import cv2
import numpy as np

from capture_definitions import ouvrir, zone_centrale, nettete

DEFINITION = (1280, 720)          # definition native du capteur (mesure du 4/12)
FENETRE = "mise au point"
JOURNAL = os.path.expanduser("~/mise_au_point.log")
REGLAGE = os.path.expanduser("~/mise_au_point.json")
# code cv2.flip, ou None ; dans l'ordre du bouton TOURNER
ORIENTATIONS = [(0, "retournee (comme le bras)"), (-1, "tournee de 180"),
                (1, "miroir"), (None, "brute")]
LISSAGE = 5                       # images : mediane contre le bruit du score
VERT = (0, 220, 0)
BLANC = (255, 255, 255)
GRIS = (90, 90, 90)
FOND = (17, 17, 17)


def taille_ecran():
    """(largeur, hauteur) de l'ecran, rotation comprise. Repli : portrait 1080p."""
    try:
        sortie = subprocess.run(["xrandr", "--query"], capture_output=True,
                                text=True, timeout=3).stdout
        m = re.search(r"current (\d+) x (\d+)", sortie)
        if m:
            return int(m.group(1)), int(m.group(2))
    except Exception:
        pass
    return 1080, 1920


def lire_orientation():
    try:
        with open(REGLAGE) as f:
            i = int(json.load(f)["orientation"])
        return i % len(ORIENTATIONS)
    except Exception:
        return 0


def garder_orientation(i):
    try:
        with open(REGLAGE, "w") as f:
            json.dump({"orientation": i}, f)
    except OSError:
        pass


def texte(img, t, x, y, taille, couleur=BLANC, epais=2, centre=False):
    (w, h), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, taille, epais)
    if centre:
        x -= w // 2
    cv2.putText(img, t, (x, y + h), cv2.FONT_HERSHEY_SIMPLEX, taille, couleur,
                epais, cv2.LINE_AA)
    return h


class Ecran:
    """Compose l'ecran : vue, score, loupe, boutons. Portrait ou paysage."""

    def __init__(self, largeur, hauteur):
        self.W, self.H = largeur, hauteur
        self.boutons = {}                 # nom -> (x0, y0, x1, y1)

    def bouton(self, img, nom, etiquette, x0, y0, x1, y1):
        cv2.rectangle(img, (x0, y0), (x1, y1), GRIS, -1)
        cv2.rectangle(img, (x0, y0), (x1, y1), BLANC, 2)
        texte(img, etiquette, (x0 + x1) // 2, (y0 + y1) // 2 - 18, 1.3,
              centre=True, epais=3)
        self.boutons[nom] = (x0, y0, x1, y1)

    def clic(self, x, y):
        for nom, (x0, y0, x1, y1) in self.boutons.items():
            if x0 <= x <= x1 and y0 <= y <= y1:
                return nom
        return None

    def composer(self, img, score, maxi, img_s, orientation=""):
        W, H = self.W, self.H
        c = np.full((H, W, 3), FOND, np.uint8)
        u = max(1, min(W, H) // 1080)     # echelle des textes
        marge = 20 * u
        y = marge

        # titre
        y += texte(c, "MISE AU POINT", W // 2, y, 1.6 * u, centre=True, epais=3) + marge

        # vue entiere, zone mesuree en vert
        h0, w0 = img.shape[:2]
        _, (x0, y0, cote) = zone_centrale(img)
        vue = img.copy()
        cv2.rectangle(vue, (x0, y0), (x0 + cote, y0 + cote), VERT, 3)
        # pleine largeur en portrait ; en paysage la hauteur limite (40 % de l'ecran)
        lv = min(W - 2 * marge, round(0.40 * H * w0 / h0))
        hv = round(h0 * lv / w0)
        xv = (W - lv) // 2
        c[y:y + hv, xv:xv + lv] = cv2.resize(vue, (lv, hv), interpolation=cv2.INTER_AREA)
        y += hv + marge

        # score
        part = score / maxi if maxi > 0 else 0.0
        y += texte(c, "nettete de la zone verte", W // 2, y, 0.9 * u, GRIS, centre=True) + marge // 2
        y += texte(c, "%.0f" % score, W // 2, y, 3.2 * u, centre=True, epais=6) + marge
        cv2.rectangle(c, (marge, y), (W - marge, y + 40 * u), GRIS, -1)
        couleur = VERT if part >= 0.95 else (0, 200, 255)
        cv2.rectangle(c, (marge, y), (marge + int((W - 2 * marge) * min(part, 1.0)),
                                      y + 40 * u), couleur, -1)
        y += 40 * u + marge // 2
        y += texte(c, "max %.0f   -   %d %% du max" % (maxi, round(100 * part)),
                   W // 2, y, 1.0 * u, centre=True) + marge
        y += texte(c, "%.0f img/s   -   image %s" % (img_s, orientation),
                   W // 2, y, 0.7 * u, GRIS, centre=True) + marge

        # boutons en bas
        hb = 120 * u
        yb = H - marge - hb
        lb = (W - 4 * marge) // 3
        for i, (nom, etiquette) in enumerate((("zero", "ZERO"), ("tourner", "TOURNER"),
                                              ("fermer", "FERMER"))):
            xb = marge + i * (lb + marge)
            self.bouton(c, nom, etiquette, xb, yb, xb + lb, yb + hb)

        # loupe : centre de l'image, pixels natifs agrandis sans lissage
        dispo_h = yb - marge - y
        dispo_w = W - 2 * marge
        if dispo_h > 100:
            k = max(1, min(dispo_w // 320, dispo_h // 240))   # agrandissement entier
            lw, lh = dispo_w // k, dispo_h // k
            cx, cy = w0 // 2, h0 // 2
            loupe = img[max(0, cy - lh // 2):cy + lh // 2, max(0, cx - lw // 2):cx + lw // 2]
            loupe = cv2.resize(loupe, (loupe.shape[1] * k, loupe.shape[0] * k),
                               interpolation=cv2.INTER_NEAREST)
            lh2, lw2 = loupe.shape[:2]
            xl = (W - lw2) // 2
            c[y:y + lh2, xl:xl + lw2] = loupe
            texte(c, "loupe x%d" % k, xl + 10, y + 10, 0.8 * u, VERT)
        return c


def principal(device=0):
    # exposition automatique : bras_main remet la sienne a son demarrage
    subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % device,
                    "--set-ctrl=auto_exposure=3"], capture_output=True)
    cap = ouvrir(device, *DEFINITION)
    ecran = Ecran(*taille_ecran())
    etat = {"maxi": 0.0, "fin": False, "orientation": lire_orientation()}

    def tourner():
        etat["orientation"] = (etat["orientation"] + 1) % len(ORIENTATIONS)
        garder_orientation(etat["orientation"])
    recents = deque(maxlen=LISSAGE)

    def souris(evenement, x, y, *_):
        if evenement == cv2.EVENT_LBUTTONDOWN:
            nom = ecran.clic(x, y)
            if nom == "zero":
                etat["maxi"] = 0.0
            elif nom == "tourner":
                tourner()
            elif nom == "fermer":
                etat["fin"] = True

    cv2.namedWindow(FENETRE, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(FENETRE, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    cv2.setMouseCallback(FENETRE, souris)

    t_prec, img_s = time.monotonic(), 0.0
    try:
        while not etat["fin"]:
            ok, img = cap.read()
            if not ok:
                continue
            code, libelle = ORIENTATIONS[etat["orientation"]]
            if code is not None:
                img = cv2.flip(img, code)
            recents.append(nettete(img, 0.30))
            score = float(np.median(recents))
            if len(recents) == LISSAGE:
                etat["maxi"] = max(etat["maxi"], score)
            t = time.monotonic()
            img_s = 0.9 * img_s + 0.1 / max(t - t_prec, 1e-3)
            t_prec = t
            cv2.imshow(FENETRE, ecran.composer(img, score, etat["maxi"], img_s, libelle))
            touche = cv2.waitKey(1) & 0xFF
            if touche in (ord("q"), ord("Q"), 27):
                break
            if touche in (ord("r"), ord("R")):
                etat["maxi"] = 0.0
            if touche in (ord("t"), ord("T")):
                tourner()
            if cv2.getWindowProperty(FENETRE, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        principal()
    except Exception:
        with open(JOURNAL, "a") as f:
            f.write(time.strftime("%Y-%m-%d %H:%M:%S ") + traceback.format_exc() + "\n")
        sys.exit(1)
