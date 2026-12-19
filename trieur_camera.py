#!/usr/bin/env python3
"""Ouverture et reglage de la camera du trieur, partages par tous ses outils.

`cadrage_plateau.py` et `collecte_trieur.py` DOIVENT regler la camera de la
meme facon : on cadre pour collecter, et une image cadree sous une exposition
qui n'est pas celle de la collecte ne sert a rien. D'ou ce module commun
plutot que deux copies qui divergeraient a la premiere correction.
"""

import subprocess
import time

import cv2
import numpy as np

# Champ horizontal mesure au damier le 16 decembre (fx = 754,7 px en
# 640 x 480). Le capteur de l'IMX319 est en 4:3 comme les definitions
# utilisees ici, donc le champ ne devrait pas dependre de la definition -
# mais c'est une DEDUCTION, pas une mesure : l'ancienne camera recadrait
# silencieusement selon la definition. A verifier a la regle.
CHAMP_H_DEG = 46.0

# Reglages communs. auto_exposure=1 veut dire MANUEL en V4L2, pas
# automatique. Tout est fige pendant la collecte : la segmentation compare
# chaque image a un fond photographie une fois, donc la moindre derive
# d'exposition, de balance des blancs ou de mise au point deplacerait ce
# fond sous les pieces.
CONTROLES = {
    "white_balance_automatic": 0,
    "auto_exposure": 1,
    "exposure_dynamic_framerate": 0,
    "focus_automatic_continuous": 0,
    "zoom_absolute": 100,
}


def v4l2(device, **valeurs):
    """Ecrit des controles V4L2. Silencieux si l'outil ou le controle manque."""
    if not valeurs:
        return
    arg = ",".join("%s=%d" % (k, int(v)) for k, v in valeurs.items())
    try:
        subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % device,
                        "--set-ctrl=" + arg], check=False, capture_output=True)
    except FileNotFoundError:
        pass


def lire_controle(device, nom):
    """Valeur courante d'un controle V4L2, ou None."""
    try:
        r = subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % device,
                            "-C", nom], capture_output=True, text=True)
    except FileNotFoundError:
        return None
    for ligne in r.stdout.splitlines():
        if ":" in ligne:
            try:
                return int(ligne.split(":")[1])
            except ValueError:
                pass
    return None


def bornes_controle(device, nom):
    """(min, max) d'un controle V4L2, ou None."""
    try:
        r = subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % device,
                            "--list-ctrls"], capture_output=True, text=True)
    except FileNotFoundError:
        return None
    for ligne in r.stdout.splitlines():
        if nom not in ligne:
            continue
        mn = mx = None
        for jeton in ligne.split():
            if jeton.startswith("min="):
                mn = int(jeton[4:])
            elif jeton.startswith("max="):
                mx = int(jeton[4:])
        if mn is not None and mx is not None:
            return mn, mx
    return None


def trouver_device():
    """Le /dev/videoN de la camera USB, via la detection de bras_main."""
    try:
        from bras_main import trouver_camera
        return trouver_camera(640, 480, bavard=False)
    except Exception:
        return 2        # la InnoMaker se presente sur video2, video3 etant
                        # son flux de metadonnees


def vider(cap, n=8):
    for _ in range(n):
        cap.read()


def ouvrir(device, largeur, hauteur, bavard=True):
    """Ouvre la camera et la rend utilisable, dans cet ordre precis.

    Trois pieges, tous payes comptant sur cette camera :

    - OpenCV ouvre en YUYV par defaut, ou le capteur s'effondre a quelques
      images par seconde en haute definition. Le format se force AVANT la
      definition.
    - OUVRIR LE PERIPHERIQUE REMET LES CONTROLES A LEUR DEFAUT. Les ecrire
      avant VideoCapture ne sert donc a rien ; ils viennent apres.
    - les premieres images sortent pendant que le capteur etablit son
      exposition. Prendre un FOND la-dessus fausserait toute la collecte,
      puisque chaque image lui sera ensuite comparee.
    """
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)
    if not cap.isOpened():
        raise SystemExit("camera /dev/video%d inaccessible" % device)
    v4l2(device, **CONTROLES)

    obtenue = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
               int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    if obtenue != (largeur, hauteur) and bavard:
        print("ATTENTION : definition demandee %dx%d, obtenue %dx%d"
              % (largeur, hauteur, obtenue[0], obtenue[1]))

    t0, precedente, stables = time.time(), None, 0
    while time.time() - t0 < 5.0:
        ok, img = cap.read()
        if not ok or img is None or not img.size:
            continue
        lum = float(img[::16, ::16].mean())
        if precedente is not None and abs(lum - precedente) < 0.5:
            stables += 1
            if stables >= 5:
                break
        else:
            stables = 0
        precedente = lum
    if bavard:
        print("camera prete en %.1f s (%dx%d)"
              % (time.time() - t0, obtenue[0], obtenue[1]))
    return cap, obtenue


def faire_le_point(cap, device, secondes=5.0):
    """Autofocus sur la scene reelle, puis la valeur trouvee est FIGEE.

    L'autofocus a detection de phase sait ou est le plan net bien mieux
    qu'un balayage a l'aveugle : on le laisse travailler, on relit
    focus_absolute pour savoir ce qu'il a choisi, et on le coupe en gardant
    cette valeur. Une mise au point qui derive en cours de collecte
    changerait la taille apparente des pieces d'une capture a l'autre.

    Il lui faut du contraste : sur un plateau blanc et vide il n'accroche
    rien, d'ou la consigne de poser une piece au centre avant.
    """
    v4l2(device, focus_automatic_continuous=1)
    t0 = time.time()
    while time.time() - t0 < secondes:
        cap.read()
    v4l2(device, focus_automatic_continuous=0)
    vider(cap)
    return lire_controle(device, "focus_absolute")


def hautes_lumieres(img):
    """(99e centile, % de pixels satures) de la luminance."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)[::4, ::4]
    return float(np.percentile(g, 99)), 100.0 * float((g >= 250).mean())


def regler_exposition(cap, device, cible=235.0, essais=9, bavard=True):
    """Pose la plus longue qui n'ECRETE PAS le blanc, puis on la fige.

    Sur un plateau blanc, le critere utile n'est pas la luminosite moyenne
    mais la saturation des hautes lumieres. Un plateau brule est un plateau
    sans texture : la segmentation ne distingue plus le fond d'une piece
    claire - c'est deja la limite connue de la methode - et rien ne
    rattrape ce qui a ete ecrete. On vise donc un 99e centile vers 235, soit
    un blanc franc mais qui garde sa matiere.

    L'exposition est reglee UNE FOIS puis figee, jamais laissee en
    automatique : le fond est photographie une seule fois et toutes les
    images lui sont comparees.
    """
    lo, hi = bornes_controle(device, "exposure_time_absolute") or (100, 10000)
    e = lire_controle(device, "exposure_time_absolute") or max(lo, hi // 10)
    p99, brules = 255.0, 100.0
    for _ in range(essais):
        v4l2(device, exposure_time_absolute=int(e))
        vider(cap, 6)
        ok, img = cap.read()
        if not ok:
            continue
        p99, brules = hautes_lumieres(img)
        if abs(p99 - cible) <= 6:
            break
        facteur = min(max(cible / max(p99, 1.0), 0.25), 4.0)
        suivant = int(min(max(round(e * facteur), lo), hi))
        if suivant == e:
            break
        e = suivant
    if bavard:
        print("exposition %d (sur %d-%d) -> 99e centile %.0f, %.1f %% de"
              " pixels brules" % (e, lo, hi, p99, brules))
        if p99 > cible + 10:
            print("  le blanc sature encore a la pose la plus courte :"
                  " baisse l'eclairage du plateau.")
    return int(e), p99, brules
