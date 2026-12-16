#!/usr/bin/env python3
"""Regler la nouvelle camera : mise au point, champ de vision, cadence.

La U20CAM-8MP-AF expose focus_absolute (200 a 860), donc la mise au point se
choisit au chiffre pres et se reproduit. Encore faut-il savoir quel chiffre.
Ce script le trouve par balayage et mesure de nettete, au lieu de le chercher
a l'oeil.

    python3 mesurer_champ.py --balayage
        Parcourt focus_absolute, mesure la nettete a chaque pas, et annonce
        la meilleure valeur pour la scene qui est devant la camera.

    python3 mesurer_champ.py --focus 430 --definition 1920x1080
        Fige une valeur, capture une image, l'enregistre.

    python3 mesurer_champ.py --champ 412 --distance 315
        Ne touche pas a la camera : calcule le champ de vision a partir d'une
        largeur lue au reglet, et en deduit ce que ca donne sur le plateau.

TROIS PIEGES, tous rencontres sur ce projet :

1. OpenCV ouvre en YUYV par defaut. Sur cette camera le YUYV plafonne a
   5 images par seconde en 1080p. On force donc le MJPG, et on verifie ce
   qu'on a reellement obtenu - demander ne suffit pas.
2. Ouvrir le peripherique remet des controles V4L2 a leur valeur par defaut.
   On les applique donc APRES l'ouverture, et on les relit.
3. La variance du laplacien ne se compare pas entre definitions. Elle est
   parfaitement valable ici, ou l'on compare des mises au point A DEFINITION
   CONSTANTE, et seulement la.
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import time

PERIPH = "/dev/video2"
FOCUS_MIN, FOCUS_MAX = 200, 860
CONTROLES = {                       # tout en manuel, rien qui derive
    "white_balance_automatic": 0,
    "auto_exposure": 1,             # 1 = Manual Mode
    "exposure_dynamic_framerate": 0,
    "focus_automatic_continuous": 0,
    "zoom_absolute": 100,           # pas de zoom numerique : c'est un recadrage
}


def v4l2(periph: str, **reglages) -> None:
    for cle, val in reglages.items():
        subprocess.run(["v4l2-ctl", "-d", periph, "-c", "%s=%d" % (cle, val)],
                       capture_output=True)


def lire_controle(periph: str, cle: str):
    r = subprocess.run(["v4l2-ctl", "-d", periph, "-C", cle],
                       capture_output=True, text=True)
    for mot in r.stdout.split():
        if mot.isdigit():
            return int(mot)
    return None


def ouvrir(periph: str, largeur: int, hauteur: int):
    import cv2

    cap = cv2.VideoCapture(periph, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit("impossible d'ouvrir %s" % periph)

    # L'ordre compte : le format AVANT la definition, sinon le pilote peut
    # refuser la definition au motif qu'elle n'existe pas en YUYV.
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)

    v4l2(periph, **CONTROLES)        # apres l'ouverture, voir l'en-tete

    obtenu = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
              int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    fourcc = "".join(chr((code >> 8 * i) & 0xFF) for i in range(4))
    print("  %s : %dx%d en %s" % (periph, obtenu[0], obtenu[1], fourcc))
    if obtenu != (largeur, hauteur):
        print("  ATTENTION : %dx%d demandes, %dx%d obtenus."
              % (largeur, hauteur, obtenu[0], obtenu[1]))
    if fourcc != "MJPG":
        print("  ATTENTION : le flux n'est pas en MJPG, la cadence sera basse.")
    return cap, obtenu


def nettete(img, tuiles: int = 6) -> float:
    """Netteté : moyenne du quart le plus detaille de l'image, par tuiles.

    La premiere version prenait la bande centrale, au motif que les bords
    sont les moins nets de tout objectif. Vrai, et inutile : sur la premiere
    scene d'essai le centre tombait sur un tee-shirt blanc uni, qui n'a
    aucun detail a rendre net. Le balayage a donc mesure la nettete d'un
    tee-shirt et rendu une courbe plate entre 3 et 5, alors que l'image
    etait parfaitement nette.

    On decoupe donc en tuiles et on ne garde que le quart le plus detaille :
    la mesure va chercher le detail la ou il se trouve, au lieu de parier
    sur sa position. Toujours a definition constante - une variance de
    laplacien ne se compare pas d'une definition a l'autre.
    """
    import cv2

    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h, w = g.shape
    vals = []
    for i in range(tuiles):
        for j in range(tuiles):
            t = g[i * h // tuiles:(i + 1) * h // tuiles,
                  j * w // tuiles:(j + 1) * w // tuiles]
            vals.append(cv2.Laplacian(t, cv2.CV_64F).var())
    vals.sort()
    k = max(1, len(vals) // 4)
    return float(sum(vals[-k:]) / k)


def diagnostic(img) -> str:
    """Dit si la scene se prete a une mesure de nettete.

    Une scene trop sombre, ou sans aucun detail, rend un balayage
    ininterpretable - et c'est arrive avant qu'on ne s'en apercoive.
    """
    import cv2

    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    moy, sombre, clair = g.mean(), (g < 16).mean(), (g > 240).mean()
    msg = "  scene : luminance moyenne %.0f, %.0f %% de noir, %.0f %% de blanc" \
          % (moy, 100 * sombre, 100 * clair)
    if moy < 40:
        msg += "\n  TROP SOMBRE : augmente --exposition, le balayage ne vaudra rien."
    elif clair > 0.15:
        msg += "\n  BEAUCOUP DE BLANC BRULE : baisse --exposition."
    return msg


def vider(cap, n: int = 5):
    """Jette quelques images : apres un changement de reglage, le pilote
    rend encore des images prises avec l'ancien."""
    for _ in range(n):
        cap.read()


def balayage(a) -> int:
    cap, _ = ouvrir(a.periph, *a.taille)
    vider(cap, 10)
    ok, img = cap.read()
    if ok:
        print(diagnostic(img))
    print("\n  Vise la scene de TRAVAIL - le plateau et ses composants - a la")
    print("  hauteur definitive. Une mise au point reglee sur autre chose, a")
    print("  une autre distance, ne vaudra rien.")
    print("\n  balayage de la mise au point, ne bouge rien devant la camera")
    print("  %8s %8s %12s" % ("demande", "obtenu", "nettete"))

    resultats, ecarts = [], []
    pas = max(1, (FOCUS_MAX - FOCUS_MIN) // max(1, a.pas - 1))
    for f in range(FOCUS_MIN, FOCUS_MAX + 1, pas):
        v4l2(a.periph, focus_absolute=f)
        time.sleep(0.5)              # le moteur doit arriver, et le flux suivre
        vider(cap, 8)
        ok, img = cap.read()
        if not ok:
            print("  lecture echouee a focus=%d" % f)
            continue
        relu = lire_controle(a.periph, "focus_absolute")
        if relu != f:
            ecarts.append((f, relu))
        s = nettete(img)
        resultats.append((f, s))
        print("  %8d %8s %12.1f %s"
              % (f, "" if relu == f else "->%s" % relu, s,
                 "#" * min(60, int(s / 5))))

    if not resultats:
        cap.release()
        raise SystemExit("aucune mesure")

    if ecarts:
        print("\n  ATTENTION : %d valeurs n'ont pas ete prises par le pilote."
              % len(ecarts))
        print("  L'objectif n'a donc pas bouge comme demande, et ce balayage")
        print("  ne veut rien dire. Utilise --auto.")

    meilleur = max(resultats, key=lambda x: x[1])
    pire = min(resultats, key=lambda x: x[1])[1]
    print("\n  meilleure nettete a focus_absolute = %d" % meilleur[0])
    if meilleur[1] < 3.0 * max(pire, 1e-6):
        print("  COURBE TROP PLATE pour conclure : le meilleur ne vaut que"
              " %.1f fois le pire." % (meilleur[1] / max(pire, 1e-6)))
        print("  Vise quelque chose de texture - une page imprimee, des"
              " composants -")
        print("  et verifie la ligne 'scene' ci-dessus.")
    if meilleur[0] in (FOCUS_MIN, FOCUS_MAX):
        print("  ATTENTION : l'optimum est sur une BORNE de la plage.")
        print("  La vraie mise au point est probablement hors d'atteinte :")
        print("  rapproche ou eloigne la camera, puis relance.")
    else:
        print("  Relance avec --pas 25 autour de cette valeur pour affiner,")
        print("  ou directement : --focus %d" % meilleur[0])

    v4l2(a.periph, focus_absolute=meilleur[0])
    vider(cap)
    ok, img = cap.read()
    if ok:
        import cv2
        cv2.imwrite(a.sortie, img)
        print("  image a cette mise au point : %s" % a.sortie)
    cap.release()
    return 0


def auto(a) -> int:
    """Laisser l'autofocus trouver, lire sa valeur, puis la figer.

    C'est la bonne methode, et j'avais commence par la mauvaise. Le module
    a un autofocus a detection de phase : il sait ou est le plan net bien
    mieux qu'un balayage a l'aveugle. On le laisse donc travailler sur la
    scene reelle, on RELIT focus_absolute pour savoir ce qu'il a choisi, et
    on fige cette valeur. Reproductible, et instantane.

    L'autofocus ne travaille que pendant que le flux tourne : il faut donc
    lire des images en continu, pas seulement attendre.
    """
    import cv2

    cap, _ = ouvrir(a.periph, *a.taille)
    v4l2(a.periph, focus_automatic_continuous=1)
    print("\n  autofocus actif. Place la scene comme en service et ne bouge")
    print("  plus pendant %.0f secondes." % a.duree)

    t0, suivi, prochain = time.time(), [], 0.0
    while time.time() - t0 < a.duree:
        cap.read()
        if time.time() - t0 >= prochain:
            prochain += 0.3
            v = lire_controle(a.periph, "focus_absolute")
            if v is not None and (not suivi or suivi[-1] != v):
                suivi.append(v)
                print("    %4.1f s : focus_absolute = %d" % (time.time() - t0, v))

    v4l2(a.periph, focus_automatic_continuous=0)
    vider(cap, 10)
    fige = lire_controle(a.periph, "focus_absolute")
    ok, img = cap.read()

    print("\n  autofocus coupe, valeur figee : focus_absolute = %s" % fige)
    if len(suivi) <= 1:
        print("  L'autofocus n'a jamais fait bouger la valeur. Soit la scene")
        print("  etait deja nette, soit le pilote ne reflete pas sa position.")
    if ok:
        print("  nettete a cette valeur : %.1f" % nettete(img))
        print(diagnostic(img))
        cv2.imwrite(a.sortie, img)
        print("  image : %s" % a.sortie)
    print("\n  Pour la reutiliser sans autofocus :")
    print("    python3 mesurer_champ.py --focus %s" % fige)
    cap.release()
    return 0


def capture(a) -> int:
    import cv2

    cap, obtenu = ouvrir(a.periph, *a.taille)
    if a.focus is not None:
        v4l2(a.periph, focus_absolute=a.focus)
        time.sleep(0.4)
    if a.exposition is not None:
        v4l2(a.periph, exposure_time_absolute=a.exposition)
    vider(cap, 10)

    # Cadence reelle, mesuree et non annoncee.
    t0, n = time.time(), 0
    while n < 30:
        ok, img = cap.read()
        if not ok:
            break
        n += 1
    dt = time.time() - t0
    print("  cadence mesuree : %.1f images par seconde" % (n / dt if dt else 0))
    print("  mise au point   : focus_absolute = %s"
          % lire_controle(a.periph, "focus_absolute"))
    print("  nettete         : %.1f" % nettete(img))

    cv2.imwrite(a.sortie, img)
    print("  image enregistree : %s  (%dx%d)" % (a.sortie, *obtenu))
    cap.release()
    return 0


def champ(a) -> int:
    """Deduit le champ d'une largeur lue au reglet, et ce qu'elle implique."""
    h = 2 * math.degrees(math.atan((a.champ / 2) / a.distance))
    print("\n  largeur %.0f mm vue a %.0f mm  ->  champ horizontal %.1f deg"
          % (a.champ, a.distance, h))
    print("\n  %8s %11s %10s %12s" % ("hauteur", "largeur vue", "mm/px", "MLCC 1812"))
    for d in (200, 250, 300, 315, 350, 400, 450, 500):
        L = 2 * d * math.tan(math.radians(h / 2))
        mmpx = L / a.pixels
        print("  %6d mm %9.0f mm %9.3f %7.0f x %2.0f px"
              % (d, L, mmpx, 4.5 / mmpx, 3.2 / mmpx))
    print("\n  Pour memoire, l'ancienne camera : 0,320 mm/px, 14 x 10 px.")
    print("  Volume de main a 450 mm : %.0f mm de large (avant : 586)."
          % (2 * 450 * math.tan(math.radians(h / 2))))
    return 0


def taille(txt: str):
    try:
        w, hh = txt.lower().split("x")
        return int(w), int(hh)
    except Exception:
        raise argparse.ArgumentTypeError("definition au format LARGEURxHAUTEUR")


if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="mise au point, champ et cadence de la camera USB")
    p.add_argument("--periph", default=PERIPH, help="defaut %s" % PERIPH)
    p.add_argument("--definition", dest="taille", type=taille,
                   default=(1920, 1080), help="defaut 1920x1080")
    p.add_argument("--auto", action="store_true",
                   help="laisser l'autofocus trouver, lire sa valeur, la figer"
                        " - la methode a privilegier")
    p.add_argument("--duree", type=float, default=6.0,
                   help="secondes laissees a l'autofocus (defaut 6)")
    p.add_argument("--balayage", action="store_true",
                   help="parcourir focus_absolute et trouver le plus net")
    p.add_argument("--pas", type=int, default=15,
                   help="nombre de points du balayage (defaut 15)")
    p.add_argument("--focus", type=int, help="imposer focus_absolute, 200 a 860")
    p.add_argument("--exposition", type=int,
                   help="exposure_time_absolute, 100 a 10000")
    p.add_argument("--sortie", default="camera.jpg", help="defaut camera.jpg")
    p.add_argument("--champ", type=float,
                   help="largeur en mm lue au reglet, pour calculer le champ")
    p.add_argument("--distance", type=float, default=315.0,
                   help="distance en mm a laquelle le reglet a ete lu")
    p.add_argument("--pixels", type=int, default=3280,
                   help="largeur du capteur en pixels pour le tableau")
    a = p.parse_args()

    if a.champ is not None:
        sys.exit(champ(a))
    if a.auto:
        sys.exit(auto(a))
    if a.balayage:
        sys.exit(balayage(a))
    sys.exit(capture(a))
