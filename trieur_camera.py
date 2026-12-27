#!/usr/bin/env python3
"""Ouverture et reglage de la camera du trieur, partages par tous ses outils.

`cadrage_plateau.py` et `collecte_trieur.py` DOIVENT regler la camera de la
meme facon : on cadre pour collecter, et une image cadree sous une exposition
qui n'est pas celle de la collecte ne sert a rien. D'ou ce module commun
plutot que deux copies qui divergeraient a la premiere correction.
"""

import subprocess
import threading
import time

import cv2
import numpy as np

# Champ horizontal en 2048 x 1536, MESURE a la regle le 19 decembre :
# 355 mm de large vus a 300 mm de hauteur. J'avais suppose 46 degres, par
# mise a l'echelle de la calibration du bras (fx = 754,7 px en 640 x 480) et
# parce que le capteur est en 4:3 comme les deux definitions. C'ETAIT FAUX :
# le 640 x 480 est un RECADRAGE CENTRAL qui ne voit que 72 % de la largeur,
# exactement comme le faisait l'ancienne camera.
#
# Consequence a ne pas oublier : la calibration optique de ~/bras_objectif.json
# ne vaut pas ici. Il faudra un nouveau damier a cette definition avant de
# faire atteindre les pieces par le bras ; la classification, elle, n'a
# besoin d'aucune calibration.
# CONFIGURATION DE SERVICE, MESUREE A LA REGLE le 19 decembre et figee :
# camera a 190 mm au-dessus du plateau, 250 mm de large visibles, soit
# 0,122 mm/px et 37 px sur une MLCC 1812 - au-dessus des 31 px qu'on visait.
# La zone utile, hors de la marge ou la segmentation rejette les pieces qui
# touchent le bord, fait 228 x 171 mm, mesuree elle aussi : un plateau A5
# (210 x 148) y tient avec de la marge. focus_absolute = 200.
HAUTEUR_MM = 190.0
LARGEUR_VUE_MM = 250.0
LARGEUR_UTILE_MM = 228.0
FOCUS_SERVICE = 200
CHAMP_H_DEG = 66.6                      # 2*atan(250/(2*190))
MM_PAR_PX = LARGEUR_VUE_MM / 2048.0     # 0,122 mm/px

# PLAGE DE MISE AU POINT : CE MODULE EST UN MACRO. Mesure au metre par
# Quentin le 19 decembre, en reglant le focus depuis l'application Camera de
# Windows : net a 5,5 cm au maximum du reglage, 10 cm a 25 %, 12 cm a 12 %,
# 20 cm au minimum - et RIEN AU-DELA DE 20 CM.
#
# focus_absolute = 200 n'est donc pas la position la plus proche mais la
# plus LOINTAINE, et elle vaut 20 cm. C'est pourquoi un balayage trouve
# toujours 200 quand la camera est a 21 ou 25 cm : elle est deja au-dela de
# ce que l'optique atteint, et bute contre sa limite en faisant de son mieux.
#
# L'autofocus, lui, ne repond pas sous V4L2 : focus_automatic_continuous=1
# ne deplace jamais la valeur, verifie trois fois. On travaille donc en
# manuel, par balayage.
FOCUS_PAR_DISTANCE = {       # focus_absolute -> distance nette, en mm
    200: 200, 280: 120, 365: 100, 530: 60, 860: 55,
}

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


class Flux:
    """Lit la camera en continu et ne garde que la DERNIERE image.

    Sans cela, le tampon V4L2 se remplit. La camera produit 4,2 images par
    seconde en 2048 x 1536 ; la boucle d'affichage, segmentation comprise,
    en traite moins. Les images s'accumulent donc dans la file, et chacune
    affichee est plus vieille que la precedente jusqu'a saturer le tampon :
    cinq secondes mesurees entre le geste et son apparition a l'ecran.

    Le fil lit sans relache et jette ce que personne n'a pris. La file reste
    donc vide et la latence retombe a une image, plus le temps de
    traitement.

    `attendre` sert apres un changement de reglage, la ou l'on jetait des
    images avec `vider` : il faut des images NEUVES, et la derniere image
    connue date d'avant le changement.
    """

    def __init__(self, cap):
        self.cap = cap
        self.image = None
        self.numero = 0
        self.fin = False
        self.verrou = threading.Lock()
        self.fil = threading.Thread(target=self._boucle, daemon=True)
        self.fil.start()

    def _boucle(self):
        while not self.fin:
            ok, img = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            with self.verrou:
                self.image, self.numero = img, self.numero + 1

    def read(self):
        with self.verrou:
            if self.image is None:
                return False, None
            return True, self.image

    def derniere(self):
        """(numero, image). Le numero dit si l'image a deja ete traitee."""
        with self.verrou:
            return self.numero, self.image

    def attendre(self, n=8, delai=3.0):
        """Attend n images neuves. Rend la derniere."""
        with self.verrou:
            depart = self.numero
        t0 = time.time()
        while time.time() - t0 < delai:
            with self.verrou:
                if self.numero - depart >= n:
                    return True, self.image
            time.sleep(0.005)
        return self.read()

    def arreter(self):
        self.fin = True
        self.fil.join(timeout=1.0)

    def release(self):
        """Meme nom que VideoCapture, pour pouvoir remplacer l'un par
        l'autre sans toucher a l'appelant. Arrete le fil AVANT de liberer
        la camera, sinon il lirait un peripherique ferme."""
        self.arreter()
        self.cap.release()


def _tourner(source):
    """Laisse le flux avancer pendant qu'un automatisme de la camera
    travaille. Avec un Flux, le fil s'en charge deja : on dort plutot que
    de tourner a vide."""
    if hasattr(source, "attendre"):
        time.sleep(0.03)
    else:
        source.read()


def vider(source, n=8):
    """Jette n images. Marche avec un VideoCapture comme avec un Flux."""
    if hasattr(source, "attendre"):
        source.attendre(n)
        return
    for _ in range(n):
        source.read()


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


def balayer_focus(cap, device, pas=12, mini=None):
    """Parcourt focus_absolute et mesure la nettete, en RELISANT ce qu'on ecrit.

    Deux precautions, chacune payee une fois :

    - RELIRE LA VALEUR. Un balayage qui ne verifie pas que le pilote a
      accepte la consigne ne mesure rien : une courbe plate avec un seul
      point haut ressemble a un objectif qui n'a jamais bouge, et c'est
      exactement ce que c'etait en decembre.
    - MESURER AU CENTRE. Le plateau est quasi vide ; une nettete calculee
      sur toute l'image serait celle du papier. On ne regarde donc que le
      carre central, la ou la consigne demande de poser la piece.
    """
    lo, hi = bornes_controle(device, "focus_absolute") or (200, 860)
    if mini is not None:
        # La plage annoncee par le pilote n'est pas toujours celle que le
        # moteur accepte. Si la nettete monte encore a la borne, l'optimum
        # est peut-etre dessous : on essaie, et la relecture dira si la
        # valeur a ete prise ou ramenee a la borne.
        lo = int(mini)
    print("\n  balayage de la mise au point, %d a %d" % (lo, hi))
    print("  Pose une piece BIEN CONTRASTEE au centre et ne bouge plus.\n")
    print("  %8s %8s %10s" % ("demande", "obtenu", "nettete"))
    resultats, ecarts = [], 0
    for i in range(pas):
        f = lo + (hi - lo) * i // max(1, pas - 1)
        v4l2(device, focus_absolute=f)
        time.sleep(0.6)
        vider(cap, 8)
        ok, img = cap.read()
        if not ok:
            continue
        relu = lire_controle(device, "focus_absolute")
        if relu != f:
            ecarts += 1
        h, w = img.shape[:2]
        centre = img[h // 2 - h // 8:h // 2 + h // 8,
                     w // 2 - w // 8:w // 2 + w // 8]
        g = cv2.cvtColor(centre, cv2.COLOR_BGR2GRAY)
        n = float(cv2.Laplacian(g, cv2.CV_64F).var())
        # On retient la valeur RELUE, pas la demandee : annoncer "plus net a
        # focus = 0" alors que le pilote l'a ramenee a 200 serait un
        # mensonge, et la consigne reecrite plus bas serait fausse.
        resultats.append((relu if relu is not None else f, n))
        print("  %8d %8s %10.1f  %s"
              % (f, "ok" if relu == f else str(relu), n,
                 "#" * min(50, int(n / 2))))
    if not resultats:
        return None
    if ecarts:
        print("\n  ATTENTION : %d valeurs refusees par le pilote. L'objectif"
              " n'a pas bouge comme demande." % ecarts)
    meilleur = max(resultats, key=lambda x: x[1])
    pire = min(r[1] for r in resultats)
    print("\n  plus net a focus_absolute = %d (nettete %.1f, la plus floue"
          " %.1f)" % (meilleur[0], meilleur[1], pire))
    if meilleur[0] <= 210:
        print("  Optimum sur la butee basse, qui correspond a 20 cm : c'est")
        print("  la plus grande distance que ce module macro sait mettre au")
        print("  point. C'est NORMAL a 19-20 cm de hauteur, et sans")
        print("  consequence tant que l'image est nette - seule l'image en")
        print("  juge, pas la position du pic. Si elle est molle, en")
        print("  revanche, DESCENDS la camera : elle est trop loin.")
    if meilleur[1] < 3 * max(pire, 0.1):
        print("  COURBE TROP PLATE : la mise au point ne change presque rien.")
        print("  Soit l'objectif ne bouge pas, soit le flou vient d'ailleurs")
        print("  - verifie qu'il ne reste pas un film de protection dessus.")
    v4l2(device, focus_absolute=meilleur[0])
    vider(cap, 8)
    return meilleur[0]


# Image de depart du trieur en service. La cible et le partage entre pose et
# gain sont ceux que Quentin a retenus a la main le 27/12, sous une bonne
# lumiere : pose 3000 a 4050, gain 20 a 24, plateau a B 111-115, V 166-174,
# R 122-136, soit une luminance de 146 a 156.
PLATEAU_CIBLE = 150.0
PLATEAU_TOLERANCE = 5.0
POSE_CONFORT = 4000
DEPART = 1.31           # pose 4000, gain 20


def _cran(u, pose, gain):
    """Un seul curseur, du plus sombre au plus clair, pour pose et gain.

    0 a 1 : la pose monte jusqu'a POSE_CONFORT, gain nul. 1 a 2 : le gain
    prend le relais. 2 a 3 : la pose va jusqu'a sa butee, en dernier recours.
    La clarte ne faisant que croitre avec u, une recherche suffit.
    """
    p0, p1 = pose
    pc = max(p0, min(p1, POSE_CONFORT))
    g0, g1 = gain
    if u <= 1.0:
        return int(round(p0 * (pc / float(p0)) ** max(0.0, u))), g0
    if u <= 2.0:
        return pc, int(round(g0 + (g1 - g0) * (u - 1.0)))
    return int(round(pc * (p1 / float(pc)) ** min(1.0, u - 2.0))), g1


def exposer_plateau(cap, device, essais=10, bavard=True):
    """Regle pose et gain une fois, au lancement, puis n'y touche plus.

    `regler_exposition` visait un 99e centile de 235, juste pour l'ancien
    plateau blanc. Sur du vert, elle partait trop clair et finissait pose et
    gain au maximum : il fallait la corriger a la main a chaque lancement.
    Elle reste celle de la collecte, dont elle a fait les images.

    La mediane de l'image donne le plateau, meme si des pieces y trainent.
    """
    pose = bornes_controle(device, "exposure_time_absolute") or (100, 10000)
    gain = bornes_controle(device, "gain") or (0, 0)
    pose = (max(1, pose[0]), pose[1])
    v4l2(device, auto_exposure=1, brightness=0, backlight_compensation=0)

    bas, haut = None, None              # (u, luminance) encadrant la cible
    u, meilleur = DEPART, None
    for _ in range(essais):
        p, g = _cran(u, pose, gain)
        v4l2(device, exposure_time_absolute=p, gain=g)
        vider(cap, 4)
        ok, img = cap.read()
        if not ok:
            continue
        gris = cv2.cvtColor(img[::8, ::8], cv2.COLOR_BGR2GRAY)
        n = float(np.median(gris))
        if meilleur is None or abs(n - PLATEAU_CIBLE) < abs(meilleur[1]
                                                           - PLATEAU_CIBLE):
            meilleur = (u, n)
        if abs(n - PLATEAU_CIBLE) <= PLATEAU_TOLERANCE:
            break
        if n < PLATEAU_CIBLE:
            bas = (u, n)
            if u >= 3.0:
                break
        else:
            haut = (u, n)
            if u <= 0.0:
                break
        if bas and haut:
            # Entre les deux, sans jamais coller a un bord : une image
            # saturee fausse l'interpolation.
            f = (PLATEAU_CIBLE - bas[1]) / max(1.0, haut[1] - bas[1])
            u = bas[0] + (haut[0] - bas[0]) * min(0.8, max(0.2, f))
        else:
            u = min(3.0, u + 0.5) if bas else max(0.0, u - 0.5)

    if meilleur is None:
        print("exposition : aucune image recue")
        return
    u, n = meilleur
    p, g = _cran(u, pose, gain)
    v4l2(device, exposure_time_absolute=p, gain=g)
    vider(cap, 4)
    if bavard:
        print("exposition : pose %d, gain %d -> plateau a %.0f (vise %.0f)"
              % (p, g, n, PLATEAU_CIBLE))
        if n < PLATEAU_CIBLE * 0.85:
            print("  PAS ASSEZ DE LUMIERE, camera a fond : ajoute une lampe,")
            print("  puis relance. Sous ce niveau, des borniers etaient pris")
            print("  pour des LED.")
        elif n > PLATEAU_CIBLE * 1.15:
            print("  TROP DE LUMIERE : eloigne ou adoucis la lampe.")


def poser_focus(cap, device, focus=FOCUS_SERVICE, bavard=True):
    """Pose la mise au point de service, et dit celle qu'elle remplace.

    Ouvrir la camera remet ses controles a leur defaut, et le defaut du
    focus (550) est net a 6 cm : sans cette consigne, la nettete dependait
    de ce qu'un autre programme avait laisse.
    """
    avant = lire_controle(device, "focus_absolute")
    v4l2(device, focus_absolute=int(focus))
    if avant != focus:
        time.sleep(0.5)                 # le temps que la lentille arrive
        vider(cap, 4)
    if bavard:
        print("mise au point : %s (etait a %s)"
              % (lire_controle(device, "focus_absolute"), avant))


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
        _tourner(cap)
    v4l2(device, focus_automatic_continuous=0)
    vider(cap)
    return lire_controle(device, "focus_absolute")


def hautes_lumieres(img):
    """(99e centile, % de pixels satures) de la luminance."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)[::4, ::4]
    return float(np.percentile(g, 99)), 100.0 * float((g >= 250).mean())


def regler_exposition(cap, device, cible=235.0, essais=14, bavard=True,
                      pose_max=0):
    """Regle pose et gain pour que le blanc du plateau NE SOIT PAS ECRETE,
    puis fige les deux.

    POURQUOI PAS L'AUTOMATIQUE TOUT DU LONG. Le fond est photographie une
    seule fois et toutes les images lui sont comparees : si l'exposition
    bouge ensuite, tout le plateau devient "different" du fond et la
    segmentation voit des pieces partout. L'automatique est donc exclu en
    service - mais excellent pour TROUVER le reglage, puisque la camera
    ajuste pose et gain ensemble mieux qu'une dichotomie ecrite a la main.
    D'ou la meme methode que pour la mise au point : on laisse chercher, on
    relit ce qui a ete choisi, on fige.

    POURQUOI CE CRITERE. Sur un plateau blanc, la luminosite moyenne ne dit
    rien : c'est la saturation des hautes lumieres qui compte. Un plateau
    brule est un plateau sans texture, ou la segmentation ne distingue plus
    le fond d'une piece claire - sa limite connue - et rien ne rattrape ce
    qui a ete ecrete. On vise un 99e centile vers 235 : blanc franc, matiere
    gardee.

    LE GAIN D'ABORD. Il n'apporte que du bruit ; on le remet a zero avant
    toute chose, parce qu'une session precedente a pu le monter au maximum
    pour compenser l'obscurite, et aucune reduction de pose ne compense
    soixante-quatre crans de gain.
    """
    lo, hi = bornes_controle(device, "exposure_time_absolute") or (100, 10000)
    if pose_max:
        hi = max(lo, min(hi, int(pose_max)))
    g_lo, g_hi = bornes_controle(device, "gain") or (0, 0)

    # 1. partir propre : ni gain, ni correction de luminosite heritee
    v4l2(device, gain=g_lo, brightness=0, backlight_compensation=0)

    # 2. laisser la camera trouver l'ordre de grandeur, puis figer
    v4l2(device, auto_exposure=3)
    t0 = time.time()
    while time.time() - t0 < 2.5:
        _tourner(cap)
    e = lire_controle(device, "exposure_time_absolute") or max(lo, hi // 10)
    g = lire_controle(device, "gain")
    v4l2(device, auto_exposure=1, exposure_time_absolute=int(e))
    if g is not None:
        v4l2(device, gain=int(g))
    vider(cap, 8)
    if bavard:
        print("l'automatique propose : pose %d, gain %s" % (e, g))

    # 3. affiner sur le blanc, en rendant le gain avant de raccourcir la pose
    g = g if g is not None else g_lo
    p99, brules = 255.0, 100.0
    for _ in range(essais):
        vider(cap, 5)
        ok, img = cap.read()
        if not ok:
            continue
        p99, brules = hautes_lumieres(img)
        if abs(p99 - cible) <= 6:
            break
        if p99 > cible and g > g_lo:
            g = max(g_lo, g - max(2, (g_hi - g_lo) // 8))
            v4l2(device, gain=int(g))
            continue
        if brules > 1.0:
            # L'IMAGE SATURE, ET UNE IMAGE SATUREE NE DIT PAS DE COMBIEN.
            # Le 99e centile est bloque a 255 quelle que soit la
            # surexposition : le rapport des centiles vaut alors 235/255,
            # soit 8 % de descente par essai, et neuf essais ne font qu'un
            # facteur deux. C'est ce qui laissait l'image a 52 % de pixels
            # brules avec la lampe allumee, en s'arretant a une pose de 2301
            # alors que la butee basse est a 100. Tant qu'on sature, on
            # divise donc franchement, d'autant plus que la saturation est
            # etendue - c'est une recherche a tatons, pas une correction
            # proportionnelle.
            suivant = int(max(lo, round(e * (0.4 if brules > 15 else 0.7))))
        else:
            facteur = min(max(cible / max(p99, 1.0), 0.25), 4.0)
            suivant = int(min(max(round(e * facteur), lo), hi))
        if suivant == e:
            # Pose en butee HAUTE et toujours trop sombre : le gain prend le
            # relais plutot que de laisser l'image sous-exposee. Il ajoute du
            # bruit, mais une pose maximale coute bien pire - la cadence
            # s'effondre et la moindre vibration du support floute tout.
            if p99 < cible - 10 and e >= hi and g < g_hi:
                g = min(g_hi, g + max(2, (g_hi - g_lo) // 8))
                v4l2(device, gain=int(g))
                continue
            break
        e = suivant
        v4l2(device, exposure_time_absolute=int(e))

    if bavard:
        print("fige : pose %d (sur %d-%d), gain %d (sur %d-%d)"
              " -> 99e centile %.0f, %.1f %% de pixels brules"
              % (e, lo, hi, g, g_lo, g_hi, p99, brules))
        if p99 > cible + 10:
            print("  LE BLANC SATURE ENCORE au reglage le plus sombre.")
            print("  La camera est a bout : c'est l'eclairage du plateau qui")
            print("  est trop fort. Eloigne la lampe, oriente-la vers le")
            print("  plafond, ou intercale une feuille de papier calque.")
        elif p99 < cible - 15 and e >= hi:
            print("  IMAGE SOUS-EXPOSEE, POSE EN BUTEE HAUTE.")
            print("  Il manque de la lumiere sur le plateau. Une pose")
            print("  maximale n'est pas qu'un detail : la cadence s'effondre")
            print("  et la moindre vibration du support floute l'image -")
            print("  c'est la premiere cause a ecarter avant de soupconner")
            print("  l'optique. Remonte l'eclairage, en diffus.")
    return int(e), p99, brules
