#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Lecture du nom imprime sur une carte Wurth.

    sudo apt install -y tesseract-ocr
    python3 -m pip install pytesseract

Trois etapes, et chacune rend la suivante plus facile :

  1. REDRESSER. On connait le rectangle oriente de la carte, donc ses
     quatre coins : une transformation de perspective la remet droite et a
     l'echelle, quelle que soit sa pose sur le plateau. Tesseract lit mal
     un texte incline de plus de quelques degres ; apres redressement il
     n'y en a plus.

  2. ISOLER LE TEXTE PAR SA COULEUR. Le nom est imprime en rouge Wurth sur
     fond blanc. Un masque de teinte le separe donc du reste bien mieux
     qu'un seuil de luminance, qui garderait aussi les photos de
     composants, le bandeau gris et les ombres.

  3. VALIDER CONTRE UNE LISTE. Les noms possibles sont connus et peu
     nombreux. On ne montre pas ce que Tesseract renvoie, mais le nom du
     catalogue le plus proche -- et rien du tout si rien n'est assez
     proche. Sans cela, un "WE-CSCP" finirait affiche devant un client.

L'orientation n'est pas devinee : la carte est lue a l'endroit puis a
l'envers, et c'est la lecture qui ressemble le plus a un nom connu qui
gagne. Deux essais coutent moins cher qu'une heuristique fragile.
"""

import os
import re
import unicodedata

import cv2
import numpy as np

try:
    import pytesseract
    DISPONIBLE = True
except ImportError:
    DISPONIBLE = False

# Carte redressee : 80 x 120 mm rendus en 800 x 1200 px, soit 254 points
# par pouce. Tesseract travaille bien autour de cette valeur.
LARGEUR = 800
HAUTEUR = 1200

# Le nom occupe une bande horizontale sous le bandeau et le logo. Prise
# large : la position varie d'une serie a l'autre, et un nom long tient sur
# deux lignes.
BANDE = (0.10, 0.48)

FICHIER_NOMS = os.path.expanduser("~/cartes_wurth.txt")

# Motif d'un nom de serie Wurth : une ou deux majuscules apres le W, un
# tiret, puis des groupes alphanumeriques separes par des tirets.
MOTIF = re.compile(r"W[A-Z]{1,4}-[A-Z0-9]{2,}(?:-[A-Za-z0-9]{1,6})*")


def coins(piece):
    """Les quatre coins du rectangle oriente, en pixels de l'image pleine."""
    dims = getattr(piece, "dims", None)
    centre = getattr(piece, "centre", None)
    if not dims or not centre:
        return None
    return cv2.boxPoints((centre, dims, float(piece.angle)))


def redresser(img, piece):
    """La carte, remise droite et en portrait."""
    pts = coins(piece)
    if pts is None:
        return None
    # boxPoints rend deja les quatre coins dans l'ordre du tour : il suffit
    # de choisir par ou commencer, sans les retrier.
    #
    # Les retrier par somme et difference de coordonnees -- la methode
    # habituelle -- degenere a 45 degres, ou les quatre sommes deviennent
    # presque egales : deux coins se retrouvent alors designes comme le
    # meme, la transformation s'ecrase et l'image sort vide.
    depart = int(np.argmin(pts.sum(axis=1)))
    source = np.roll(pts, -depart, axis=0).astype(np.float32)

    # Sens du tour. La cible est [0,0], [L,0], [L,H], [0,H], dont l'aire
    # signee vaut +2LH : la source doit donc tourner dans le MEME sens,
    # c'est-a-dire avoir elle aussi une aire signee positive. Sinon
    # getPerspectiveTransform fabrique un miroir, et le texte se lit a
    # l'envers -- "WR-DC" ressort en "H908-AW".
    aire = 0.0
    for i in range(4):
        x1, y1 = source[i]
        x2, y2 = source[(i + 1) % 4]
        aire += x1 * y2 - x2 * y1
    if aire < 0:
        source = np.roll(source[::-1], 1, axis=0)

    # Portrait : si le premier cote est plus long que le second, la carte
    # est couchee ; on decale d'un cran pour la remettre debout.
    cote1 = np.linalg.norm(source[1] - source[0])
    cote2 = np.linalg.norm(source[3] - source[0])
    if cote1 > cote2:
        source = np.roll(source, -1, axis=0)
    source = np.ascontiguousarray(source, np.float32)

    cible = np.array([[0, 0], [LARGEUR - 1, 0],
                      [LARGEUR - 1, HAUTEUR - 1], [0, HAUTEUR - 1]], np.float32)
    M = cv2.getPerspectiveTransform(source, cible)
    return cv2.warpPerspective(img, M, (LARGEUR, HAUTEUR))


def texte_en_noir(bande):
    """Le texte rouge devient noir sur blanc ; tout le reste blanchit."""
    hsv = cv2.cvtColor(bande, cv2.COLOR_BGR2HSV)
    t, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    rouge = (((t <= 14) | (t >= 166)) & (s >= 70) & (v >= 50))
    sortie = np.full(rouge.shape, 255, np.uint8)
    sortie[rouge] = 0
    # Un caractere imprime a des bords nets mais l'impression laisse des
    # trous : une fermeture de 2 px les comble sans souder les lettres.
    noyau = cv2.getStructuringElement(cv2.MORPH_RECT, (2, 2))
    return cv2.morphologyEx(sortie, cv2.MORPH_CLOSE, noyau)


def nettoyer(brut):
    """Texte OCR -> candidats plausibles pour un nom de serie."""
    texte = unicodedata.normalize("NFKD", brut)
    texte = texte.replace("\u2014", "-").replace("\u2013", "-")
    texte = re.sub(r"[^A-Za-z0-9\-\n ]", " ", texte)
    candidats = []

    def ajouter(bout):
        bout = bout.strip(" -")
        if 3 <= len(bout) <= 40 and bout not in candidats:
            candidats.append(bout)

    for ligne in texte.split("\n"):
        mots = ligne.upper().split()
        if not mots:
            continue

        # On ne cherche plus un motif : trop de noms y echappent. "MLCC"
        # n'a ni W initial ni tiret, "WR-COM USB2A" porte un espace au
        # milieu, "WR-CIRCM12" finit par des chiffres. Un motif assez large
        # pour les accepter tous laisserait passer n'importe quel bruit.
        #
        # On propose donc des decoupages plausibles, et c'est la
        # comparaison au catalogue qui tranche : elle sait deja rejeter ce
        # qui ne ressemble a rien.
        ajouter(" ".join(mots))                   # la ligne entiere
        ajouter("".join(mots))                    # sans les espaces, que
                                                  # Tesseract insere a tort
        for n in (1, 2, 3):                       # groupes de mots voisins
            for i in range(len(mots) - n + 1):
                ajouter(" ".join(mots[i:i + n]))

        # Le logo WE est rouge lui aussi : le masque le retient et ses
        # lettres se collent au nom ("WWE-MPSB" pour WE-MPSB). On propose
        # les versions amputees a gauche du premier mot.
        for debut in (1, 2):
            if len(mots[0]) > debut + 2:
                ajouter(mots[0][debut:])
                if len(mots) > 1:
                    ajouter(" ".join([mots[0][debut:]] + mots[1:]))

    return candidats


def distance(a, b):
    """Levenshtein, sans dependance."""
    if a == b:
        return 0
    if not a or not b:
        return max(len(a), len(b))
    prec = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        cour = [i]
        for j, cb in enumerate(b, 1):
            cour.append(min(prec[j] + 1, cour[j - 1] + 1,
                            prec[j - 1] + (ca != cb)))
        prec = cour
    return prec[-1]


def charger_noms(chemin=FICHIER_NOMS):
    """Les noms connus : le fichier s'il existe, sinon les series du jeu."""
    noms = []
    if os.path.isfile(chemin):
        with open(chemin, encoding="utf-8") as f:
            noms = [l.strip() for l in f if l.strip()
                    and not l.startswith("#")]
    if not noms:
        try:
            import trieur_familles as fam
            noms = sorted({f.serie for f in fam.FAMILLES})
        except ImportError:
            noms = []
    return noms


def plus_proche(candidat, noms, tolerance=0.30):
    """Le nom connu le plus proche, ou None si aucun ne l'est assez.

    La tolerance est relative a la longueur : deux caracteres faux sur
    "WE-MCI" ne pesent pas comme deux sur "WE-CMB-NiZn".
    """
    if not noms:
        return None, 0.0
    cible = candidat.upper()
    meilleur, score = None, -1.0
    for nom in noms:
        d = distance(cible, nom.upper())
        s = 1.0 - d / max(len(cible), len(nom))
        if s > score:
            meilleur, score = nom, s
    return (meilleur, score) if score >= 1.0 - tolerance else (None, score)


def lire(img, piece, noms=None):
    """(nom_valide, texte_lu, score). Tout peut valoir None ou "".

    nom_valide n'est rempli que si la lecture correspond a un nom connu.
    texte_lu est rendu dans tous les cas, pour comprendre les echecs.
    """
    if not DISPONIBLE:
        return None, "", 0.0
    droite = redresser(img, piece)
    if droite is None:
        return None, "", 0.0
    if noms is None:
        noms = charger_noms()

    h0, h1 = int(HAUTEUR * BANDE[0]), int(HAUTEUR * BANDE[1])
    meilleur = (None, "", -1.0)

    # Pas de tessedit_char_whitelist : avec le moteur LSTM de Tesseract 5,
    # cette option degrade la reconnaissance et peut ne plus rien rendre du
    # tout. Elle a fait passer un "WE-MPSB" parfaitement lu a "nom
    # illisible". Le filtrage se fait de toute facon plus loin, par le
    # motif et la comparaison au catalogue.
    for demi_tour in (False, True):
        vue = cv2.rotate(droite, cv2.ROTATE_180) if demi_tour else droite
        bande = texte_en_noir(vue[h0:h1, :])
        # psm 6 suppose un bloc de texte homogene, psm 11 cherche du texte
        # epars. Le second ne sert qu'en secours : il coute une passe de
        # plus, et le premier suffit presque toujours.
        for psm in ("--psm 6", "--psm 11"):
            try:
                brut = pytesseract.image_to_string(bande, config=psm)
            except Exception:
                return None, "", 0.0
            trouve = False
            for candidat in nettoyer(brut):
                nom, score = plus_proche(candidat, noms)
                trouve = True
                if score > meilleur[2]:
                    meilleur = (nom, candidat, score)
            if trouve:
                break

    return meilleur
