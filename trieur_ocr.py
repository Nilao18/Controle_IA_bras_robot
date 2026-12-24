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

def _a_cote(nom):
    """Le fichier dans HOME, sinon a cote du script.

    Sans ce repli, un catalogue introuvable ne provoque aucune erreur :
    la liste des noms est simplement vide et PLUS AUCUNE carte n'est
    reconnue. Un echec muet est le pire des cas ici.
    """
    maison = os.path.expanduser(os.path.join("~", nom))
    if os.path.isfile(maison):
        return maison
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), nom)


FICHIER_NOMS = _a_cote("cartes_wurth.txt")
FICHIER_SERIES = _a_cote("series_wurth.csv")

# Marge minimale entre le meilleur candidat et le suivant pour oser
# nommer une serie. Mesure du 23/12 sur les 486 series : 468 couples ne
# different que d'UN caractere, et sans marge 10,1 % des lectures
# abimees sont appariees a la mauvaise serie avec aplomb. A 0,08 ce
# taux tombe a 2,6 %, les cas limites basculant vers "famille + doute".
# Au-dela, on perd des bonnes lectures sans gagner en surete.
MARGE_MINI = 0.08

# Score au-dela duquel une lecture est tenue pour franche : on
# n'essaie plus l'autre orientation, ce qui epargne un appel a
# Tesseract, soit la moitie du cout de lecture d'une carte.
CERTITUDE = 0.95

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

        # Les cartes impriment souvent un suffixe que le catalogue n'a
        # pas : "WS-DESV-SMD" pour la serie WS-DESV, lue parfaitement
        # mais rejetee a 0,64 parce que la distance est rapportee a la
        # longueur du plus long. On propose donc les prefixes coupes aux
        # tirets. Sans risque : aucune des 486 series n'est le prefixe
        # d'une autre suivi d'un tiret.
        for bout in list(candidats):
            morceaux = bout.split("-")
            for k in range(len(morceaux) - 1, 1, -1):
                ajouter("-".join(morceaux[:k]))

        # Le logo WE est rouge lui aussi : le masque le retient et ses
        # lettres se collent au nom ("WWE-MPSB" pour WE-MPSB). On propose
        # les versions amputees a gauche du premier mot.
        for debut in (1, 2):
            if len(mots[0]) > debut + 2:
                ajouter(mots[0][debut:])
                if len(mots) > 1:
                    ajouter(" ".join([mots[0][debut:]] + mots[1:]))

    return candidats


def distance(a, b, maxi=None):
    """Levenshtein, sans dependance.

    `maxi` fait abandonner des que toute la ligne courante depasse ce
    seuil : la valeur rendue est alors seulement >= maxi, ce qui suffit
    pour ecarter un nom. Sans cela, comparer un candidat aux 493 noms
    coute 56 ms, et la boucle du trieur se traine.
    """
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
        if maxi is not None and min(cour) > maxi:
            return maxi + 1
        prec = cour
    return prec[-1]


def charger_catalogue(chemin=FICHIER_SERIES):
    """{serie: description} depuis series_wurth.csv."""
    cat = {}
    if os.path.isfile(chemin):
        import csv
        with open(chemin, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                s = (r.get("serie") or "").strip()
                if s:
                    cat[s] = (r.get("description") or "").strip()
    return cat


def charger_alias(chemin=FICHIER_NOMS):
    """{nom imprime: serie} pour les cartes dont l'etiquette differe.

    Les lignes sans "=" sont ignorees : ce sont des noms identiques a
    leur serie, gardes pour memoire.
    """
    alias = {}
    if not os.path.isfile(chemin):
        return alias
    with open(chemin, encoding="utf-8") as f:
        for ligne in f:
            ligne = ligne.split("#")[0].strip()
            if "=" not in ligne:
                continue
            gauche, droite = ligne.split("=", 1)
            if gauche.strip() and droite.strip():
                alias[gauche.strip()] = droite.strip()
    return alias


def charger_noms(chemin=FICHIER_NOMS):
    """Tout ce qui peut etre apparie : les series et les noms imprimes.

    Le catalogue des 486 series est la reference ; les alias ne portent
    que les ecarts. En l'absence de catalogue, on retombe sur les series
    du jeu de donnees pour que le trieur reste utilisable.
    """
    noms = sorted(charger_catalogue())
    noms += [a for a in charger_alias(chemin) if a not in noms]
    if not noms:
        try:
            import trieur_familles as fam
            noms = sorted({f.serie for f in fam.FAMILLES})
        except ImportError:
            noms = []
    return noms


def famille_de(a, b):
    """Le plus long prefixe commun a deux series.

    Pas de taxonomie ecrite a la main : quand WPME-FISM, WPME-FIRM et
    WPME-FIMM se disputent une lecture, "WPME-FI" sort tout seul et
    designe bien ce qu'elles ont en commun.
    """
    i = 0
    while i < min(len(a), len(b)) and a[i] == b[i]:
        i += 1
    return a[:i].rstrip("-")


def plus_proche(candidat, noms, tolerance=0.30):
    """(nom, score) : le nom connu le plus proche, ou None.

    Conserve pour les appelants existants. `plus_proches` rend en plus
    le second candidat, qui est ce qui permet de douter.
    """
    nom, score, _, _ = plus_proches(candidat, noms, tolerance)
    return nom, score


def _trigrammes(s):
    s = "  " + s.upper() + "  "
    return {s[i:i + 3] for i in range(len(s) - 2)}


def _index(noms):
    """Trigramme -> noms qui le contiennent, construit une fois par liste.

    Comparer chaque candidat aux 493 noms coutait 56 ms par passe OCR,
    et la boucle du trieur s'en trouvait figee. Deux noms assez proches
    pour etre confondus partagent forcement des bouts de texte : il
    suffit donc de ne comparer qu'a ceux qui en partagent au moins un.
    """
    cle = id(noms)
    if getattr(_index, "cle", None) != cle:
        table = {}
        for nom in noms:
            for g in _trigrammes(nom):
                table.setdefault(g, []).append(nom)
        _index.cle, _index.table = cle, table
    return _index.table


def plus_proches(candidat, noms, tolerance=0.30):
    """(nom, score, second, ecart) pour un candidat issu de l'OCR.

    La tolerance est relative a la longueur : deux caracteres faux sur
    "WE-MCI" ne pesent pas comme deux sur "WE-CMB-NiZn". `ecart` est la
    distance au deuxieme meilleur : c'est lui, et non le score, qui dit
    si la lecture designe UNE serie ou hesite entre plusieurs.
    """
    if not noms:
        return None, 0.0, None, 0.0
    cible = candidat.upper()
    table = _index(noms)
    proches = set()
    for g in _trigrammes(cible):
        proches.update(table.get(g, ()))
    if not proches:
        return None, 0.0, None, 0.0
    scores = []
    for nom in proches:
        n = len(nom)
        long_max = max(len(cible), n)
        # Un ecart de longueur suffit a condamner un nom : la distance
        # d'edition ne peut pas etre inferieure a cet ecart. On evite
        # ainsi la quasi-totalite des calculs.
        plafond = int(tolerance * long_max) + 1
        if abs(len(cible) - n) > plafond:
            continue
        d = distance(cible, nom.upper(), plafond)
        if d > plafond:
            continue
        scores.append((1.0 - d / long_max, nom))
    if not scores:
        return None, 0.0, None, 0.0
    scores.sort(key=lambda x: (-x[0], x[1]))
    (s1, n1) = scores[0]
    (s2, n2) = scores[1] if len(scores) > 1 else (0.0, None)
    if s1 < 1.0 - tolerance:
        return None, s1, None, 0.0
    return n1, s1, n2, s1 - s2


def lire(img, piece, noms=None, alias=None):
    """(serie, texte_lu, score, famille). Tout peut valoir None ou "".

    `serie` n'est remplie que si la lecture designe UNE serie sans
    ambiguite. Quand deux series se disputent la lecture a moins de
    MARGE_MINI, `serie` reste None et `famille` porte ce qu'elles ont en
    commun : mieux vaut annoncer "WPME-FI, famille incertaine" que
    choisir au hasard entre quatre modules.

    `texte_lu` est rendu dans tous les cas, pour comprendre les echecs.
    """
    if not DISPONIBLE:
        return None, "", 0.0, None
    droite = redresser(img, piece)
    if droite is None:
        return None, "", 0.0, None
    if noms is None:
        noms = charger_noms()
    if alias is None:
        alias = charger_alias()

    h0, h1 = int(HAUTEUR * BANDE[0]), int(HAUTEUR * BANDE[1])
    meilleur = (None, "", -1.0, None)

    # Pas de tessedit_char_whitelist : avec le moteur LSTM de Tesseract 5,
    # cette option degrade la reconnaissance et peut ne plus rien rendre du
    # tout. Elle a fait passer un "WE-MPSB" parfaitement lu a "nom
    # illisible". Le filtrage se fait de toute facon plus loin, par le
    # motif et la comparaison au catalogue.
    # Tesseract coute ~113 ms par appel. L'essai a l'endroit puis a
    # l'envers en faisait systematiquement deux, meme quand le premier
    # avait rendu un nom certain : une carte lue a coup sur ne gagne
    # rien a etre relue tete en bas. On s'arrete des que la lecture est
    # franche, et on ne retourne l'image que si elle ne l'est pas.
    for demi_tour in (False, True):
        if demi_tour and meilleur[0] and meilleur[2] >= CERTITUDE:
            break
        vue = cv2.rotate(droite, cv2.ROTATE_180) if demi_tour else droite
        bande = texte_en_noir(vue[h0:h1, :])
        # psm 6 suppose un bloc de texte homogene, psm 11 cherche du texte
        # epars. Le second ne sert qu'en secours : il coute une passe de
        # plus, et le premier suffit presque toujours.
        for psm in ("--psm 6", "--psm 11"):
            try:
                brut = pytesseract.image_to_string(bande, config=psm)
            except Exception:
                return None, "", 0.0, None
            trouve = False
            for candidat in nettoyer(brut):
                nom, score, second, ecart = plus_proches(candidat, noms)
                trouve = True
                if score > meilleur[2]:
                    serie = alias.get(nom, nom) if nom else None
                    famille = None
                    if nom and second:
                        rival = alias.get(second, second)
                        # Deux etiquettes de la MEME serie ne sont pas une
                        # hesitation : "WE-FDSM" et "MagI3C-FDSM" designent
                        # tous deux WPME-FDSM.
                        if rival != serie and ecart < MARGE_MINI:
                            famille = famille_de(serie, rival) or None
                            serie = None
                    meilleur = (serie, candidat, score, famille)
            if trouve:
                break

    return meilleur
