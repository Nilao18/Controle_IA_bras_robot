"""Trouver les pieces sur le plateau blanc, sans IA.

Principe : on photographie une fois le plateau VIDE (le fond), puis chaque
image est comparee a ce fond. Ce qui differe est une piece. C'est plus sur
qu'un seuil de blancheur : l'eclairage n'est jamais uniforme sur un A4, et
un bord de plateau sombre ou la table autour ne bougent pas, donc
disparaissent dans la difference.

Deux ecarts sont mesures en Lab, avec des seuils differents :
  - luminance : seuil haut, parce que l'ombre portee d'une piece assombrit
    le fond sans le colorer ;
  - couleur (a, b) : seuil bas, parce qu'une piece coloree sur fond blanc se
    voit d'abord la.
Les seuils sont des points de depart, a regler sur le vrai plateau.

L'exposition automatique peut changer entre la photo du fond et l'image
courante : on compense en ramenant la luminance mediane de l'image a celle
du fond (le blanc domine l'image, sa mediane est celle du fond).

Le calcul se fait a demi-definition ; les decoupes sont prises dans l'image
pleine.
"""

from collections import namedtuple

import cv2
import numpy as np

Piece = namedtuple("Piece", "boite carre aire angle valide motif dims centre")
# dims   : (largeur, hauteur) du rectangle ORIENTE, pixels de l'image
#          pleine, dans l'ordre que lui donne minAreaRect -- cet ordre va
#          de pair avec angle. La boite englobante droite surestime toute
#          piece posee de travers : un rectangle de 80 x 120 incline de 12
#          degres y entre en 104 x 134. Pour juger d'une dimension reelle,
#          c'est dims qu'il faut lire, jamais boite.
# centre : centre du rectangle oriente, pixels de l'image pleine. Avec
#          dims et angle, il permet de reconstruire ce rectangle.
# boite  : (x, y, l, h) englobant, pixels de l'image pleine
# carre  : (x, y, cote) decoupe carree centree sur la piece, marge comprise
# aire   : pixels de l'image pleine
# angle  : orientation du rectangle minimal, degres
# valide : False si la piece ne doit pas servir (trop petite, trop grosse,
#          coupee par le bord) ; motif dit pourquoi

ECHELLE = 0.5            # calcul a demi-definition

# SEUIL DE LUMINANCE, ET L'OMBRE PORTEE. L'ombre franchit le seuil de
# luminance sans franchir celui de couleur, donc elle entre dans le masque
# et agrandit le cadre de decoupe. Comme elle tourne avec la lampe selon
# l'endroit du plateau, la piece occupe alors une fraction VARIABLE de la
# vignette - ce qui gene le plus un classifieur.
#
# J'AI CRU POUVOIR LA SEPARER PAR L'AMPLITUDE, en supposant qu'une ombre
# reduit la luminance d'une fraction la ou un corps noir l'effondre. Mesure
# du 19 decembre : a un seuil de 160, le dessus d'une self WE-PD disparait
# du masque alors que son ombre y reste. L'OMBRE EST DONC PLUS SOMBRE QUE
# LA PIECE, et aucun seuil ne separera jamais deux choses dans cet ordre.
# C'est le propre d'une source ponctuelle et directe : l'ombre portee n'est
# eclairee que par la lumiere ambiante.
#
# Le remede est l'eclairage, pas le code : une source ETENDUE (lampe
# dirigee vers un mur ou un plafond clair, papier calque devant la lampe,
# deux sources opposees, ou un anneau autour de l'objectif) ne porte pas
# d'ombre dure. Le seuil bas redevient alors le bon reglage.
#
# Les boutons SEUIL - et SEUIL + de l'outil de collecte restent utiles pour
# l'ajuster a l'eclairage une fois celui-ci diffus.
SEUIL_L = 32
# SEUIL DE COULEUR. C'est par lui que passe l'ombre, le plus souvent, et
# non par la luminance : une ombre portee n'est eclairee que par la lumiere
# ambiante, dont la temperature de couleur differe de celle de la lampe.
# Elle est donc TEINTEE par rapport au fond - nettement chaude sur le
# montage du 19 decembre - et franchit ce seuil quoi qu'on fasse de
# l'autre. Cela explique l'observation qui m'avait egare : a un seuil de
# luminance de 160, le dessus d'une self disparaissait tandis que son ombre
# restait. Les deux etaient retenus par des tests differents.
SEUIL_AB = 14            # ecart de couleur |da| + |db|
# AIRE MINIMALE D'UNE PIECE, EN MILLIMETRES CARRES et non en pixels.
#
# Elle valait 60 px, estimes a l'epoque ou l'on pensait qu'une MLCC 1812
# ferait 140 px. Dans la configuration mesuree le 19 decembre - 0,122 mm par
# pixel - une MLCC en fait 966, et 60 px ne representent plus que 0,89 mm2,
# soit un carre de moins d'un millimetre de cote. Le moindre grain d'ombre
# etait donc accepte comme une piece, et aucun reglage de seuil ne pouvait
# y faire quoi que ce soit : ce n'est pas un probleme de contraste mais de
# taille.
#
# Exprimee en mm2, la valeur ne depend plus de la hauteur de la camera ni
# de la definition : elle dit ce qu'elle veut dire, et suit toute seule un
# changement de montage. 6 mm2 valent 42 % d'une MLCC 1812, la plus petite
# piece de la demonstration - de quoi rejeter les grains d'ombre sans
# risquer de perdre une piece vue de profil.
# Taille du noyau de fermeture, en pixels de l'image reduite. 3 = le
# comportement d'origine, qui rebouche les trous sans rien recoller. Au-dela,
# les fragments d'une meme piece se rejoignent : indispensable pour une piece
# dont le corps ne se detache pas du plateau et dont seules les pattes sont
# vues. Voir le commentaire dans masque().
FERMETURE = 3

AIRE_MIN_MM2 = 6.0
MM_PAR_PX = 250.0 / 2048.0      # mesure a la regle, camera a 190 mm
AIRE_MIN = AIRE_MIN_MM2 / (MM_PAR_PX ** 2)      # px de l'image pleine


def regler_echelle(mm_par_px):
    """Recalcule l'aire minimale pour une autre hauteur de camera."""
    global MM_PAR_PX, AIRE_MIN
    MM_PAR_PX = float(mm_par_px)
    AIRE_MIN = AIRE_MIN_MM2 / (MM_PAR_PX ** 2)
    return AIRE_MIN
AIRE_MAX_FRACTION = 0.08  # au-dela, c'est une main ou plusieurs pieces collees
MARGE = 0.25             # marge de la decoupe, en fraction du cote
BORD = 4                 # px : piece touchant le bord de l'image = coupee


def lab_reduit(img):
    petit = cv2.resize(img, None, fx=ECHELLE, fy=ECHELLE, interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(petit, cv2.COLOR_BGR2LAB)


def preparer_fond(img_fond):
    """Ce qu'on garde du plateau vide : son Lab reduit, lisse contre le bruit."""
    return cv2.GaussianBlur(lab_reduit(img_fond), (5, 5), 0)


def mediane(canal):
    """int(np.median(canal)) pour un canal 8 bits, par histogramme.

    Meme valeur, dix fois plus vite : numpy trie partiellement 786 000
    pixels la ou il n'y a que 256 niveaux a compter. Les six medianes par
    image faisaient a elles seules plus des trois quarts de la segmentation.
    """
    cumul = np.cumsum(cv2.calcHist([canal], [0], None, [256], [0, 256])
                      .ravel().astype(np.int64))
    n = int(cumul[-1])
    bas = int(np.searchsorted(cumul, (n - 1) // 2 + 1))
    haut = int(np.searchsorted(cumul, n // 2 + 1))
    return (bas + haut) // 2


def ecarts(img, fond):
    """(ecart de luminance, ecart de couleur) par rapport au fond.

    Sorti de `masque` pour pouvoir MESURER ces ecarts sur un plateau vide :
    c'est ainsi qu'on pose les seuils sur le bruit reel plutot que sur une
    valeur devinee.
    """
    lab = cv2.GaussianBlur(lab_reduit(img), (5, 5), 0)
    # compensation d'exposition et de balance des blancs automatiques : chaque
    # canal ramene a la mediane du fond
    e = []
    for i in range(3):
        c, cf = cv2.extractChannel(lab, i), cv2.extractChannel(fond, i)
        decalage = mediane(cf) - mediane(c)
        e.append(np.abs(c.astype(np.int16) + decalage - cf.astype(np.int16)))
    return e[0], e[1] + e[2]


def masque(img, fond):
    """Masque binaire des pieces, a demi-definition."""
    dL, dab = ecarts(img, fond)
    m = ((dL > SEUIL_L) | (dab > SEUIL_AB)).astype(np.uint8) * 255
    noyau = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, noyau)              # poussieres
    # FERMETURE. Elle rebouche les trous, et surtout elle RECOLLE les
    # fragments d'une meme piece. Une LED verte translucide sur plateau
    # vert ne differe du fond ni en teinte ni en luminance : seules ses
    # pattes metalliques ressortent, et la piece se retrouve eclatee en
    # deux ou trois morceaux distants d'une trentaine de pixels.
    #
    # MESURE, parce qu'une fermeture comble un ecart NETTEMENT PLUS PETIT
    # que son noyau - elle dilate puis erode, et l'erosion redetruit un pont
    # trop mince. Sur un ecart de 12 px a cette echelle : 15 ne recolle
    # rien, 21 recolle. Et avec un noyau de 25, deux pieces distinctes ne
    # fusionnent qu'en dessous de 12 mm d'ecart - bien moins que les 2 cm
    # demandes a la pose.
    #
    # Elle arrondit cependant les contours et avale un peu d'ombre, d'ou un
    # defaut prudent et un reglage par famille.
    if FERMETURE > 3:
        gros = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                         (FERMETURE, FERMETURE))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, gros)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, noyau, iterations=2)  # trous
    return m


def pieces(img, fond):
    """Liste des pieces trouvees, triees de gauche a droite puis de haut en bas."""
    H, W = img.shape[:2]
    m = masque(img, fond)
    contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    k = 1.0 / ECHELLE
    aire_max = AIRE_MAX_FRACTION * W * H
    trouvees = []
    for c in contours:
        aire = cv2.contourArea(c) * k * k
        if aire < AIRE_MIN / 2:          # bruit : pas meme affiche
            continue
        x, y, l, h = cv2.boundingRect(c)
        x, y, l, h = int(x * k), int(y * k), int(l * k), int(h * k)
        (rcx, rcy), (rl, rh), angle = cv2.minAreaRect(c)
        # NON trie : l'ordre (largeur, hauteur) va de pair avec l'angle.
        # Les intervertir reviendrait a tourner le rectangle d'un quart de
        # tour. Trier au moment de comparer des longueurs, pas ici.
        dims = (float(rl) * k, float(rh) * k)
        centre = (float(rcx) * k, float(rcy) * k)
        cote = int(max(l, h) * (1 + 2 * MARGE)) + 8
        cx, cy = x + l // 2, y + h // 2
        carre = (cx - cote // 2, cy - cote // 2, cote)
        if aire < AIRE_MIN:
            valide, motif = False, "trop petite"
        elif aire > aire_max:
            valide, motif = False, "trop grosse (main ? pieces collees ?)"
        elif x <= BORD or y <= BORD or x + l >= W - BORD or y + h >= H - BORD:
            valide, motif = False, "coupee par le bord"
        else:
            valide, motif = True, ""
        trouvees.append(Piece((x, y, l, h), carre, int(aire), float(angle),
                              valide, motif, dims, centre))
    trouvees.sort(key=lambda p: (p.boite[1] // 100, p.boite[0]))
    return trouvees


def decouper(img, piece):
    """Decoupe carree de la piece, completee par la COULEUR DU PLATEAU si
    elle deborde du cadre.

    Le remplissage etait blanc, ce qui ne se voyait pas tant que le plateau
    l'etait aussi. Sur un plateau vert il laisse une bande blanche franche
    dans les vignettes des pieces posees pres d'un bord - quatre a cinq sur
    cinquante au releve du 19 decembre. Un classifieur apprend tres
    volontiers ce genre d'artefact, surtout s'il ne se produit que dans
    certaines familles : la bande deviendrait un indice d'appartenance.

    La couleur de remplissage est prise sur l'image elle-meme, a sa
    mediane : le plateau domine largement, donc sa mediane est sa couleur.
    Le raccord devient invisible, et il suit automatiquement un changement
    de plateau ou d'eclairage.
    """
    H, W = img.shape[:2]
    x, y, cote = piece.carre
    fond = np.median(img.reshape(-1, 3)[::97], axis=0).astype(np.uint8)
    sortie = np.full((cote, cote, 3), fond, np.uint8)
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(W, x + cote), min(H, y + cote)
    if x1 > x0 and y1 > y0:
        sortie[y0 - y:y1 - y, x0 - x:x1 - x] = img[y0:y1, x0:x1]
    return sortie
