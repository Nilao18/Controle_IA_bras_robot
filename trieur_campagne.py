#!/usr/bin/env python3
"""Deroule de la collecte, famille par famille : quoi poser, et comment.

POURQUOI UNE SEQUENCE GUIDEE, ET POURQUOI CELLE-CI

La collecte des 29 familles represente environ deux heures de manipulation.
Elle ne doit pas etre refaite parce qu'une consigne aura ete comprise de
travers : chaque etape dit donc exactement quoi faire, et une etape
impossible se passe sans casser la suite.

Le contenu de la sequence suit une regle simple : ON NE PHOTOGRAPHIE QUE CE
QUE L'AUGMENTATION DE DONNEES NE SAIT PAS FABRIQUER.

En vue zenithale, faire tourner une piece sur le plateau produit exactement
une rotation de l'image. Une rotation logicielle la reproduit a l'identique,
gratuitement, en autant d'exemplaires qu'on veut - d'autant que `decouper`
sort une vignette carree completee en blanc, donc une rotation n'y laisse
aucun coin vide. Photographier quinze angles a la main serait donc deux
heures perdues pour un resultat que trois lignes de code donnent mieux.

Ce que l'augmentation ne sait PAS fabriquer, et qu'il faut donc capturer :

- LES FACES. Une piece sur le dos, sur le flanc ou debout montre une
  geometrie differente. C'est de la trois dimensions, aucune transformation
  d'image ne l'invente.
- L'ENDROIT DANS LE CHAMP. L'eclairage n'est pas uniforme et l'objectif ne
  voit pas un bord comme il voit le centre : l'ombre portee tourne avec la
  lampe, pas avec la piece, et la perspective change. Une vignette prise au
  bord gauche n'est pas une vignette du centre deplacee.
- LE DESORDRE REEL. Une piece jetee tombe dans des positions qu'on ne pense
  pas a reproduire, et c'est ainsi qu'elle arrivera sur le plateau en
  service.

D'ou la sequence : quatre poses de face au centre, quatre positions sur les
bords, puis des lancers jusqu'a l'objectif.

POSER LES TROIS PIECES A LA FOIS

La segmentation decoupe chaque piece separement, donc une capture avec les
trois pieces de la famille donne trois vignettes. L'objectif de cent
vignettes se tient en une trentaine de captures au lieu de cent.
"""

from collections import namedtuple

# Vignettes visees par famille. Cent est un ordre de grandeur confortable
# pour un reglage fin de MobileNet ; l'augmentation fera le reste.
OBJECTIF = 100

# `cle`     : identifiant court, pour les journaux
# `consigne`: ce que Quentin doit faire, a la lettre
# `detail`  : la precision qui evite le malentendu
# `passable`: vrai si la pose peut etre impossible pour certaines pieces
Etape = namedtuple("Etape", "cle consigne detail passable")

GUIDEES = (
    Etape("plat_dessus",
          "Les 3 pieces A PLAT au CENTRE, face MARQUEE vers le haut",
          "Ecarte-les d'au moins 2 cm les unes des autres et des bords.",
          False),
    Etape("plat_dessous",
          "RETOURNE les 3 pieces : face du DESSOUS vers le haut",
          "Meme endroit, toujours ecartees. C'est la face que la camera"
          " verra une fois sur deux en service.",
          False),
    Etape("flanc",
          "COUCHE les 3 pieces SUR LE FLANC",
          "Si elles ne tiennent pas sur le flanc, clique sur PASSER.",
          True),
    Etape("debout",
          "Mets les 3 pieces DEBOUT",
          "Sur leurs pattes pour les traversants, sur la tranche pour les"
          " boitiers. Si c'est impossible, clique sur PASSER.",
          True),
    Etape("bord_gauche",
          "Les 3 pieces pres du BORD GAUCHE du plateau",
          "A plat, orientees comme tu veux. L'ombre et la perspective y"
          " different du centre : c'est tout l'interet de cette pose.",
          False),
    Etape("bord_droit",
          "Les 3 pieces pres du BORD DROIT du plateau",
          "A plat, orientees comme tu veux.",
          False),
    Etape("bord_haut",
          "Les 3 pieces pres du BORD DU HAUT du plateau",
          "A plat, orientees comme tu veux.",
          False),
    Etape("bord_bas",
          "Les 3 pieces pres du BORD DU BAS du plateau",
          "A plat, orientees comme tu veux.",
          False),
)

LANCER = Etape(
    "lancer",
    "RAMASSE les pieces et JETTE-LES sur le plateau",
    "Comme des des. Ecarte seulement celles qui se touchent ou qui se"
    " chevauchent, sans corriger leur orientation.",
    False)


def etape(n_guidees_faites, vignettes):
    """L'etape a montrer, d'apres ce qui est deja fait pour cette famille.

    Les etapes guidees d'abord, dans l'ordre, puis des lancers jusqu'a
    l'objectif. Une etape passee compte comme faite : la sequence avance,
    elle ne bloque jamais sur une pose impossible.
    """
    if n_guidees_faites < len(GUIDEES):
        return GUIDEES[n_guidees_faites], n_guidees_faites + 1, len(GUIDEES)
    return LANCER, None, None


def avancement(vignettes):
    """Fraction de l'objectif atteinte, bornee a 1."""
    return min(1.0, vignettes / float(OBJECTIF)) if OBJECTIF else 1.0
