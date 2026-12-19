#!/usr/bin/env python3
"""Planche-contact des vignettes collectees, pour juger de ce qu'on a.

Le masque et les cadres a l'ecran ne disent pas ce qui finira dans le jeu
d'entrainement : seules les DECOUPES comptent, et c'est sur elles qu'il
faut se prononcer avant de collecter vingt-huit familles de plus.

  python3 planche_vignettes.py self_blindee
  python3 planche_vignettes.py                  toutes les familles, un
                                                echantillon de chacune

Ecrit une image dans ~/planches/ ; la montrer, c'est juger la collecte.
"""

import argparse
import os
import random
import sys

import cv2
import numpy as np

RACINE = os.path.expanduser("~/dataset_trieur")
SORTIE = os.path.expanduser("~/planches")


def vignettes(dossier, n, melange=True):
    d = os.path.join(RACINE, dossier)
    if not os.path.isdir(d):
        return []
    noms = sorted(f for f in os.listdir(d) if f.endswith(".png"))
    if melange and len(noms) > n:
        # un echantillon pris au hasard dit la verite sur l'ensemble ;
        # les premieres images ne montreraient que la premiere pose
        noms = random.sample(noms, n)
    return [os.path.join(d, f) for f in noms[:n]]


def planche(chemins, cote, colonnes, titres=None, numeros=None):
    """Mosaique des vignettes, chacune ramenee a `cote` pixels.

    `numeros` inscrit le rang de chaque vignette DANS L'ORDRE DE COLLECTE,
    pour pouvoir en designer une a supprimer. Sans lui, une position sur la
    planche ne renvoie a aucun fichier : l'echantillon est tire au hasard.
    """
    if not chemins:
        return None
    rangs = -(-len(chemins) // colonnes)
    h_t = 22 if titres else 0
    out = np.full((rangs * (cote + h_t), colonnes * cote, 3), 30, np.uint8)
    for i, c in enumerate(chemins):
        img = cv2.imread(c)
        if img is None:
            continue
        img = cv2.resize(img, (cote, cote), interpolation=cv2.INTER_AREA)
        r, k = divmod(i, colonnes)
        y, x = r * (cote + h_t) + h_t, k * cote
        out[y:y + cote, x:x + cote] = img
        cv2.rectangle(out, (x, y), (x + cote - 1, y + cote - 1), (70, 70, 70), 1)
        if titres:
            cv2.putText(out, titres[i], (x + 4, y - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1)
        if numeros:
            cv2.rectangle(out, (x, y), (x + 30, y + 15), (0, 0, 0), -1)
            cv2.putText(out, str(numeros[i]), (x + 2, y + 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
    return out


def principal(a):
    os.makedirs(SORTIE, exist_ok=True)
    if a.famille:
        chemins = vignettes(a.famille, a.nombre, melange=not a.ordre)
        if not chemins:
            raise SystemExit("aucune vignette dans %s/%s"
                             % (RACINE, a.famille))
        rangs = None
        if a.numeros:
            tous = vignettes(a.famille, 10 ** 6, melange=False)
            index = dict((c, i + 1) for i, c in enumerate(tous))
            rangs = [index.get(c, 0) for c in chemins]
        img = planche(chemins, a.cote, a.colonnes, numeros=rangs)
        nom = os.path.join(SORTIE, "%s.jpg" % a.famille)
        print("%s : %d vignettes sur %d collectees"
              % (a.famille, len(chemins),
                 len(vignettes(a.famille, 10 ** 6, melange=False))))
    else:
        from trieur_familles import FAMILLES
        chemins, titres = [], []
        for f in FAMILLES:
            v = vignettes(f.dossier, a.par_famille)
            chemins += v
            titres += [f.court] * len(v)
        if not chemins:
            raise SystemExit("aucune vignette collectee")
        img = planche(chemins, a.cote, a.colonnes, titres)
        nom = os.path.join(SORTIE, "toutes.jpg")
        print("%d vignettes, %d familles entamees"
              % (len(chemins), len(set(titres))))
    cv2.imwrite(nom, img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    print("ecrit : %s  (%d x %d)" % (nom, img.shape[1], img.shape[0]))
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("famille", nargs="?", default=None,
                   help="dossier de la famille ; vide = toutes")
    p.add_argument("--nombre", type=int, default=48,
                   help="vignettes a montrer pour une famille (defaut 48)")
    p.add_argument("--par-famille", type=int, default=4,
                   help="vignettes par famille en vue d'ensemble (defaut 4)")
    p.add_argument("--cote", type=int, default=96, help="taille d'une case")
    p.add_argument("--colonnes", type=int, default=12)
    p.add_argument("--numeros", action="store_true",
                   help="inscrire le rang de chaque vignette, pour pouvoir"
                        " la designer a purger_vignettes --retirer")
    p.add_argument("--ordre", action="store_true",
                   help="garder l'ordre de collecte au lieu d'echantillonner")
    sys.exit(principal(p.parse_args()))
