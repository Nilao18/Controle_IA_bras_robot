#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Le modele est-il en cause, ou l'image qu'on lui donne ?

    python3 trieur_verif.py

Passe des vignettes DEJA ETIQUETEES, celles de la collecte restees sur la
carte, par exactement la meme chaine que le direct : meme ONNX, meme
preparation, meme ordre de familles. La bonne reponse est connue d'avance.

Deux issues, et elles n'appellent pas du tout le meme travail :

  - justesse elevee : la chaine d'inference est saine. Ce qui se degrade
    en direct vient alors de l'image produite maintenant par la camera,
    pas du code ni du reseau.

  - justesse effondree, ou une famille qui rafle tout : le defaut est dans
    la chaine elle-meme (preparation, ordre des familles, export), et il
    est inutile de chercher du cote de l'eclairage.

Le script affiche aussi vers QUOI vont les erreurs. Une classe qui attire
tout est un symptome tres different d'erreurs eparpillees.
"""

import argparse
import os
import random
import sys
from collections import Counter

import cv2
import numpy as np

from trieur_direct import Classifieur, libelle

RACINE = os.path.expanduser("~/dataset_trieur")


def elargir(img, fraction):
    """Ajoute une marge autour de la vignette, comme une boite trop grande.

    Un seuil de segmentation trop bas fait entrer l'ombre portee dans la
    boite : la piece occupe alors une part plus faible du cadre, et se
    retrouve decentree du cote de l'ombre. C'est exactement ce que cette
    fonction imite, pour mesurer ce que le reseau y perd.

    La marge est remplie avec la couleur mediane du bord, qui est celle du
    plateau -- comme le fait decouper() a la collecte.
    """
    if fraction <= 0:
        return img
    h, l = img.shape[:2]
    bord = np.concatenate([img[0, :, :], img[-1, :, :],
                           img[:, 0, :], img[:, -1, :]])
    fond = np.median(bord, axis=0)
    mh, ml = int(h * fraction), int(l * fraction)
    grande = np.full((h + 2 * mh, l + 2 * ml, 3), fond, dtype=img.dtype)
    # decentrage : l'ombre n'est jamais repartie des deux cotes
    dy = random.randint(0, 2 * mh) if mh else 0
    dx = random.randint(0, 2 * ml) if ml else 0
    grande[dy:dy + h, dx:dx + l] = img
    return grande


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--racine", default=RACINE)
    p.add_argument("--modele", default=os.path.expanduser("~/trieur.onnx"))
    p.add_argument("--config", default=os.path.expanduser("~/config_trieur.json"))
    p.add_argument("--par-famille", type=int, default=10)
    p.add_argument("--marge", type=float, default=0.0,
                   help=("elargit artificiellement chaque vignette de cette"
                         " fraction, pour simuler une boite trop grande"))
    args = p.parse_args()

    for chemin in (args.modele, args.config):
        if not os.path.isfile(chemin):
            print("Introuvable : %s" % chemin)
            return 1

    clf = Classifieur(args.modele, args.config)
    rng = random.Random(11)

    print()
    print("%d familles, %d vignettes par famille%s"
          % (len(clf.familles), args.par_famille,
             "" if args.marge <= 0
             else ", elargies de %.0f%%" % (100 * args.marge)))
    print()

    total, justes = 0, 0
    scores = []
    attirances = Counter()
    pires = []

    for famille in clf.familles:
        dossier = os.path.join(os.path.expanduser(args.racine), famille)
        if not os.path.isdir(dossier):
            print("  %-18s dossier absent" % famille)
            continue
        noms = [n for n in os.listdir(dossier) if n.lower().endswith(".png")]
        if not noms:
            continue
        choix = rng.sample(noms, min(args.par_famille, len(noms)))

        decoupes = []
        for n in choix:
            img = cv2.imread(os.path.join(dossier, n), cv2.IMREAD_COLOR)
            if img is not None:
                decoupes.append(elargir(img, args.marge))
        if not decoupes:
            continue

        probas = clf.classer(decoupes)
        bons = 0
        for proba in probas:
            i = int(np.argmax(proba))
            predit = clf.familles[i]
            score = float(proba[i])
            scores.append(score)
            if predit == famille:
                bons += 1
            else:
                attirances[predit] += 1
        total += len(probas)
        justes += bons
        taux = 100.0 * bons / len(probas)
        if taux < 100:
            pires.append((taux, famille, bons, len(probas)))
        print("  %-18s %5.0f%%  %2d/%-2d" % (libelle(famille), taux,
                                             bons, len(probas)))

    print()
    print("JUSTESSE GLOBALE : %.1f%%  (%d sur %d)"
          % (100.0 * justes / max(1, total), justes, total))
    if scores:
        s = sorted(scores)
        print("Confiance : mediane %.0f%%, 10e centile %.0f%%, mini %.0f%%"
              % (100 * s[len(s) // 2], 100 * s[len(s) // 10], 100 * s[0]))
    print()

    if attirances:
        print("LES ERREURS VONT VERS :")
        for nom, k in attirances.most_common(6):
            print("   %-18s %d fois" % (libelle(nom), k))
        tete, k = attirances.most_common(1)[0]
        part = 100.0 * k / max(1, sum(attirances.values()))
        print()
        if part > 50 and k > 5:
            print("   %s attire %.0f%% des erreurs. Une classe qui aspire"
                  % (libelle(tete), part))
            print("   tout n'est pas une confusion ordinaire : c'est la")
            print("   signature d'un defaut de chaine, pas d'eclairage.")
        else:
            print("   Les erreurs sont reparties : pas de classe aspirante.")
    else:
        print("AUCUNE ERREUR sur cet echantillon.")
    print()

    if total and 100.0 * justes / total > 90:
        print("=> La chaine d'inference est saine. Ce qui se degrade en")
        print("   direct vient de l'image que la camera produit maintenant,")
        print("   pas du code ni du reseau.")
    else:
        print("=> La chaine elle-meme est en cause. Inutile de chercher du")
        print("   cote de l'eclairage tant que ceci n'est pas repare.")
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
