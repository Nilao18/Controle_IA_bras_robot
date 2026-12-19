#!/usr/bin/env python3
"""Reperer et retirer les vignettes FANTOMES d'une famille collectee.

Une vignette fantome ne montre que le plateau : elle vient d'une ombre ou
d'un pli accepte comme piece. Elle est bien pire qu'une vignette absente,
parce qu'elle apprend au modele que le plateau nu EST cette famille.

Comment on les reconnait sans les regarder une par une : une vignette de
plateau nu est UNIFORME. Son ecart-type est celui du tissu, quelques
unites, alors qu'une piece - claire sur fond vert, sombre sur fond clair -
en fait plusieurs dizaines. Le critere ne depend ni de la couleur du
plateau ni de l'eclairage, seulement du fait qu'il ne s'y passe rien.

  python3 purger_vignettes.py mlcc              liste les suspectes
  python3 purger_vignettes.py mlcc --planche    les montre, pour verifier
  python3 purger_vignettes.py mlcc --supprimer  les retire

TOUJOURS regarder la planche avant de supprimer : le seuil se trompe sur
une piece tres peu contrastee, et une suppression ne se defait pas.
"""

import argparse
import os
import shutil
import sys

import cv2
import numpy as np

RACINE = os.path.expanduser("~/dataset_trieur")
SORTIE = os.path.expanduser("~/planches")

# Ecart-type en dessous duquel une vignette est jugee vide. Mesure sur
# scene synthetique : tissu nu 2,7, tissu avec un pli 8,5, MLCC claire
# 24,4, MPSB sombre 31,3. La marge entre 8,5 et 24 est confortable.
#
# MAIS une piece de la couleur du plateau donne 2,7 elle aussi : le critere
# ne la distingue pas d'un fantome. C'est le cas annonce pour le SPACER sur
# fond clair. D'ou la planche, a regarder AVANT toute suppression, et le
# fait que ce script deplace au lieu d'effacer.
SEUIL_ECART = 12.0


def mesurer(chemin):
    img = cv2.imread(chemin)
    if img is None:
        return None
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    return float(g.std())


def principal(a):
    d = os.path.join(RACINE, a.famille)
    if not os.path.isdir(d):
        raise SystemExit("pas de dossier %s" % d)
    noms = sorted(f for f in os.listdir(d) if f.endswith(".png"))
    mesures = [(n, mesurer(os.path.join(d, n))) for n in noms]
    mesures = [(n, v) for n, v in mesures if v is not None]
    # Triees par ecart-type CROISSANT : les fantômes certains en premier,
    # les cas douteux en dernier. La coupure se voit alors d'un coup d'oeil
    # sur la planche, au lieu de se deviner.
    suspectes = sorted(((n, v) for n, v in mesures if v < a.seuil),
                       key=lambda t: t[1])

    print("%s : %d vignettes, %d suspectes (ecart-type < %.1f)"
          % (a.famille, len(mesures), len(suspectes), a.seuil))
    if mesures:
        vals = sorted(v for _, v in mesures)
        print("  ecart-type : min %.1f, median %.1f, max %.1f"
              % (vals[0], vals[len(vals) // 2], vals[-1]))
    for n, v in suspectes[:40]:
        print("    %-28s %.1f" % (n, v))
    if len(suspectes) > 40:
        print("    ... et %d autres" % (len(suspectes) - 40))

    if a.planche and suspectes:
        cote, cols = 96, 12
        rangs = -(-len(suspectes) // cols)
        out = np.full((rangs * cote, cols * cote, 3), 30, np.uint8)
        for i, (n, v) in enumerate(suspectes):
            img = cv2.resize(cv2.imread(os.path.join(d, n)), (cote, cote))
            r, k = divmod(i, cols)
            x, y = k * cote, r * cote
            out[y:y + cote, x:x + cote] = img
            # l'ecart-type sur chaque vignette : c'est lui qui dit ou poser
            # la coupure, et le lire sur l'image evite tout comptage
            cv2.rectangle(out, (x, y + cote - 16), (x + 34, y + cote),
                          (0, 0, 0), -1)
            cv2.putText(out, "%.1f" % v, (x + 2, y + cote - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
        os.makedirs(SORTIE, exist_ok=True)
        chemin = os.path.join(SORTIE, "%s_suspectes.jpg" % a.famille)
        cv2.imwrite(chemin, out, [cv2.IMWRITE_JPEG_QUALITY, 92])
        print("  planche des suspectes : %s" % chemin)

    if a.supprimer and suspectes:
        # Deplacees et non effacees : si le seuil s'est trompe sur une piece
        # peu contrastee, rien n'est perdu et le dossier se vide a la main.
        poubelle = os.path.join(d, "_ecartees")
        os.makedirs(poubelle, exist_ok=True)
        for n, _ in suspectes:
            shutil.move(os.path.join(d, n), os.path.join(poubelle, n))
        print("  %d vignettes deplacees dans %s" % (len(suspectes), poubelle))
        print("  Elles ne sont pas effacees : verifie, puis supprime le"
              " dossier toi-meme.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("famille", help="dossier de la famille, ex. mlcc")
    p.add_argument("--seuil", type=float, default=SEUIL_ECART,
                   help="ecart-type sous lequel la vignette est jugee vide"
                        " (defaut %.0f)" % SEUIL_ECART)
    p.add_argument("--planche", action="store_true",
                   help="assembler une planche des suspectes, pour verifier")
    p.add_argument("--supprimer", action="store_true",
                   help="les deplacer dans un sous-dossier _ecartees")
    sys.exit(principal(p.parse_args()))
