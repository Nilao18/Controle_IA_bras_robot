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

# Chromaticite centre/bord sous laquelle la vignette est jugee sans piece.
# Mesures synthetiques : fantomes de 0,5 a 1,5, pieces de 109 a 154. Un
# seuil de 20 tombe au milieu d'un rapport de soixante-dix.
SEUIL_COULEUR = 20.0


def mesurer(chemin):
    """(uniformite, ecart de couleur centre/bord) de la vignette.

    DEUX CRITERES, parce qu'il y a deux sortes de fantomes et qu'aucun seul
    ne les attrape toutes.

    L'UNIFORMITE attrape le plateau nu : rien ne s'y passe, l'ecart-type
    vaut celui du tissu. Elle echoue sur une vignette d'OMBRE, qui contient
    du fond clair ET de l'ombre sombre - donc un ecart-type eleve, 25 au
    minimum sur les STAR-TEC quand le seuil est a 12.

    LA CHROMATICITE NORMALISEE attrape les deux. Une ombre est une
    ATTENUATION MULTIPLICATIVE : elle divise les trois canaux par le meme
    facteur, donc les rapports r = R/(R+G+B) et g = G/(R+G+B) restent ceux
    du plateau. Une piece, elle, a sa couleur propre - meme grise, elle
    differe du vert du tissu.

    La normalisation est indispensable et c'est ce que j'avais rate : en
    Lab, assombrir reduit AUSSI a et b, si bien qu'une ombre y paraissait
    aussi differente du fond qu'une piece. Mesure sur scene synthetique,
    valeurs x1000 : plateau nu 0,5, ombre 1,5, ombre tres dense 0,6, contre
    109 pour une piece claire, 124 pour une grise et 154 pour une sombre.
    Un rapport de soixante-dix entre le pire fantome et la piece la plus
    discrete.
    """
    img = cv2.imread(chemin)
    if img is None:
        return None
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h, w = g.shape
    f = img.astype(np.float32) + 1.0
    ch = f[..., :2] / f.sum(axis=2, keepdims=True)      # r, g normalises
    centre = ch[h // 3:2 * h // 3, w // 3:2 * w // 3].reshape(-1, 2)
    bord = np.concatenate([ch[:h // 8].reshape(-1, 2),
                           ch[-h // 8:].reshape(-1, 2),
                           ch[:, :w // 8].reshape(-1, 2),
                           ch[:, -w // 8:].reshape(-1, 2)])
    d = np.abs(np.median(centre, axis=0) - np.median(bord, axis=0))
    return float(g.std()), 1000.0 * float(d.sum())


def principal(a):
    d = os.path.join(RACINE, a.famille)
    if not os.path.isdir(d):
        raise SystemExit("pas de dossier %s" % d)
    noms = sorted(f for f in os.listdir(d) if f.endswith(".png"))
    brut = [(n, mesurer(os.path.join(d, n))) for n in noms]
    mesures = [(n, m) for n, m in brut if m is not None]
    # Triees par ecart-type CROISSANT : les fantômes certains en premier,
    # les cas douteux en dernier. La coupure se voit alors d'un coup d'oeil
    # sur la planche, au lieu de se deviner.
    # La chromaticite seule decide : elle attrape le plateau nu comme
    # l'ombre, la ou l'uniformite echouait sur la seconde. Celle-ci reste
    # affichee, pour information.
    suspectes = sorted(((n, c) for n, (_, c) in mesures
                        if c < a.seuil_couleur),
                       key=lambda t: t[1])
    valeurs = dict((n, m) for n, m in mesures)

    print("%s : %d vignettes, %d suspectes (chromaticite < %.0f)"
          % (a.famille, len(mesures), len(suspectes), a.seuil_couleur))
    if mesures:
        us = sorted(u for _, (u, _) in mesures)
        cs = sorted(c for _, (_, c) in mesures)
        print("  uniformite : min %5.1f  median %5.1f  max %5.1f"
              % (us[0], us[len(us) // 2], us[-1]))
        print("  chromaticite: min %5.1f  median %5.1f  max %5.1f"
              % (cs[0], cs[len(cs) // 2], cs[-1]))
    for n, _ in suspectes[:40]:
        u, c = valeurs[n]
        print("    %-28s chromaticite %5.1f  (uniformite %5.1f)" % (n, c, u))
    if len(suspectes) > 40:
        print("    ... et %d autres" % (len(suspectes) - 40))

    if a.planche and suspectes:
        cote, cols = 96, 12
        rangs = -(-len(suspectes) // cols)
        out = np.full((rangs * cote, cols * cote, 3), 30, np.uint8)
        for i, (n, _) in enumerate(suspectes):
            u, c = valeurs[n]
            img = cv2.resize(cv2.imread(os.path.join(d, n)), (cote, cote))
            r, k = divmod(i, cols)
            x, y = k * cote, r * cote
            out[y:y + cote, x:x + cote] = img
            # l'ecart-type sur chaque vignette : c'est lui qui dit ou poser
            # la coupure, et le lire sur l'image evite tout comptage
            cv2.rectangle(out, (x, y + cote - 16), (x + 52, y + cote),
                          (0, 0, 0), -1)
            cv2.putText(out, "%.0f" % c, (x + 2, y + cote - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
        os.makedirs(SORTIE, exist_ok=True)
        chemin = os.path.join(SORTIE, "%s_suspectes.jpg" % a.famille)
        cv2.imwrite(chemin, out, [cv2.IMWRITE_JPEG_QUALITY, 92])
        print("  planche des suspectes : %s" % chemin)

    if a.retirer:
        # Suppression DESIGNEE A LA MAIN. Les criteres automatiques ne
        # savent pas reconnaitre tout ce qui peut gater une vignette - un
        # trait de crayon du cadre trace sur le plateau, par exemple - et
        # l'oeil, lui, le voit tout de suite.
        voulus = sorted(set(int(v) for v in a.retirer.replace(",", " ").split()))
        poubelle = os.path.join(d, "_ecartees")
        os.makedirs(poubelle, exist_ok=True)
        faits = 0
        for r in voulus:
            if not 1 <= r <= len(noms):
                print("  numero %d hors de 1..%d, ignore" % (r, len(noms)))
                continue
            n = noms[r - 1]
            shutil.move(os.path.join(d, n), os.path.join(poubelle, n))
            print("  %3d  %s" % (r, n))
            faits += 1
        print("  %d vignettes deplacees dans %s" % (faits, poubelle))
        print("  ATTENTION : les numeros ont change pour les suivantes."
              " Refais une planche avant une autre suppression.")
        return 0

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
    p.add_argument("--seuil-couleur", type=float, default=SEUIL_COULEUR,
                   help="chromaticite centre/bord sous laquelle la vignette"
                        " est jugee sans piece (defaut %.0f)" % SEUIL_COULEUR)
    p.add_argument("--planche", action="store_true",
                   help="assembler une planche des suspectes, pour verifier")
    p.add_argument("--retirer", default=None,
                   help="numeros des vignettes a ecarter, separes par des"
                        " virgules, tels qu'affiches par"
                        " planche_vignettes --numeros")
    p.add_argument("--supprimer", action="store_true",
                   help="les deplacer dans un sous-dossier _ecartees")
    sys.exit(principal(p.parse_args()))
