#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Associe a chaque vignette sa taille reelle, et ecrit tailles.csv.

La decoupe normalise la taille : dans sa vignette, une MLCC de 6 mm et un
dissipateur de 40 mm occupent la meme place. L'information est pourtant la
plus discriminante du lot, et elle est recuperable : la boite englobante de
chaque piece est enregistree en pixels dans les JSON de _images/.

La correspondance vignette <-> piece tient a la facon dont collecte_trieur
nomme ses fichiers :

    _images/<horodatage>.json   contient pieces[], dans l'ordre
    <famille>/<horodatage>_<n>.png   est la decoupe de pieces[n]

Le meme enumerate() sert aux deux, donc l'indice du nom de fichier est
l'indice dans la liste. C'est cette egalite qui est exploitee ici.

Ce que la taille mesure, et ce qu'elle ne mesure pas : c'est l'empreinte
vue par la camera, pattes comprises et halo de segmentation compris, pas la
cote catalogue du boitier. Une LED 5 mm mesure 39 mm parce que ses pattes
sont dans la boite. C'est voulu : la meme mesure sera faite a l'inference,
donc elle est coherente. Elle n'est simplement pas une cote mecanique.

Sortie : <racine>/tailles.csv
    famille,fichier,grand_mm,petit_mm,aire_mm2

Usage :
    python3 trieur_tailles.py
"""

import argparse
import csv
import json
import os
import sys
from collections import defaultdict

RACINE = os.path.expanduser("~/dataset_trieur")

# Configuration figee : camera a 190 mm, champ visible 250 mm sur 2048 px.
MM_PAR_PX = 250.0 / 2048.0


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--racine", default=RACINE)
    p.add_argument("--sortie", default=None)
    args = p.parse_args()

    racine = os.path.expanduser(args.racine)
    sortie = args.sortie or os.path.join(racine, "tailles.csv")
    dossier_images = os.path.join(racine, "_images")

    if not os.path.isdir(dossier_images):
        print("Pas de dossier _images/ dans %s" % racine)
        return 1

    # Toutes les vignettes presentes sur le disque, par famille.
    presentes = defaultdict(set)
    for d in sorted(os.listdir(racine)):
        chemin = os.path.join(racine, d)
        if os.path.isdir(chemin) and not d.startswith("_"):
            presentes[d] = set(f for f in os.listdir(chemin)
                               if f.endswith(".png"))

    lignes = []
    appariees = defaultdict(int)
    disparues = 0          # piece dans le JSON, vignette supprimee depuis

    for fichier in sorted(os.listdir(dossier_images)):
        if not fichier.endswith(".json"):
            continue
        horodatage = fichier[:-5]
        try:
            with open(os.path.join(dossier_images, fichier)) as fj:
                d = json.load(fj)
        except (OSError, ValueError):
            continue

        famille = d.get("famille")
        if not famille:
            continue

        for n, piece in enumerate(d.get("pieces", [])):
            boite = piece.get("boite")
            if not boite or len(boite) != 4:
                continue
            nom = "%s_%d.png" % (horodatage, n)
            if nom not in presentes.get(famille, ()):
                disparues += 1
                continue
            l_mm = boite[2] * MM_PAR_PX
            h_mm = boite[3] * MM_PAR_PX
            aire = float(piece.get("aire", 0)) * MM_PAR_PX * MM_PAR_PX
            lignes.append((famille, "%s/%s" % (famille, nom),
                           round(max(l_mm, h_mm), 2),
                           round(min(l_mm, h_mm), 2),
                           round(aire, 2)))
            appariees[famille] += 1

    with open(sortie, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["famille", "fichier", "grand_mm", "petit_mm", "aire_mm2"])
        w.writerows(lignes)

    # ---- rapport -------------------------------------------------------
    total_present = sum(len(v) for v in presentes.values())
    print()
    print("tailles.csv ecrit : %s" % sortie)
    print("%d vignettes appariees sur %d presentes"
          % (len(lignes), total_present))
    if disparues:
        print("%d pieces decrites dans un JSON mais dont la vignette a ete"
              " supprimee (purge) : ignorees." % disparues)

    orphelines = []
    for famille, fichiers in sorted(presentes.items()):
        manque = len(fichiers) - appariees.get(famille, 0)
        if manque > 0:
            orphelines.append((famille, manque, len(fichiers)))

    if orphelines:
        print()
        print("VIGNETTES SANS TAILLE (pas de JSON retrouve) :")
        for famille, manque, total in orphelines:
            print("   %-16s %3d sur %3d" % (famille, manque, total))
        print()
        print("   Ces vignettes restent utilisables pour l'image, mais")
        print("   n'auront pas de taille. A l'entrainement elles recevront")
        print("   la mediane de leur famille.")
    else:
        print("Toutes les vignettes presentes ont une taille.")
    print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
