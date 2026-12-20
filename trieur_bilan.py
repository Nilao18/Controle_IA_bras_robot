#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Bilan du jeu de donnees collecte, avant entrainement.

Ne modifie rien. Ne fait que lire et compter.

Trois questions, trois reponses :

  1. Combien de vignettes par famille, et lesquelles sont incompletes ?
     L'equilibre des classes decide de la ponderation a l'entrainement.

  2. Quelle taille reelle fait chaque famille, en millimetres ?
     La decoupe normalise la taille : dans sa vignette, un dissipateur de
     15 mm et une MLCC de 4,5 mm occupent la meme place. L'information la
     plus discriminante qui soit est donc perdue par la decoupe seule.
     Elle est recuperable ici, depuis la boite enregistree dans les JSON
     de _images/, et sera rendue au classifieur.

  3. Quelle taille font les vignettes en pixels ?
     Decide de la definition d'entree du reseau : inutile d'entrer en
     224x224 si la mediane des vignettes est a 60 pixels, on n'y gagne
     que du flou d'agrandissement.

Usage :
    python3 trieur_bilan.py
    python3 trieur_bilan.py --racine ~/dataset_trieur
"""

import argparse
import json
import os
import struct
import sys
from collections import defaultdict

try:
    import trieur_familles as fam
except ImportError:
    fam = None

RACINE = os.path.expanduser("~/dataset_trieur")

# Echelle de la configuration figee : camera a 190 mm, champ 250 mm sur
# 2048 pixels. Voir trieur_camera.MM_PAR_PX.
MM_PAR_PX = 250.0 / 2048.0

OBJECTIF = 100          # vignettes visees par famille


def taille_png(chemin):
    """Largeur et hauteur d'un PNG, lues dans l'en-tete seule.

    Ouvrir 2900 images avec OpenCV pour n'en lire que les dimensions
    coute plusieurs minutes sur la carte. L'en-tete PNG donne la taille
    dans ses 24 premiers octets.
    """
    try:
        with open(chemin, "rb") as f:
            tete = f.read(24)
        if len(tete) < 24 or tete[:8] != b"\x89PNG\r\n\x1a\n":
            return None
        l, h = struct.unpack(">II", tete[16:24])
        return int(l), int(h)
    except OSError:
        return None


def mediane(valeurs):
    if not valeurs:
        return 0.0
    v = sorted(valeurs)
    n = len(v)
    return float(v[n // 2]) if n % 2 else (v[n // 2 - 1] + v[n // 2]) / 2.0


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--racine", default=RACINE)
    p.add_argument("--objectif", type=int, default=OBJECTIF)
    args = p.parse_args()

    racine = os.path.expanduser(args.racine)
    if not os.path.isdir(racine):
        print("Dossier introuvable : %s" % racine)
        return 1

    # ---- 1. vignettes par famille -------------------------------------
    dossiers = sorted(d for d in os.listdir(racine)
                      if os.path.isdir(os.path.join(racine, d))
                      and not d.startswith("_"))

    comptes = {}
    pixels = {}
    for d in dossiers:
        chemin = os.path.join(racine, d)
        vignettes = [f for f in os.listdir(chemin) if f.endswith(".png")]
        comptes[d] = len(vignettes)
        cotes = []
        for v in vignettes:
            t = taille_png(os.path.join(chemin, v))
            if t:
                cotes.append(max(t))
        pixels[d] = cotes

    # vignettes mises de cote par la purge
    ecartees = defaultdict(int)
    dec = os.path.join(racine, "_ecartees")
    if os.path.isdir(dec):
        for d in os.listdir(dec):
            sous = os.path.join(dec, d)
            if os.path.isdir(sous):
                ecartees[d] = len([f for f in os.listdir(sous)
                                   if f.endswith(".png")])

    # ---- 2. taille reelle, depuis les JSON de _images/ -----------------
    grands = defaultdict(list)     # grand cote, en mm
    petits = defaultdict(list)     # petit cote, en mm
    prises = defaultdict(int)
    dossier_images = os.path.join(racine, "_images")
    manquant = not os.path.isdir(dossier_images)
    if not manquant:
        for f in sorted(os.listdir(dossier_images)):
            if not f.endswith(".json"):
                continue
            try:
                with open(os.path.join(dossier_images, f)) as fj:
                    d = json.load(fj)
            except (OSError, ValueError):
                continue
            famille = d.get("famille")
            if not famille:
                continue
            prises[famille] += 1
            for piece in d.get("pieces", []):
                boite = piece.get("boite")
                if not boite or len(boite) != 4:
                    continue
                l, h = boite[2] * MM_PAR_PX, boite[3] * MM_PAR_PX
                grands[famille].append(max(l, h))
                petits[famille].append(min(l, h))

    # ---- affichage ----------------------------------------------------
    courts = {}
    if fam is not None:
        for f in fam.FAMILLES:
            courts[f.dossier] = f.court

    total = sum(comptes.values())
    print()
    print("JEU DE DONNEES : %s" % racine)
    print("%d vignettes, %d familles, %d prises de vue"
          % (total, len(dossiers), sum(prises.values())))
    print()

    entete = ("famille", "vign.", "ecart.", "prises",
              "grand cote", "petit cote", "px median")
    print("%-16s %6s %6s %6s %11s %11s %9s" % entete)
    print("-" * 72)

    incompletes = []
    sans_json = []
    for d in dossiers:
        n = comptes[d]
        if n < args.objectif:
            incompletes.append((d, n))
        g = mediane(grands.get(d, []))
        pt = mediane(petits.get(d, []))
        if not grands.get(d):
            sans_json.append(d)
        px = mediane(pixels.get(d, []))
        marque = " <" if n < args.objectif else ""
        print("%-16s %6d %6d %6d %8.1f mm %8.1f mm %7.0f%s"
              % (courts.get(d, d)[:16], n, ecartees.get(d, 0), prises.get(d, 0),
                 g, pt, px, marque))

    print("-" * 72)
    print()

    # ---- ce qu'il reste a faire ---------------------------------------
    if incompletes:
        print("FAMILLES SOUS L'OBJECTIF DE %d :" % args.objectif)
        for d, n in sorted(incompletes, key=lambda x: x[1]):
            print("   %-16s %3d vignettes, il en manque %d"
                  % (courts.get(d, d), n, args.objectif - n))
        print()

    if manquant:
        print("ATTENTION : pas de dossier _images/, aucune taille reelle")
        print("            disponible. Le descripteur de taille ne pourra")
        print("            pas etre calcule.")
        print()
    elif sans_json:
        print("SANS TAILLE REELLE (pas de JSON retrouve) : %s"
              % ", ".join(courts.get(d, d) for d in sans_json))
        print()

    # ---- la taille separe-t-elle les familles ? -----------------------
    mesurees = [(courts.get(d, d), mediane(grands[d]))
                for d in dossiers if grands.get(d)]
    if mesurees:
        mesurees.sort(key=lambda x: x[1])
        print("FAMILLES PAR TAILLE CROISSANTE (grand cote median) :")
        for nom, g in mesurees:
            barre = "#" * max(1, int(g * 1.5))
            print("   %8.1f mm  %-16s %s" % (g, nom, barre))
        print()
        etendue = mesurees[-1][1] / max(0.1, mesurees[0][1])
        print("   de %.1f mm a %.1f mm, soit un facteur %.1f."
              % (mesurees[0][1], mesurees[-1][1], etendue))
        print("   C'est cette information que la decoupe detruit et qu'il")
        print("   faut rendre au classifieur.")
        print()

    # ---- definition d'entree ------------------------------------------
    tous_px = [c for d in dossiers for c in pixels.get(d, [])]
    if tous_px:
        tous_px.sort()
        n = len(tous_px)
        print("TAILLE DES VIGNETTES EN PIXELS (grand cote) :")
        print("   mini %d   10%% %d   median %d   90%% %d   maxi %d"
              % (tous_px[0], tous_px[n // 10], tous_px[n // 2],
                 tous_px[9 * n // 10], tous_px[-1]))
        print()

    return 0


if __name__ == "__main__":
    sys.exit(main())
