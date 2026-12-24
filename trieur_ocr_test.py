#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Diagnostic de la lecture des cartes : ou la chaine casse-t-elle ?

    python3 trieur_ocr_test.py

Sauvegarde chaque etape dans ~/ocr_test/ et imprime ce que Tesseract
renvoie vraiment. "Nom illisible" peut venir de trois endroits tres
differents, et on ne peut pas les distinguer depuis l'affichage :

  - Tesseract absent, et la lecture ne se fait pas du tout ;
  - la carte mal redressee, et le texte n'est pas dans la bande lue ;
  - le masque rouge qui ne retient pas les lettres.

Les images ecrites permettent de trancher d'un coup d'oeil.
"""

import argparse
import os
import sys
import time

import cv2
import numpy as np

import trieur_ocr as ocr
import trieur_segmentation as seg
from trieur_camera import (Flux, ouvrir, poser_focus, regler_exposition,
                           trouver_device)

SORTIE = os.path.expanduser("~/ocr_test")
DEFINITION = (2048, 1536)


def etat_tesseract():
    print("=" * 60)
    if not ocr.DISPONIBLE:
        print("pytesseract N'EST PAS INSTALLE.")
        print("   sudo apt install -y tesseract-ocr")
        print("   python3 -m pip install pytesseract")
        return False
    try:
        import pytesseract
        print("pytesseract present, moteur version %s"
              % pytesseract.get_tesseract_version())
        return True
    except Exception as e:
        print("pytesseract importe mais le moteur ne repond pas : %s" % e)
        print("   le paquet systeme manque : sudo apt install -y tesseract-ocr")
        return False


def analyser(img, piece, dossier, rang=1):
    """Ecrit les etapes et rend ce que chaque orientation a donne."""
    droite = ocr.redresser(img, piece)
    if droite is None:
        print("Redressement impossible : pas de rectangle oriente.")
        return
    prefixe = "c%d_" % rang
    cv2.imwrite(os.path.join(dossier, prefixe + "1_carte_redressee.png"),
                droite)
    print("ecrit %s1_carte_redressee.png  (%d x %d)"
          % (prefixe, droite.shape[1], droite.shape[0]))

    h0 = int(ocr.HAUTEUR * ocr.BANDE[0])
    h1 = int(ocr.HAUTEUR * ocr.BANDE[1])

    for i, demi in enumerate((False, True)):
        vue = cv2.rotate(droite, cv2.ROTATE_180) if demi else droite
        sens = "180" if demi else "000"
        bande_couleur = vue[h0:h1, :]
        bande = ocr.texte_en_noir(bande_couleur)
        cv2.imwrite(os.path.join(dossier, prefixe + "2_bande_%s.png" % sens),
                    bande_couleur)
        cv2.imwrite(os.path.join(dossier, prefixe + "3_masque_%s.png" % sens),
                    bande)
        part = 100.0 * float(np.mean(bande < 128))
        print()
        print("--- orientation %s degres ---" % sens)
        print("  pixels retenus par le masque rouge : %.2f %%" % part)
        if part < 0.2:
            print("  ATTENTION : quasiment rien. Le texte n'est pas dans la")
            print("  bande lue, ou sa couleur sort du filtre rouge.")

        if not ocr.DISPONIBLE:
            continue
        import pytesseract
        for nom_cfg, cfg in (("psm 6", "--psm 6"),
                             ("psm 7", "--psm 7"),
                             ("psm 11", "--psm 11")):
            try:
                brut = pytesseract.image_to_string(bande, config=cfg)
            except Exception as e:
                print("  %s : erreur %s" % (nom_cfg, e))
                continue
            propre = " / ".join(l.strip() for l in brut.splitlines()
                                if l.strip())
            print("  %-7s texte brut : %s" % (nom_cfg, propre or "(rien)"))
            cands = ocr.nettoyer(brut)
            if cands:
                noms = ocr.charger_noms()
                for c in cands:
                    nom, score = ocr.plus_proche(c, noms)
                    print("          candidat %-16s -> %-14s %.2f"
                          % (c, nom or "(rejete)", score))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--image", default=None,
                   help="analyser un fichier au lieu de la camera")
    p.add_argument("--device", type=int, default=-1)
    p.add_argument("--lum", type=int, default=None)
    p.add_argument("--coul", type=int, default=None)
    args = p.parse_args()

    os.makedirs(SORTIE, exist_ok=True)
    etat_tesseract()
    print("Noms connus : %d" % len(ocr.charger_noms()))
    print("Bande lue : de %.0f %% a %.0f %% de la hauteur"
          % (100 * ocr.BANDE[0], 100 * ocr.BANDE[1]))
    print("=" * 60)

    if args.image:
        img = cv2.imread(args.image, cv2.IMREAD_COLOR)
        if img is None:
            print("Image illisible : %s" % args.image)
            return 1
        fond = None
    else:
        device = args.device if args.device >= 0 else trouver_device()
        cap, _ = ouvrir(device, *DEFINITION)
        poser_focus(cap, device)
        regler_exposition(cap, device)
        flux = Flux(cap)
        flux.attendre(8)
        print()
        print("DEGAGE LE PLATEAU. Fond pris dans 5 secondes.")
        time.sleep(5)
        ok, vide = flux.attendre(5)
        if not ok:
            print("Pas d'image.")
            return 1
        fond = seg.preparer_fond(vide)
        if args.lum:
            seg.SEUIL_L = args.lum
        if args.coul:
            seg.SEUIL_AB = args.coul
        print("POSE LA CARTE. Capture dans 8 secondes.")
        time.sleep(8)
        ok, img = flux.attendre(5)
        flux.arreter()
        flux.release()
        if not ok:
            print("Pas d'image.")
            return 1

    cv2.imwrite(os.path.join(SORTIE, "0_plateau.png"), img)

    if fond is None:
        print("Sans fond de reference, la segmentation ne peut pas tourner.")
        print("Relance sans --image pour le diagnostic complet.")
        return 0

    trouvees = seg.pieces(img, fond)
    cartes = [q for q in trouvees if q.motif.startswith("trop grosse")]
    print()
    print("%d forme(s) trouvee(s), dont %d assez grande(s) pour une carte"
          % (len(trouvees), len(cartes)))
    if not cartes:
        print("Aucune carte detectee. Seuils lum %d coul %d."
              % (seg.SEUIL_L, seg.SEUIL_AB))
        return 0

    mm = seg.MM_PAR_PX
    cartes.sort(key=lambda c: c.boite[0])          # de gauche a droite
    for rang, q in enumerate(cartes, 1):
        dims = getattr(q, "dims", None)
        print()
        print("#" * 60)
        print("CARTE %d sur %d" % (rang, len(cartes)), end="")
        if dims:
            print(" : %.0f x %.0f mm, angle %.0f degres, centre x=%d"
                  % (min(dims) * mm, max(dims) * mm, q.angle, q.boite[0]))
        else:
            print()
        analyser(img, q, SORTIE, rang)

    print()
    print("Images dans %s, prefixees c1_, c2_ ... de gauche a droite" % SORTIE)
    print("Les plus parlantes : *_1_carte_redressee.png et *_3_masque_000.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
