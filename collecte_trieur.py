#!/usr/bin/env python3
"""Collecte des images d'entrainement du trieur (demo B), plein ecran HDMI.

Mode d'emploi, sans clavier :
  1. Plateau VIDE sous la camera : clic sur FOND. A refaire si l'eclairage
     ou la camera bougent.
  2. Choisir une famille dans la grille, poser ses pieces sur le plateau,
     ecartees les unes des autres.
  3. Clic sur CAPTURER : chaque piece encadree en VERT devient une image de
     cette famille. Les cadres ROUGES sont ignores (motif affiche).
  4. Retourner, deplacer, faire pivoter les pieces, recapturer. Viser
     plusieurs dizaines de captures par famille, sous des angles varies.
  ANNULER efface la derniere capture. MASQUE montre ce que la segmentation
  voit, pour regler l'eclairage.

Touches, si un clavier est branche : espace capturer, F fond, M masque,
U annuler, Q / Echap fermer.

Rangement, dans ~/dataset_trieur :
  <famille>/<horodatage>_<n>.png      decoupes, une par piece
  _images/<horodatage>.jpg et .json   image entiere et position des pieces,
                                      pour pouvoir redecouper plus tard
  _fond/<horodatage>.jpg              chaque fond pris
Erreurs dans ~/collecte_trieur.log.
"""

import json
import os
import subprocess
import sys
import time
import traceback

import cv2
import numpy as np

from capture_definitions import ouvrir
from mise_au_point import ORIENTATIONS, lire_orientation, taille_ecran, texte
from trieur_familles import FAMILLES
import trieur_segmentation as seg

DEFINITION = (1280, 720)
FENETRE = "collecte trieur"
RACINE = os.path.expanduser("~/dataset_trieur")
JOURNAL = os.path.expanduser("~/collecte_trieur.log")
VERT, ROUGE, BLANC = (0, 220, 0), (0, 0, 255), (255, 255, 255)
GRIS, GRIS_CLAIR, FOND_ECRAN = (90, 90, 90), (150, 150, 150), (17, 17, 17)
JAUNE = (0, 200, 255)


def horodatage():
    return time.strftime("%Y%m%d_%H%M%S_") + "%03d" % (int(time.time() * 1000) % 1000)


def compter(dossier):
    d = os.path.join(RACINE, dossier)
    return len([f for f in os.listdir(d) if f.endswith(".png")]) if os.path.isdir(d) else 0


class Collecte:
    def __init__(self):
        self.fond = None              # Lab reduit du plateau vide
        self.famille = None           # indice dans FAMILLES
        self.voir_masque = False
        self.historique = []          # fichiers de chaque capture, pour ANNULER
        self.comptes = [compter(f.dossier) for f in FAMILLES]
        self.message = "Plateau VIDE sous la camera, puis FOND."
        self.couleur_message = JAUNE
        self.fin = False

    def dire(self, texte_, couleur=BLANC):
        self.message, self.couleur_message = texte_, couleur

    def prendre_fond(self, img):
        self.fond = seg.preparer_fond(img)
        os.makedirs(os.path.join(RACINE, "_fond"), exist_ok=True)
        cv2.imwrite(os.path.join(RACINE, "_fond", horodatage() + ".jpg"), img)
        self.dire("Fond pris. Choisis une famille, pose ses pieces, CAPTURER.", VERT)

    def capturer(self, img, trouvees):
        if self.fond is None:
            return self.dire("Il faut d'abord prendre le FOND (plateau vide).", JAUNE)
        if self.famille is None:
            return self.dire("Choisis d'abord une famille dans la grille.", JAUNE)
        bonnes = [p for p in trouvees if p.valide]
        if not bonnes:
            return self.dire("Aucune piece valide (cadre vert) sur le plateau.", JAUNE)
        f = FAMILLES[self.famille]
        h = horodatage()
        dossier = os.path.join(RACINE, f.dossier)
        os.makedirs(dossier, exist_ok=True)
        os.makedirs(os.path.join(RACINE, "_images"), exist_ok=True)
        ecrits = []
        for n, p in enumerate(bonnes):
            chemin = os.path.join(dossier, "%s_%d.png" % (h, n))
            cv2.imwrite(chemin, seg.decouper(img, p))
            ecrits.append(chemin)
        base = os.path.join(RACINE, "_images", h)
        cv2.imwrite(base + ".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        with open(base + ".json", "w") as fj:
            json.dump({"famille": f.dossier, "reference": f.reference,
                       "pieces": [p._asdict() for p in bonnes],
                       "ignorees": [p._asdict() for p in trouvees if not p.valide]},
                      fj, indent=1)
        ecrits += [base + ".jpg", base + ".json"]
        self.historique.append((self.famille, len(bonnes), ecrits))
        self.comptes[self.famille] += len(bonnes)
        self.dire("%s : %d image(s) de plus, %d au total. Bouge les pieces."
                  % (f.court, len(bonnes), self.comptes[self.famille]), VERT)

    def annuler(self):
        if not self.historique:
            return self.dire("Rien a annuler.", JAUNE)
        i, n, ecrits = self.historique.pop()
        for chemin in ecrits:
            try:
                os.remove(chemin)
            except OSError:
                pass
        self.comptes[i] -= n
        self.dire("Derniere capture effacee (%s, %d image(s))." % (FAMILLES[i].court, n), JAUNE)


class Ecran:
    """Portrait : vue en haut, message, grille des familles, boutons en bas."""

    COLONNES = 3

    def __init__(self, largeur, hauteur):
        self.W, self.H = largeur, hauteur
        self.zones = {}               # nom -> (x0, y0, x1, y1)

    def clic(self, x, y):
        for nom, (x0, y0, x1, y1) in self.zones.items():
            if x0 <= x <= x1 and y0 <= y <= y1:
                return nom
        return None

    def bouton(self, c, nom, etiquette, x0, y0, x1, y1, fond=GRIS, taille=1.1, actif=True):
        cv2.rectangle(c, (x0, y0), (x1, y1), fond if actif else (45, 45, 45), -1)
        cv2.rectangle(c, (x0, y0), (x1, y1), BLANC if actif else GRIS, 2)
        texte(c, etiquette, (x0 + x1) // 2, (y0 + y1) // 2 - int(14 * taille), taille,
              BLANC if actif else GRIS, epais=2, centre=True)
        self.zones[nom] = (x0, y0, x1, y1)

    def composer(self, img, trouvees, masque, col):
        W, H = self.W, self.H
        self.zones = {}
        c = np.full((H, W, 3), FOND_ECRAN, np.uint8)
        u = max(1.0, min(W, H) / 1080)
        m = int(16 * u)
        y = m

        # vue camera, pieces encadrees
        h0, w0 = img.shape[:2]
        if col.voir_masque and masque is not None:
            vue = cv2.cvtColor(cv2.resize(masque, (w0, h0), interpolation=cv2.INTER_NEAREST),
                               cv2.COLOR_GRAY2BGR)
        else:
            vue = img.copy()
        for n, p in enumerate(trouvees):
            x, yb, l, h = p.boite
            coul = VERT if p.valide else ROUGE
            cv2.rectangle(vue, (x, yb), (x + l, yb + h), coul, 3)
        lv = min(W - 2 * m, round(0.36 * H * w0 / h0))
        hv = round(h0 * lv / w0)
        xv = (W - lv) // 2
        c[y:y + hv, xv:xv + lv] = cv2.resize(vue, (lv, hv), interpolation=cv2.INTER_AREA)
        y += hv + m

        # etat
        valides = sum(p.valide for p in trouvees)
        motifs = sorted({p.motif for p in trouvees if not p.valide})
        ligne = "%d piece(s) valide(s)" % valides
        if motifs:
            ligne += "   -   rouge : " + ", ".join(motifs)
        y += texte(c, ligne, W // 2, y, 0.8 * u, GRIS_CLAIR, centre=True) + m // 2
        y += texte(c, col.message, W // 2, y, 0.85 * u, col.couleur_message, centre=True) + m

        # boutons du bas, reserves avant la grille
        hb = int(110 * u)
        y_bas = H - m - hb
        y_capt = y_bas - m - hb
        nb = 4
        lb = (W - (nb + 1) * m) // nb
        for i, (nom, etiq) in enumerate((("fond", "FOND"), ("masque", "MASQUE"),
                                          ("annuler", "ANNULER"), ("fermer", "FERMER"))):
            x0 = m + i * (lb + m)
            fond = (0, 110, 0) if nom == "masque" and col.voir_masque else GRIS
            self.bouton(c, nom, etiq, x0, y_bas, x0 + lb, y_bas + hb, fond=fond, taille=1.0 * u)
        pret = col.fond is not None and col.famille is not None
        etiq = "CAPTURER"
        if col.famille is not None:
            etiq += "  " + FAMILLES[col.famille].court
        self.bouton(c, "capturer", etiq, m, y_capt, W - m, y_capt + hb,
                    fond=(0, 130, 0), taille=1.4 * u, actif=pret)

        # grille des familles, dans la place restante
        rangs = -(-len(FAMILLES) // self.COLONNES)
        hc = (y_capt - m - y - (rangs - 1) * (m // 2)) // rangs
        lc = (W - (self.COLONNES + 1) * m) // self.COLONNES
        for i, f in enumerate(FAMILLES):
            r, k = divmod(i, self.COLONNES)
            x0 = m + k * (lc + m)
            y0 = y + r * (hc + m // 2)
            choisie = i == col.famille
            fond = (0, 130, 0) if choisie else (50, 50, 50)
            cv2.rectangle(c, (x0, y0), (x0 + lc, y0 + hc), fond, -1)
            cv2.rectangle(c, (x0, y0), (x0 + lc, y0 + hc), BLANC if choisie else GRIS, 2)
            t = min(0.85 * u, hc / 60)
            texte(c, f.court, x0 + int(10 * u), y0 + (hc - int(28 * t)) // 2, t, BLANC, epais=2)
            n = col.comptes[i]
            texte(c, str(n), x0 + lc - int(10 * u) - int(18 * t * len(str(n))),
                  y0 + (hc - int(28 * t)) // 2, t,
                  BLANC if choisie else (VERT if n else GRIS), epais=2)
            self.zones["famille:%d" % i] = (x0, y0, x0 + lc, y0 + hc)
        return c


def principal(device=0):
    subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % device,
                    "--set-ctrl=auto_exposure=3"], capture_output=True)
    cap = ouvrir(device, *DEFINITION)
    col = Collecte()
    ecran = Ecran(*taille_ecran())
    code_orientation, _ = ORIENTATIONS[lire_orientation()]
    actions = []                       # clics en attente, traites dans la boucle

    def souris(evenement, x, y, *_):
        if evenement == cv2.EVENT_LBUTTONDOWN:
            nom = ecran.clic(x, y)
            if nom:
                actions.append(nom)

    cv2.namedWindow(FENETRE, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(FENETRE, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    cv2.setMouseCallback(FENETRE, souris)

    try:
        while not col.fin:
            ok, img = cap.read()
            if not ok:
                continue
            if code_orientation is not None:
                img = cv2.flip(img, code_orientation)
            trouvees, masque = [], None
            if col.fond is not None:
                masque = seg.masque(img, col.fond)
                trouvees = seg.pieces(img, col.fond)

            touche = cv2.waitKey(1) & 0xFF
            touches = {ord(" "): "capturer", ord("f"): "fond", ord("F"): "fond",
                       ord("m"): "masque", ord("M"): "masque", ord("u"): "annuler",
                       ord("U"): "annuler", ord("q"): "fermer", ord("Q"): "fermer",
                       27: "fermer"}
            if touche in touches:
                actions.append(touches[touche])
            while actions:
                a = actions.pop(0)
                if a == "fond":
                    col.prendre_fond(img)
                    trouvees, masque = [], None
                elif a == "capturer":
                    col.capturer(img, trouvees)
                elif a == "annuler":
                    col.annuler()
                elif a == "masque":
                    col.voir_masque = not col.voir_masque
                elif a == "fermer":
                    col.fin = True
                elif a.startswith("famille:"):
                    col.famille = int(a.split(":")[1])
                    f = FAMILLES[col.famille]
                    col.dire("%s  (%s %s) : pose ses pieces, ecartees." %
                             (f.court, f.serie, f.reference))

            cv2.imshow(FENETRE, ecran.composer(img, trouvees, masque, col))
            if cv2.getWindowProperty(FENETRE, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        principal()
    except Exception:
        with open(JOURNAL, "a") as f:
            f.write(time.strftime("%Y-%m-%d %H:%M:%S ") + traceback.format_exc() + "\n")
        sys.exit(1)
