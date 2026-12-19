#!/usr/bin/env python3
"""Collecte des images d'entrainement du trieur (demo B), plein ecran HDMI.

Mode d'emploi, sans clavier.

REGLAGE, une fois, et a refaire si la camera ou l'eclairage bougent :
  1. La mise au point de service (focus 200, soit 19-20 cm) est posee au
     demarrage : si la camera est a cette hauteur, il n'y a rien a faire.
     Sinon, pose UNE piece bien contrastee au centre et clique sur POINT :
     la plage est balayee et la plus nette gardee. C'est un balayage et non
     un autofocus, qui ne repond pas sur ce module.
  2. Retire TOUT du plateau, puis clic sur FOND. C'est l'image a laquelle
     toutes les autres seront comparees, ET le moment ou les seuils de
     segmentation se posent tout seuls sur le bruit du plateau vide. C'est
     cette etape, et elle seule, qu'il faut refaire en changeant de salle
     ou d'eclairage.
  3. Clic sur MASQUE pour verifier ce que la segmentation voit : une piece
     doit sortir en blanc franc, le plateau vide en noir.

COLLECTE, famille par famille :
  4. Choisir une famille dans la grille. L'ecran affiche alors LA CONSIGNE
     EN COURS, en grand : c'est la seule chose a lire.
  5. Faire ce qu'elle dit, puis clic sur CAPTURER. Chaque piece encadree en
     VERT devient une vignette de cette famille ; les cadres ROUGES sont
     ignores, avec le motif affiche.
  6. La consigne suivante s'affiche d'elle-meme. Huit poses guidees, puis
     des lancers jusqu'a l'objectif.
  PASSER n'apparait que sur une pose qui peut etre impossible (sur le
  flanc, debout) et la saute sans casser la suite.
  ANNULER efface la derniere capture ET revient d'une etape.

L'avancement est conserve d'une session a l'autre dans _avancement.json :
la collecte peut etre interrompue et reprise sans rien recommencer.

  En vue MASQUE apparaissent quatre boutons de reglage. Un pixel est
  retenu s'il differe du fond EN LUMINANCE ou EN COULEUR, et chaque seuil
  attrape un genre d'ombre different :
    LUM -/+   : ombre neutre, qui assombrit sans teinter.
    COUL -/+  : ombre TEINTEE - le cas courant, car une ombre n'est
                eclairee que par l'ambiance, dont la temperature de couleur
                differe de la lampe. Monter le seuil de luminance ne peut
                alors rien y faire.
  Viser les valeurs les plus BASSES qui excluent encore l'ombre, puis
  verifier avec une piece CLAIRE qu'elle est toujours vue.

Touches, si un clavier est branche : espace capturer, P point, F fond,
M masque, S passer, U annuler, + et - seuil, Q / Echap fermer.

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

from mise_au_point import ORIENTATIONS, lire_orientation, taille_ecran, texte
from trieur_familles import FAMILLES
import trieur_campagne as camp
import trieur_segmentation as seg

# ON COLLECTE AU PLUS HAUT, ON REDUIRA PLUS TARD. Une collecte faite trop
# basse ne peut pas etre rattrapee - on n'invente pas des pixels apres coup -
# alors qu'une reduction se fait en une ligne, et autant de fois qu'on veut.
# Deux heures de manipulation ne se refont pas pour une definition mal
# choisie. 2048 x 1536 est du 4:3, soit le format natif du capteur et celui
# qui cadre le mieux un plateau A4 ; a 35 cm cela donne environ 0,15 mm par
# pixel, et une MLCC 1812 fait une trentaine de pixels de large.
DEFINITION = (2048, 1536)

from trieur_camera import (FOCUS_SERVICE, Flux, balayer_focus,
                           hautes_lumieres, lire_controle, ouvrir,
                           regler_exposition, trouver_device, v4l2)
FENETRE = "collecte trieur"
RACINE = os.path.expanduser("~/dataset_trieur")
JOURNAL = os.path.expanduser("~/collecte_trieur.log")
VERT, ROUGE, BLANC = (0, 220, 0), (0, 0, 255), (255, 255, 255)
GRIS, GRIS_CLAIR, FOND_ECRAN = (90, 90, 90), (150, 150, 150), (17, 17, 17)
JAUNE = (0, 200, 255)


def _borne_seuil(v):
    return max(10, min(160, v))


def _couper(texte_, largeur):
    """Coupe un texte en lignes d'au plus `largeur` caracteres, sans couper
    un mot : une consigne tronquee a l'ecran serait une consigne comprise de
    travers."""
    lignes, courante = [], ""
    for mot in texte_.split():
        essai = (courante + " " + mot).strip()
        if len(essai) > largeur and courante:
            lignes.append(courante)
            courante = mot
        else:
            courante = essai
    if courante:
        lignes.append(courante)
    return lignes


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
        # Nombre d'etapes guidees deja faites par famille, CONSERVE D'UNE
        # SESSION A L'AUTRE. Deux heures de collecte ne se font pas d'une
        # traite : sans cela, reprendre le lendemain recommencerait la
        # sequence a la premiere pose.
        self.guidees = self.charger_avancement()
        self.seuils_repris = self.charger_seuils()
        self.message = ("Plateau VIDE sous la camera, puis FOND."
                        + ("  Seuils repris : lum %d, coul %d."
                           % (seg.SEUIL_L, seg.SEUIL_AB)
                           if self.seuils_repris else ""))
        self.couleur_message = JAUNE
        self.focus = None
        self.fin = False

    def charger_seuils(self):
        """Seuils de segmentation retenus de la derniere session.

        Ils dependent de l'eclairage et se reglent a la main, masque sous
        les yeux : les reperdre a chaque lancement obligerait a recommencer
        ce reglage, et surtout la collecte et le service doivent travailler
        avec les MEMES - un modele entraine sur des decoupes faites a un
        seuil et exploite a un autre verrait des vignettes differentes.
        """
        try:
            with open(os.path.join(RACINE, "_seuils.json")) as f:
                d = json.load(f)
            seg.SEUIL_L = int(d.get("lum", seg.SEUIL_L))
            seg.SEUIL_AB = int(d.get("coul", seg.SEUIL_AB))
            return True
        except (OSError, ValueError, TypeError):
            return False

    def enregistrer_seuils(self):
        try:
            os.makedirs(RACINE, exist_ok=True)
            with open(os.path.join(RACINE, "_seuils.json"), "w") as f:
                json.dump({"lum": seg.SEUIL_L, "coul": seg.SEUIL_AB}, f, indent=1)
        except OSError:
            pass

    def charger_avancement(self):
        try:
            with open(os.path.join(RACINE, "_avancement.json")) as f:
                d = json.load(f)
        except (OSError, ValueError):
            d = {}
        return {f.dossier: int(d.get(f.dossier, 0)) for f in FAMILLES}

    def enregistrer_avancement(self):
        try:
            os.makedirs(RACINE, exist_ok=True)
            with open(os.path.join(RACINE, "_avancement.json"), "w") as f:
                json.dump(self.guidees, f, indent=1)
        except OSError:
            pass

    def etape_courante(self):
        """(etape, numero, total) pour la famille choisie, ou (None, 0, 0)."""
        if self.famille is None:
            return None, 0, 0
        f = FAMILLES[self.famille]
        e, n, total = camp.etape(self.guidees[f.dossier], self.comptes[self.famille])
        return e, n, total

    def avancer_etape(self):
        """Une etape guidee de plus, qu'elle ait ete capturee ou passee."""
        if self.famille is None:
            return
        f = FAMILLES[self.famille]
        if self.guidees[f.dossier] < len(camp.GUIDEES):
            self.guidees[f.dossier] += 1
            self.enregistrer_avancement()

    def passer(self):
        e, n, total = self.etape_courante()
        if e is None:
            return self.dire("Choisis d'abord une famille dans la grille.", JAUNE)
        if not e.passable:
            return self.dire("Cette pose n'est pas facultative : fais-la,"
                             " ou change de famille.", JAUNE)
        self.avancer_etape()
        self.dire("Pose %d/%d passee." % (n, total), JAUNE)

    def dire(self, texte_, couleur=BLANC):
        self.message, self.couleur_message = texte_, couleur

    def prendre_fond(self, img, cap=None):
        self.fond = seg.preparer_fond(img)
        os.makedirs(os.path.join(RACINE, "_fond"), exist_ok=True)
        cv2.imwrite(os.path.join(RACINE, "_fond", horodatage() + ".jpg"), img)
        info = self.auto_seuils(cap) if cap is not None else ""
        self.dire("Fond pris.%s Choisis une famille, pose ses pieces,"
                  " CAPTURER." % info, VERT)

    def auto_seuils(self, cap, n=6, marge=1.5):
        """Pose les seuils JUSTE AU-DESSUS DU BRUIT du plateau vide.

        Un seuil utile n'est pas une valeur absolue : c'est ce qui depasse
        ce que le plateau vide fait varier de lui-meme d'une image a
        l'autre. Cela depend du fond, de l'eclairage et du bruit du
        capteur - donc d'une salle a l'autre, et c'est precisement ce qu'il
        faudra refaire le jour de la demonstration.

        On le mesure au lieu de le deviner : quelques images du plateau
        vide, le 99,9e centile de chaque ecart - soit le bruit sans les
        rares pixels aberrants - et une marge. Ce qui depasse ensuite n'est
        plus du bruit, c'est une piece.

        Le reglage manuel reste disponible : ce calcul ne connait que le
        bruit, pas l'ombre portee, qui le depasse largement.
        """
        import numpy as np
        dls, dabs = [], []
        for _ in range(n):
            ok, im = cap.read()
            if not ok:
                continue
            dL, dab = seg.ecarts(im, self.fond)
            dls.append(float(np.percentile(dL, 99.9)))
            dabs.append(float(np.percentile(dab, 99.9)))
        if not dls:
            return ""
        seg.SEUIL_L = int(_borne_seuil(max(12, marge * max(dls))))
        seg.SEUIL_AB = int(max(6, min(80, marge * max(dabs))))
        self.enregistrer_seuils()
        return "  Seuils poses sur le bruit : lum %d, coul %d." % (
            seg.SEUIL_L, seg.SEUIL_AB)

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
        guidees_avant = self.guidees[f.dossier]
        self.historique.append((self.famille, len(bonnes), ecrits, guidees_avant))
        self.comptes[self.famille] += len(bonnes)
        self.avancer_etape()
        reste = max(0, camp.OBJECTIF - self.comptes[self.famille])
        self.dire("%s : +%d vignette(s), %d au total%s"
                  % (f.court, len(bonnes), self.comptes[self.famille],
                     (", encore %d" % reste) if reste else " - OBJECTIF ATTEINT"),
                  VERT if reste else (0, 220, 220))

    def annuler(self):
        if not self.historique:
            return self.dire("Rien a annuler.", JAUNE)
        i, n, ecrits, guidees_avant = self.historique.pop()
        for chemin in ecrits:
            try:
                os.remove(chemin)
            except OSError:
                pass
        self.comptes[i] -= n
        # on revient aussi sur la sequence, sinon ANNULER laisserait la
        # consigne une etape trop loin et la pose serait perdue
        self.guidees[FAMILLES[i].dossier] = guidees_avant
        self.enregistrer_avancement()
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
        ligne = ("%d piece(s) valide(s)   -   lum %d   coul %d"
                 % (valides, seg.SEUIL_L, seg.SEUIL_AB))
        if motifs:
            ligne += "   -   rouge : " + ", ".join(motifs)
        y += texte(c, ligne, W // 2, y, 0.8 * u, GRIS_CLAIR, centre=True) + m // 2

        # LA CONSIGNE EN COURS, en grand. C'est elle que Quentin lit entre
        # deux manipulations ; le reste de l'ecran est du decor.
        e, n_et, total_et = col.etape_courante()
        if e is not None:
            f = FAMILLES[col.famille]
            entete = ("%s   -   pose %d/%d" % (f.court, n_et, total_et)
                      if n_et else
                      "%s   -   lancers   (%d/%d vignettes)"
                      % (f.court, col.comptes[col.famille], camp.OBJECTIF))
            y += texte(c, entete, W // 2, y, 0.8 * u, JAUNE, centre=True) + m // 4
            y += texte(c, e.consigne, W // 2, y, 1.05 * u, BLANC, epais=2,
                       centre=True) + m // 4
            for bout in _couper(e.detail, 64):
                y += texte(c, bout, W // 2, y, 0.72 * u, GRIS_CLAIR,
                           centre=True) + m // 6
            y += m // 4
        y += texte(c, col.message, W // 2, y, 0.85 * u, col.couleur_message, centre=True) + m

        # boutons du bas, reserves avant la grille
        hb = int(110 * u)
        y_bas = H - m - hb
        y_capt = y_bas - m - hb
        nb = 5
        lb = (W - (nb + 1) * m) // nb
        for i, (nom, etiq) in enumerate((("point", "POINT"), ("fond", "FOND"),
                                          ("masque", "MASQUE"),
                                          ("annuler", "ANNULER"), ("fermer", "FERMER"))):
            x0 = m + i * (lb + m)
            fond = (0, 110, 0) if nom == "masque" and col.voir_masque else GRIS
            self.bouton(c, nom, etiq, x0, y_bas, x0 + lb, y_bas + hb, fond=fond, taille=1.0 * u)
        # Rangee de reglage des seuils, UNIQUEMENT en vue masque : c'est la
        # seule vue ou l'on peut juger de leur effet, et le reste du temps
        # elle n'encombrerait l'ecran pour rien.
        # `y_fin_grille` est le bas de la zone laissee a la grille des
        # familles. La grille remplit tout l'espace disponible : sans cette
        # reserve, elle est dessinee APRES et recouvre ces boutons.
        y_fin_grille = y_capt
        if col.voir_masque:
            hs = int(80 * u)
            y_seuils = y_capt - m - hs
            y_fin_grille = y_seuils
            ls = (W - 5 * m) // 4
            for i, (nom, etiq) in enumerate((("lum_moins", "LUM -"),
                                             ("lum_plus", "LUM +"),
                                             ("coul_moins", "COUL -"),
                                             ("coul_plus", "COUL +"))):
                x0 = m + i * (ls + m)
                self.bouton(c, nom, etiq, x0, y_seuils, x0 + ls,
                            y_seuils + hs, fond=(70, 70, 0), taille=0.8 * u)

        pret = col.fond is not None and col.famille is not None
        etiq = "CAPTURER"
        if col.famille is not None:
            etiq += "  " + FAMILLES[col.famille].court
        # PASSER n'apparait que sur une pose qui peut etre impossible, et
        # prend le quart de la ligne : il ne doit jamais etre clique par
        # megarde a la place de CAPTURER.
        passable = e is not None and e.passable
        l_capt = (W - 2 * m - m) * 3 // 4 if passable else W - 2 * m
        self.bouton(c, "capturer", etiq, m, y_capt, m + l_capt, y_capt + hb,
                    fond=(0, 130, 0), taille=1.4 * u, actif=pret)
        if passable:
            self.bouton(c, "passer", "PASSER", m + l_capt + m, y_capt, W - m,
                        y_capt + hb, fond=(110, 80, 0), taille=1.0 * u)

        # grille des familles, dans la place restante
        rangs = -(-len(FAMILLES) // self.COLONNES)
        hc = (y_fin_grille - m - y - (rangs - 1) * (m // 2)) // rangs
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


def principal(device=-1, definition=DEFINITION, exposition=0,
              focus=FOCUS_SERVICE):
    if device < 0:
        device = trouver_device()
    cap, _obtenue = ouvrir(device, *definition)

    # L'EXPOSITION D'ABORD, et FIGEE. La camera est en manuel ; sans ce
    # reglage elle garde la pose laissee par le programme precedent, et un
    # plateau blanc vu avec la pose du pilotage du bras est entierement
    # brule. Sur fond blanc le critere n'est pas la luminosite moyenne mais
    # la saturation : un plateau brule n'a plus de texture, et la
    # segmentation ne peut plus y distinguer une piece claire.
    # La mise au point de service, posee d'emblee : l'autofocus ne repond pas
    # sur ce module, et 200 correspond a 19-20 cm, la hauteur retenue.
    v4l2(device, focus_absolute=focus)

    if exposition:
        v4l2(device, exposure_time_absolute=exposition)
        print("exposition imposee a %d" % exposition)
    else:
        regler_exposition(cap, device)

    # A partir d'ici on ne lit plus la camera directement. Un fil la lit
    # sans relache et ne garde que la derniere image : sinon le tampon V4L2
    # se remplit - la camera produit plus d'images que la boucle n'en
    # traite - et l'ecran affiche la scene avec plusieurs secondes de
    # retard. Mesure avant correctif : cinq secondes.
    flux = Flux(cap)
    cap = flux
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
                       ord("U"): "annuler", ord("p"): "point", ord("P"): "point",
                       ord("s"): "passer", ord("S"): "passer",
                       ord("+"): "lum_plus", ord("-"): "lum_moins",
                       ord("*"): "coul_plus", ord("/"): "coul_moins",
                       ord("q"): "fermer", ord("Q"): "fermer",
                       27: "fermer"}
            if touche in touches:
                actions.append(touches[touche])
            while actions:
                a = actions.pop(0)
                if a == "point":
                    # BALAYAGE, PAS AUTOFOCUS. focus_automatic_continuous ne
                    # deplace jamais la valeur sur ce module, verifie quatre
                    # fois ; focus_absolute, lui, repond parfaitement. On
                    # parcourt donc la plage et on garde le plus net, en
                    # mesurant sur le carre central - d'ou la consigne de
                    # poser une piece au milieu du plateau.
                    col.dire("Balayage de la mise au point, ne bouge rien...",
                             JAUNE)
                    cv2.imshow(FENETRE, ecran.composer(img, [], None, col))
                    cv2.waitKey(1)
                    col.focus = balayer_focus(cap, device)
                    # Le fond devient caduc : changer la mise au point change
                    # la taille apparente de tout ce que voit la camera.
                    col.fond = None
                    col.dire("Point fait (focus %s). Retire TOUT du plateau,"
                             " puis FOND." % col.focus, VERT)
                    trouvees, masque = [], None
                elif a == "passer":
                    col.passer()
                elif a == "fond":
                    col.prendre_fond(img, cap)
                    trouvees, masque = [], None
                elif a == "capturer":
                    col.capturer(img, trouvees)
                elif a == "annuler":
                    col.annuler()
                elif a == "masque":
                    col.voir_masque = not col.voir_masque
                elif a in ("coul_moins", "coul_plus"):
                    # L'OMBRE PASSE SOUVENT PAR ICI, pas par la luminance.
                    # Une ombre n'est eclairee que par l'ambiance, dont la
                    # temperature de couleur differe de la lampe : elle est
                    # donc TEINTEE par rapport au fond et franchit le seuil
                    # de couleur, quoi qu'on fasse du seuil de luminance.
                    seg.SEUIL_AB = int(max(4, min(80, seg.SEUIL_AB
                                                  + (3 if a == "coul_plus" else -3))))
                    col.voir_masque = True
                    col.enregistrer_seuils()
                    col.dire("Seuil de couleur : %d. C'est lui qui retient"
                             " une ombre TEINTEE." % seg.SEUIL_AB, JAUNE)
                elif a in ("lum_moins", "lum_plus", "seuil_moins", "seuil_plus"):
                    # Reglage EN DIRECT, masque sous les yeux : c'est le seul
                    # moyen honnete de choisir ce seuil, qui depend de
                    # l'eclairage et qu'aucune valeur par defaut ne peut
                    # deviner. Trop bas, l'ombre portee entre dans le cadre ;
                    # trop haut, les pieces grises disparaissent.
                    hausse = a in ("lum_plus", "seuil_plus")
                    seg.SEUIL_L = int(_borne_seuil(
                        seg.SEUIL_L + (5 if hausse else -5)))
                    col.voir_masque = True
                    col.enregistrer_seuils()
                    col.dire("Seuil de luminance : %d. Vise le plus BAS qui"
                             " exclut encore l'ombre." % seg.SEUIL_L, JAUNE)
                elif a == "fermer":
                    col.fin = True
                elif a.startswith("famille:"):
                    col.famille = int(a.split(":")[1])
                    f = FAMILLES[col.famille]
                    col.dire("%s  -  %s  %s" % (f.court, f.serie, f.reference))

            cv2.imshow(FENETRE, ecran.composer(img, trouvees, masque, col))
            if cv2.getWindowProperty(FENETRE, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        import argparse
        p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
        p.add_argument("--device", type=int, default=-1,
                       help="/dev/videoN ; -1 = detection automatique")
        p.add_argument("--definition", default="%dx%d" % DEFINITION,
                       help="definition de collecte (defaut %dx%d)" % DEFINITION)
        p.add_argument("--exposition", type=int, default=0,
                       help="imposer exposure_time_absolute au lieu de le regler")
        p.add_argument("--fermeture", type=int, default=0,
                       help="noyau de fermeture du masque, en px de l'image"
                            " reduite. 0 = defaut (3). Essayer 15 pour une"
                            " piece eclatee en plusieurs morceaux, comme une"
                            " LED verte sur plateau vert")
        p.add_argument("--focus", type=int, default=FOCUS_SERVICE,
                       help="focus_absolute ; %d correspond a 19-20 cm"
                            % FOCUS_SERVICE)
        a_ = p.parse_args()
        if a_.fermeture:
            seg.FERMETURE = a_.fermeture
        principal(a_.device,
                  tuple(int(v) for v in a_.definition.lower().split("x")),
                  a_.exposition, a_.focus)
    except Exception:
        with open(JOURNAL, "a") as f:
            f.write(time.strftime("%Y-%m-%d %H:%M:%S ") + traceback.format_exc() + "\n")
        sys.exit(1)
