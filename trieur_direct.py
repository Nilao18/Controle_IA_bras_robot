#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Le trieur en direct : segmente, classe et nomme les pieces du plateau.

    pip install onnxruntime
    python3 trieur_direct.py

Puis ouvrir http://<carte>:8082 depuis le PC.

Enchaine les deux etages decides :

  1. Segmentation classique, sans IA, par soustraction du plateau vide.
  2. Classification de chaque decoupe par le reseau exporte en ONNX.

Puis trois garde-fous avant d'afficher un nom, parce qu'un reseau ferme
repond toujours quelque chose, meme devant un objet qu'il n'a jamais vu :

  a) Coherence de taille. Si le reseau annonce un WE-CSGP de 6 mm alors que
     la piece en mesure 40, la reponse est fausse quoi qu'en dise le score.
     C'est le garde-fou le plus utile des trois : il ne depend pas du
     reseau, et il est inspectable.

  b) Seuil sur le groupe proche. WE-CSGP et WE-MPSB partagent le boitier
     1812 et ne different que par la couleur ; c'est la seule confusion que
     la validation ait produite. Le seuil ne s'applique qu'a ces deux
     predictions : mesure faite, cela coute 4 bonnes reponses par erreur
     evitee, contre 17 pour un seuil global de meme valeur.

  c) Plage du catalogue. Attrape ce qui est manifestement etranger, un
     stylo ou une cle. Rien de plus : un trombone ou une piece de monnaie
     tombent en plein dans la plage des composants.

Le FOND est a reprendre chaque fois que l'eclairage change. Le bouton de la
page le refait, et il repose aussi les seuils sur le bruit du plateau.
"""

import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

import trieur_segmentation as seg
from trieur_auto import Auto
from trieur_camera import (FOCUS_SERVICE, Flux, bornes_controle,
                           exposer_plateau, hautes_lumieres, lire_controle,
                           ouvrir, poser_focus, trouver_device,
                           v4l2)

try:
    import trieur_familles as fam
except ImportError:
    fam = None

try:
    import trieur_ocr as ocr
except ImportError:
    ocr = None


class LectureCartes:
    """Lit le nom d'une carte, et evite de le relire a chaque image.

    L'OCR coute bien plus cher qu'une classification, d'ou le cache. Mais
    il est indexe sur CE QUE MONTRE la carte, pas sur l'endroit ou elle se
    trouve : une carte retiree et remplacee par une autre au meme endroit
    garderait sinon le nom de la premiere, ce qui est exactement ce qui
    s'est produit.

    L'empreinte est une vignette 16x16 en niveaux de gris de la zone de la
    carte. Deux cartes differentes n'ont ni le meme nom imprime ni les
    memes photos : leurs empreintes different largement. La meme carte
    legerement deplacee garde la sienne, a quelques niveaux pres.
    """

    ECART_MAXI = 9.0        # ecart moyen par pixel, sur 255
    DUREE_S = 8.0           # duree de vie d'une lecture reussie
    # Un echec ne se garde qu'un instant. L'OCR est intermittent : la meme
    # carte se lit sur une image et pas sur la suivante, au gre du bruit et
    # des micro-variations d'exposition. Memoriser un echec aussi longtemps
    # qu'une reussite revient a s'interdire de reessayer, et la carte reste
    # affichee illisible alors qu'une seule image de plus aurait suffi.
    DUREE_ECHEC_S = 1.0

    def __init__(self, mm_par_px):
        self.mm_par_px = mm_par_px
        self.noms = ocr.charger_noms() if ocr and ocr.DISPONIBLE else []
        self.alias = ocr.charger_alias() if ocr and ocr.DISPONIBLE else {}
        self.descriptions = (ocr.charger_catalogue()
                             if ocr and ocr.DISPONIBLE else {})
        self.memoire = []     # (empreinte, instant, nom, texte, score, famille)
        self._verrou = threading.Lock()
        self._reveil = threading.Event()
        self._attente = []       # lectures postees, en attente du fil
        self._traite = None      # signature en cours de lecture
        if self.actif:
            threading.Thread(target=self._travailler, daemon=True).start()

    @property
    def actif(self):
        return bool(ocr and ocr.DISPONIBLE)

    @staticmethod
    def empreinte(img, boite):
        x, y, l, h = boite
        H, W = img.shape[:2]
        x0, y0 = max(0, x), max(0, y)
        x1, y1 = min(W, x + l), min(H, y + h)
        if x1 - x0 < 16 or y1 - y0 < 16:
            return None
        zone = cv2.cvtColor(img[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
        petite = cv2.resize(zone, (16, 16),
                            interpolation=cv2.INTER_AREA).astype(np.float32)
        # Centree : seul le MOTIF compte, pas la luminosite d'ensemble.
        # Sans cela, l'auto-exposition suffisait a faire passer une carte
        # deja lue pour une inconnue -- une derive de 15 niveaux sur 255
        # depassait le seuil. La carte etait alors relue sans fin, et son
        # nom disparaissait quelques secondes apres s'etre affiche.
        return petite - petite.mean()

    def lire(self, img, piece):
        if not self.actif:
            return None, "", 0.0, None
        signature = self.empreinte(img, piece.boite)
        maintenant = time.time()
        if signature is not None:
            with self._verrou:
                memoire = list(self.memoire)
            perime = None
            for sig, instant, nom, texte, score, famille in memoire:
                if float(np.abs(sig - signature).mean()) >= self.ECART_MAXI:
                    continue
                age = maintenant - instant
                if age <= (self.DUREE_S if nom else self.DUREE_ECHEC_S):
                    return nom, texte, score, famille
                perime = (nom, texte, score, famille)
            if perime is not None and perime[0]:
                # Lecture a rafraichir : on relance en fond mais on garde
                # le nom a l'ecran. Sinon il disparait le temps d'une
                # relecture et la carte clignote entre son nom et
                # "lecture...", alors que rien n'a change sur le plateau.
                self._demander(img, piece, signature)
                return perime

        # Rien en memoire : on confie la lecture au fil de fond et on rend
        # la main TOUT DE SUITE. Tesseract coute des centaines de
        # millisecondes par carte sur la carte ARM, et la boucle
        # d'affichage attendait chaque carte visible : avec trois ou
        # quatre cartes sur le plateau, un tour prenait plusieurs
        # secondes, et le survol d'un bouton ne reagissait qu'entre deux
        # tours. L'affichage ne doit jamais attendre l'OCR.
        if signature is not None:
            self._demander(img, piece, signature)
            # -1 distingue "pas encore lue" de "lue et illisible" : sans
            # cela l'affichage annoncerait un echec avant tout essai.
            return None, "", -1.0, None
        return None, "", 0.0, None

    FILE_MAXI = 4

    def _demander(self, img, piece, signature):
        """Met une lecture dans la file du fil de fond.

        Une FILE, et non un emplacement unique : avec plusieurs cartes
        sur le plateau, chaque tour ecrasait la demande de la precedente
        et une carte donnee pouvait attendre des dizaines de secondes
        avant d'etre enfin celle qui s'y trouvait au bon moment.
        """
        with self._verrou:
            # Deja en file ou deja sur l'etabli : ne rien reposter. Sans
            # ce garde, l'image entiere (9 Mo) serait recopiee a chaque
            # tour pendant que Tesseract travaille.
            dejas = [e[2] for e in self._attente]
            if self._traite is not None:
                dejas.append(self._traite)
            for sig in dejas:
                if float(np.abs(sig - signature).mean()) < self.ECART_MAXI:
                    return
            self._attente.append((img.copy(), piece, signature))
            del self._attente[:-self.FILE_MAXI]
        self._reveil.set()

    def _travailler(self):
        while True:
            self._reveil.wait()
            self._reveil.clear()
            with self._verrou:
                tache = self._attente.pop(0) if self._attente else None
                self._traite = tache[2] if tache else None
                reste = bool(self._attente)
            if reste:
                self._reveil.set()   # il en reste : ne pas se rendormir
            if tache is None:
                continue
            img, piece, signature = tache
            try:
                r = ocr.lire(img, piece, self.noms, self.alias)
            except Exception:
                r = (None, "", 0.0, None)
            with self._verrou:
                # Une entree perimee pour cette meme carte laisse la place
                # a la nouvelle, sans quoi un vieil echec resterait devant.
                self.memoire = [
                    e for e in self.memoire
                    if float(np.abs(e[0] - signature).mean())
                    >= self.ECART_MAXI]
                self.memoire.append((signature, time.time()) + tuple(r))
                del self.memoire[:-8]
                self._traite = None

    def description(self, serie):
        return self.descriptions.get(serie, "")

PORT = 8082                # 8080 : simulateur du bras, 8081 : cadrage
TITRE = "trieur de composants"
DEFINITION = (2048, 1536)
ATTENTE_FOND = 5.0         # secondes pour degager le plateau
JOURNAL_REGLAGES = os.path.expanduser("~/trieur_reglages.csv")

# Tolerance autour de la plage observee d'une famille, avant de juger la
# taille incoherente avec la prediction. Large a dessein : la segmentation
# ajoute un halo variable, et une piece vue de biais parait plus longue.
TOLERANCE_BASSE = 0.65
TOLERANCE_HAUTE = 1.45

VERT = (60, 220, 60)
ORANGE = (40, 170, 240)
ROUGE = (60, 60, 230)
BLANC = (245, 245, 245)
BLEU = (255, 190, 60)

# Carte Wurth : format carte a jouer, cadre rouge epais, nom en gros.
# La segmentation les voit deja tres bien -- elle les rejetait seulement,
# au motif qu'une forme couvrant plus de 8 % du champ est une main ou des
# pieces collees. Une carte en couvre 11,8 %.
CARTE_MM = (80.0, 120.0)        # mesure le 20/12

# Familles que le seuil de confiance surveille. Elles mesurent 6,1, 6,3 et
# 6,6 mm : la taille ne les separe pas entre elles, seule la couleur le
# fait, et le terrain a montre qu'elles se confondent dans les trois sens.
# Remplace ce que porte config_trieur.json, qui n'en connaissait que deux.
# --groupe sur la ligne de commande a le dernier mot.
GROUPE_DEFAUT = ["mlcc", "ferrite_pcb", "mode_commun_data"]
CARTE_TOLERANCE = 0.22          # +/- sur chaque cote
CARTE_ROUGE_MINI = 0.12         # part de rouge attendue sur le pourtour


def mesure_carte(img, piece, mm_par_px):
    """(est_une_carte, petit_mm, grand_mm, part_de_rouge_du_pourtour).

    Deux indices, et le second tranche : les dimensions d'une carte, et un
    pourtour rouge. La taille seule suffirait presque -- aucun composant du
    catalogue n'approche 120 mm -- mais deux pieces collees ou une main
    peuvent l'atteindre. Le cadre rouge, lui, n'appartient qu'aux cartes.

    Les dimensions viennent du rectangle ORIENTE et non de la boite droite :
    une carte de 80 x 120 posee de travers entre dans une boite droite de
    103 x 134, et serait jugee hors format.
    """
    dims = getattr(piece, "dims", None)
    centre = getattr(piece, "centre", None)
    if dims and centre:
        petit, grand = sorted((dims[0] * mm_par_px, dims[1] * mm_par_px))
    else:                                   # ancienne segmentation
        petit, grand = sorted((piece.boite[2] * mm_par_px,
                               piece.boite[3] * mm_par_px))
    attendu_petit, attendu_grand = CARTE_MM
    taille_ok = (
        abs(petit - attendu_petit) <= attendu_petit * CARTE_TOLERANCE
        and abs(grand - attendu_grand) <= attendu_grand * CARTE_TOLERANCE)
    if not taille_ok or not (dims and centre):
        return False, petit, grand, 0.0

    # Le pourtour se mesure le long du rectangle ORIENTE, pas de la boite
    # droite. Sur une carte posee a 45 degres, le bord de la boite droite
    # ne contient que les coins verts du plateau : le cadre rouge traverse
    # son interieur en diagonale. Mesure a 45 degres avec le bord droit :
    # 4 % de rouge, contre 30 % quand la carte est alignee.
    H, W = img.shape[:2]
    angle = float(piece.angle)
    exterieur = np.int32(cv2.boxPoints((centre, (dims[0], dims[1]), angle)))
    interieur = np.int32(cv2.boxPoints(
        (centre, (dims[0] * 0.84, dims[1] * 0.88), angle)))
    # Seule l'emprise de la carte est convertie, pas l'image entiere.
    x0, y0 = np.maximum(exterieur.min(axis=0), 0)
    x1, y1 = np.minimum(exterieur.max(axis=0) + 1, (W, H))
    if x1 <= x0 or y1 <= y0:
        return False, petit, grand, 0.0
    img = img[y0:y1, x0:x1]
    anneau = np.zeros(img.shape[:2], np.uint8)
    cv2.fillPoly(anneau, [exterieur - (x0, y0)], 255)
    cv2.fillPoly(anneau, [interieur - (x0, y0)], 0)
    if cv2.countNonZero(anneau) < 50:
        return False, petit, grand, 0.0

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    teinte, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    rouge = (((teinte <= 12) | (teinte >= 168)) & (sat >= 90) & (val >= 60))
    rouge = (rouge & (anneau > 0))
    part = float(np.count_nonzero(rouge)) / max(1, cv2.countNonZero(anneau))
    return part >= CARTE_ROUGE_MINI, petit, grand, part

_derniere = [None]          # derniere image affichee, brute
_numero = [0]               # son numero, pour ne l'encoder qu'une fois
_etat = ["demarrage"]
_demande_fond = [False]
_arret = [False]
_dernier_clic = [""]
_survol = [None]
_auto = [False]          # reglage automatique en marche
# Series dont l'etat d'affichage est INVERSE par rapport au defaut. Le
# defaut depend du type : une carte porte peu de choses et sa description
# a la place de s'etaler, un composant physique est pose au milieu du
# plateau et la description y masquerait les voisins. D'ou carte = montree,
# composant = cachee, et un clic dans le cadre inverse l'un ou l'autre.
# On retient la SERIE et non la position : une piece deplacee sur le
# plateau garde donc son reglage.
_bascule = set()
# Cadres affiches a la derniere image : (boite, serie), pour savoir sur
# quoi le clic est tombe.
_zones = []
_commandes = []          # reglages demandes depuis la page, a appliquer
_reglages = {"pose": 0, "gain": 0, "brules": 0.0, "masquees": 0}


class Camera:
    """Pose et gain, reglables en direct depuis la page.

    La pose avance par facteur et non par pas constant : l'oeil, comme le
    capteur, travaille en diaphragmes. Passer de 200 a 260 se voit, passer
    de 9000 a 9060 ne se voit pas. Un pas de 1,35 fait donc un demi
    diaphragme a tous les niveaux.

    Le gain, lui, est lineaire et borne a 64 sur cette camera. Il est le
    dernier recours : il n'ajoute pas de lumiere, il amplifie ce qui est
    la, bruit compris.
    """

    PAS_POSE = 1.35
    PAS_GAIN = 8

    def __init__(self, device):
        self.device = device
        self.bornes_pose = bornes_controle(device, "exposure_time_absolute") \
            or (1, 10000)
        self.bornes_gain = bornes_controle(device, "gain") or (0, 64)

    def lire(self):
        pose = lire_controle(self.device, "exposure_time_absolute")
        gain = lire_controle(self.device, "gain")
        return (pose if pose is not None else 0,
                gain if gain is not None else 0)

    def fixer(self, pose=None, gain=None):
        voulu = {}
        if pose is not None:
            voulu["exposure_time_absolute"] = int(pose)
        if gain is not None:
            voulu["gain"] = int(gain)
        v4l2(self.device, **voulu)
        return self.lire()

    def ajuster(self, quoi, sens):
        pose, gain = self.lire()
        if quoi == "pose":
            cible = pose * self.PAS_POSE if sens > 0 else pose / self.PAS_POSE
            cible = int(round(max(self.bornes_pose[0],
                                  min(self.bornes_pose[1], cible))))
            if cible == pose:               # le facteur n'a pas suffi
                cible = max(self.bornes_pose[0],
                            min(self.bornes_pose[1], pose + sens))
            v4l2(self.device, exposure_time_absolute=cible)
        else:
            cible = int(max(self.bornes_gain[0],
                            min(self.bornes_gain[1], gain + sens * self.PAS_GAIN)))
            v4l2(self.device, gain=cible)
        return self.lire()


def libelle(dossier):
    """Serie Wurth plutot que nom de dossier, pour l'affichage.

    Les noms de dossier ne sont que des etiquettes de rangement, choisies
    avant que les references ne soient arretees. Le modele a appris des
    images et ignore tout de ces noms : changer l'affichage ne demande
    aucun reentrainement, et le fichier de taille comme la configuration
    continuent de parler en noms de dossier.

    On montre `serie` (WCAP-CSGP, WR-TBL, WS-TATV...) et non `court`, qui
    n'etait qu'un libelle compact pour la grille de collecte.
    """
    if fam is not None:
        for f in fam.FAMILLES:
            if f.dossier == dossier:
                return f.serie
    return dossier


def numero(dossier):
    """Numero d'article Wurth, pour l'affichage en demonstration."""
    if fam is not None:
        for f in fam.FAMILLES:
            if f.dossier == dossier:
                return f.reference
    return ""


class Classifieur:
    def __init__(self, chemin_onnx, chemin_config, montrer_numero=False):
        self.montrer_numero = montrer_numero
        import onnxruntime as ort
        with open(chemin_config, encoding="utf-8") as f:
            self.config = json.load(f)
        self.familles = self.config["familles"]
        self.definition = self.config.get("definition", 224)
        rejet = self.config.get("rejet", {})
        self.groupe = set(rejet.get("groupe_proche") or [])
        self.seuil_groupe = rejet.get("seuil_groupe") or 0.0
        taille = self.config.get("taille", {})
        self.par_famille = taille.get("par_famille") or {}
        self.plage = taille.get("plage_catalogue_mm") or [0.0, 1e9]
        self.mm_par_px = taille.get("mm_par_px") or seg.MM_PAR_PX

        options = ort.SessionOptions()
        options.intra_op_num_threads = 0          # tous les coeurs
        self.session = ort.InferenceSession(
            chemin_onnx, options, providers=["CPUExecutionProvider"])
        self.entree = self.session.get_inputs()[0].name

    def preparer(self, decoupe):
        """BGR OpenCV -> RGB 0-255 en CHW. Le reseau normalise lui-meme."""
        img = cv2.resize(decoupe, (self.definition, self.definition),
                         interpolation=cv2.INTER_AREA)
        img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        return img.astype(np.float32).transpose(2, 0, 1)

    def classer(self, decoupes):
        if not decoupes:
            return np.zeros((0, len(self.familles)), np.float32)
        lot = np.stack([self.preparer(d) for d in decoupes])
        return self.session.run(None, {self.entree: lot})[0]

    def juger(self, proba, grand_mm):
        """(libelle, couleur, detail, serie) pour une piece.

        `serie` n'est remplie que si la famille est tenue pour sure :
        c'est elle qui donne la description a afficher a cote. Un
        "incertain" ou un "inconnu" n'en porte pas.
        """
        ordre = np.argsort(-proba)
        nom = self.familles[ordre[0]]
        score = float(proba[ordre[0]])

        if not (self.plage[0] * TOLERANCE_BASSE <= grand_mm
                <= self.plage[1] * TOLERANCE_HAUTE):
            return "inconnu", ROUGE, "%.0f mm hors catalogue" % grand_mm, None

        stats = self.par_famille.get(nom)
        if stats:
            bas = stats["grand_mm"]["p02"] * TOLERANCE_BASSE
            haut = stats["grand_mm"]["p98"] * TOLERANCE_HAUTE
            if not (bas <= grand_mm <= haut):
                return ("incertain", ORANGE,
                        "%s ? mais %.0f mm au lieu de %.0f-%.0f"
                        % (libelle(nom), grand_mm, bas, haut), None)

        if nom in self.groupe and score < self.seuil_groupe:
            return ("incertain", ORANGE, "%s ou %s, %.0f%%"
                    % (libelle(nom), libelle(self.familles[ordre[1]]),
                       100 * score), None)

        detail = "%.0f%%" % (100 * score)
        if self.montrer_numero:
            ref = numero(nom)
            if ref:
                detail = "%s   %s" % (ref, detail)
        # libelle() traduit le nom de DOSSIER en serie Wurth, et c'est
        # la serie qui ouvre le catalogue des descriptions. Rendre le
        # nom de dossier ne menait a rien.
        return libelle(nom), VERT, detail, libelle(nom)


class Memoire:
    """Garde la reponse du reseau tant que la piece n'a pas change.

    Le reseau coute 116 ms par piece sur la carte, et il etait consulte pour
    chaque piece a chaque image, meme quand rien ne bougeait sur le plateau.

    Une piece est tenue pour la meme si son cadre n'a pas bouge et si sa
    vignette reduite est identique au bruit pres. Une piece remplacee par
    une autre au meme endroit change la vignette, donc est relue aussitot.
    Par prudence, une reponse ancienne est quand meme redemandee, une piece
    par image au plus : une erreur ne peut pas rester affichee.
    """

    COTE = 24
    BOUGE_PX = 6
    ECART_MOYEN = 4.0       # niveaux sur 255
    ECART_LOCAL = 24.0      # une petite zone qui change suffit
    RELIRE_S = 2.0

    def __init__(self, clf):
        self.clf = clf
        self.connues = []   # [boite, vignette, proba, instant]

    def _vignette(self, img, boite):
        x, y, l, h = boite
        zone = img[max(0, y):y + h, max(0, x):x + l]
        return cv2.resize(zone, (self.COTE, self.COTE),
                          interpolation=cv2.INTER_AREA).astype(np.int16)

    def classer(self, img, trouvees):
        t = time.time()
        fiches, a_lire = [], []
        for n, q in enumerate(trouvees):
            v = self._vignette(img, q.boite)
            fiche = None
            for k in self.connues:
                if max(abs(a - b) for a, b in zip(k[0], q.boite)) > self.BOUGE_PX:
                    continue
                e = np.abs(k[1] - v)
                if e.mean() < self.ECART_MOYEN and e.max() < self.ECART_LOCAL:
                    # La reference reste l'image CLASSEE : une derive lente
                    # finit ainsi par depasser le seuil.
                    fiche = k
                    break
            if fiche is None:
                fiche = [q.boite, v, None, t]
                a_lire.append(n)
            fiches.append(fiche)
        anciennes = [n for n, f in enumerate(fiches)
                     if f[2] is not None and t - f[3] > self.RELIRE_S]
        if anciennes and not a_lire:
            n = min(anciennes, key=lambda i: fiches[i][3])
            fiches[n] = [trouvees[n].boite,
                         self._vignette(img, trouvees[n].boite), None, t]
            a_lire.append(n)
        if a_lire:
            probas = self.clf.classer(
                [seg.decouper(img, trouvees[n]) for n in a_lire])
            for n, p in zip(a_lire, probas):
                fiches[n][2] = p
        self.connues = fiches
        return [f[2] for f in fiches]


_boutons = []            # (x, y, l, h, action) dans le repere de l'image


def dessiner_boutons(out):
    """Barre de boutons en haut de l'image, pour l'affichage natif.

    La fenetre OpenCV n'a pas de boutons : seules des touches. Or la
    demonstration se fait au doigt sur une dalle, pas au clavier. On dessine
    donc la barre dans l'image elle-meme et on ecoute les clics.
    """
    del _boutons[:]
    H, W = out.shape[:2]
    h = max(48, H // 26)
    marge = max(8, W // 180)
    x = marge

    def poser(texte, action, large=False, couleur=(70, 70, 70)):
        nonlocal x
        l = int(h * (3.4 if large else 1.25))
        vise = (_survol[0] == action)
        if vise:
            # Le curseur ne peut pas changer de forme : highgui ne l'expose
            # pas. C'est donc le bouton qui reagit, ce qui vaut mieux sur
            # une dalle tactile, ou il n'y a aucun curseur a changer.
            couleur = tuple(min(255, int(c * 1.55) + 30) for c in couleur)
        cv2.rectangle(out, (x, marge), (x + l, marge + h), couleur, -1)
        if vise:
            cv2.rectangle(out, (x, marge), (x + l, marge + h), BLANC, 2)
        e = cv2.getTextSize(texte, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)[0]
        cv2.putText(out, texte, (x + (l - e[0]) // 2, marge + (h + e[1]) // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, BLANC, 2, cv2.LINE_AA)
        _boutons.append((x, marge, l, h, action))
        x += l + marge

    poser("FOND", "fond", large=True, couleur=(90, 150, 40))
    poser("AUTO", "auto", large=True,
          couleur=(60, 170, 60) if _auto[0] else (70, 70, 70))
    for libelle_, quoi in (("pose", "pose"), ("gain", "gain"),
                           ("lum", "lum"), ("coul", "coul")):
        cv2.putText(out, libelle_, (x, marge + h - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1,
                    cv2.LINE_AA)
        x += int(h * 1.1)
        poser("-", quoi + "-")
        poser("+", quoi + "+")
    poser("QUITTER", "quitter", large=True, couleur=(40, 40, 160))


def bouton_sous(xi, yi):
    for x, y, l, h, action in _boutons:
        if x <= xi <= x + l and y <= yi <= y + h:
            return action
    return None


# Description affichee a cote de la carte : largeur du bloc, hauteur de
# ligne, et nombre de lignes au-dela duquel on coupe. Les descriptions du
# catalogue vont de 15 a 490 caracteres ; au-dela de 8 lignes elles
# couvriraient la scene au lieu de l'annoter.
DESC_LARGEUR = 420
DESC_INTERLIGNE = 28
DESC_LIGNES_MAXI = 8
DESC_ECHELLE = 0.66


# cv2.putText ne sait dessiner que de l'ASCII : les polices Hershey n'ont
# pas d'accents, et "Adapté" sort en "Adapt?". Les descriptions du
# catalogue sont en francais, donc le bloc est rendu avec une vraie
# police TrueType via Pillow. Cout mesure : 0,35 ms par bloc, parce que
# seule la zone du texte passe par Pillow, pas l'image entiere.
_POLICES = ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf")
DESC_POINTS = 19           # taille en points, equivalente a l'echelle cv2


def _police():
    """La police TrueType, ou None si rien d'utilisable n'est installe."""
    if not hasattr(_police, "cache"):
        _police.cache = None
        try:
            from PIL import ImageFont
            for chemin in _POLICES:
                if os.path.exists(chemin):
                    _police.cache = ImageFont.truetype(chemin, DESC_POINTS)
                    break
        except Exception:
            pass
    return _police.cache


def sans_accent(texte):
    """Repli quand aucune police n'est disponible : au moins c'est lisible."""
    import unicodedata
    return (unicodedata.normalize("NFKD", texte)
            .encode("ascii", "ignore").decode("ascii"))


def largeur_texte(texte, police):
    if police is None:
        (w, _), _ = cv2.getTextSize(texte, cv2.FONT_HERSHEY_SIMPLEX,
                                    DESC_ECHELLE, 1)
        return w
    try:
        g = police.getbbox(texte)
        return g[2] - g[0]
    except AttributeError:
        return police.getsize(texte)[0]


def decouper(texte, largeur_px, echelle=DESC_ECHELLE, epaisseur=1):
    """Decoupe un texte en lignes tenant dans largeur_px, mot a mot."""
    police = _police()
    if police is None:
        texte = sans_accent(texte)
    lignes, courante = [], ""
    for mot in texte.split():
        essai = (courante + " " + mot).strip()
        w = largeur_texte(essai, police)
        if w <= largeur_px or not courante:
            courante = essai
        else:
            lignes.append(courante)
            courante = mot
        if len(lignes) >= DESC_LIGNES_MAXI:
            break
    if courante and len(lignes) < DESC_LIGNES_MAXI:
        lignes.append(courante)
    reste = len(texte.split()) - sum(len(l.split()) for l in lignes)
    if reste > 0 and lignes:
        lignes[-1] = lignes[-1].rstrip(",;") + " ..."
    return lignes


def ecrire(out, texte, x, y, echelle, couleur, epaisseur=1, contour=4):
    """Texte lisible sur n'importe quel fond : contour noir puis couleur."""
    cv2.putText(out, texte, (x, y), cv2.FONT_HERSHEY_SIMPLEX, echelle,
                (0, 0, 0), contour, cv2.LINE_AA)
    cv2.putText(out, texte, (x, y), cv2.FONT_HERSHEY_SIMPLEX, echelle,
                couleur, epaisseur, cv2.LINE_AA)


def annoter(img, resultats, ms_seg, ms_ia, etat, reserve_haut=0):
    out = img.copy()
    H_img, W_img = out.shape[:2]
    reserve = max(28, reserve_haut)
    for res in resultats:
        (x, y, l, h), texte, couleur, detail = res[:4]
        description = res[4] if len(res) > 4 else ""
        cv2.rectangle(out, (x, y), (x + l, y + h), couleur, 3)
        base = max(y - 10, reserve)
        cv2.putText(out, texte, (x, base), cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(out, texte, (x, base), cv2.FONT_HERSHEY_SIMPLEX,
                    0.9, couleur, 2, cv2.LINE_AA)
        if detail:
            cv2.putText(out, detail, (x, base + 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4,
                        cv2.LINE_AA)
            cv2.putText(out, detail, (x, base + 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, BLANC, 1, cv2.LINE_AA)

        if description:
            # A droite de la carte si la place y est, a gauche sinon : la
            # description doit rester lisible sans jamais sortir du cadre.
            dx = x + l + 14
            if dx + DESC_LARGEUR > W_img - 8:
                dx = max(8, x - DESC_LARGEUR - 14)
            lignes = decouper(description, DESC_LARGEUR)
            dy = max(y + 18, reserve + 18)
            dy = min(dy, max(reserve + 18,
                             H_img - 60 - DESC_INTERLIGNE * len(lignes)))
            # Fond translucide plutot qu'un contour epais : a epaisseur 4,
            # cv2.putText rend le texte 25 px plus large qu'a epaisseur 1,
            # et la fin du contour depasse du texte en laissant un double
            # fantome. Un fond est aussi plus lisible sur une scene video.
            x0, y0 = dx - 8, dy - DESC_INTERLIGNE + 4
            x1 = min(W_img - 2, dx + DESC_LARGEUR + 8)
            y1 = min(H_img - 2, dy + DESC_INTERLIGNE * (len(lignes) - 1) + 10)
            if x1 > x0 and y1 > y0:
                zone = out[max(0, y0):y1, max(0, x0):x1]
                zone[:] = (zone * 0.35).astype(zone.dtype)
            police = _police()
            if police is None:
                for i, ligne in enumerate(lignes):
                    cv2.putText(out, ligne, (dx, dy + i * DESC_INTERLIGNE),
                                cv2.FONT_HERSHEY_SIMPLEX, DESC_ECHELLE,
                                BLANC, 1, cv2.LINE_AA)
            else:
                from PIL import Image, ImageDraw
                zx0, zy0 = max(0, x0), max(0, y0)
                zone = out[zy0:y1, zx0:x1]
                if zone.size:
                    vue = Image.fromarray(zone[:, :, ::-1])   # BGR -> RGB
                    crayon = ImageDraw.Draw(vue)
                    for i, ligne in enumerate(lignes):
                        crayon.text((dx - zx0,
                                     dy - zy0 - DESC_POINTS
                                     + i * DESC_INTERLIGNE),
                                    ligne, font=police, fill=(245, 245, 245))
                    out[zy0:y1, zx0:x1] = np.asarray(vue)[:, :, ::-1]

    bandeau = ("%d piece(s)%s   segmentation %d ms   reseau %d ms   "
               "seuils %d/%d   pose %d   gain %d   brules %.1f%%"
               % (len(resultats),
                  "" if not _reglages["masquees"]
                  else "   %d ecartee(s) sur une carte" % _reglages["masquees"],
                  ms_seg, ms_ia, seg.SEUIL_L, seg.SEUIL_AB,
                  _reglages["pose"], _reglages["gain"], _reglages["brules"]))
    if _auto[0]:
        bandeau += "   AUTO"
    if _reglages.get("cadence"):
        bandeau += "   %.1f img/s" % _reglages["cadence"]
    H = out.shape[0]
    cv2.rectangle(out, (0, H - 64), (out.shape[1], H), (20, 20, 20), -1)
    cv2.putText(out, bandeau, (14, H - 38), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, BLANC, 2, cv2.LINE_AA)
    bas = etat if not _dernier_clic[0] else "%s   |   %s" % (
        etat, _dernier_clic[0])
    cv2.putText(out, bas, (14, H - 12), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (150, 220, 255), 1, cv2.LINE_AA)
    return out


PAGE = b"""<!DOCTYPE html><html><head><meta charset='utf-8'>
<title>trieur</title><style>
/* La barre est dans le flux, pas au-dessus : l'image ne doit jamais
   passer dessous. Le plateau est ce qu'on regarde, pas les boutons. */
html,body{margin:0;height:100%;background:#111;color:#ddd;
font-family:sans-serif}
body{display:flex;flex-direction:column}
#barre{flex:0 0 auto;padding:7px 10px;background:#1b1b1b;display:flex;
gap:6px;align-items:center;flex-wrap:wrap;
border-bottom:1px solid #000}
#v{flex:1 1 auto;min-height:0;min-width:0;object-fit:contain;
align-self:center;max-width:100%;cursor:pointer}
button{padding:7px 12px;font-size:15px;border:0;border-radius:5px;
background:#333;color:#eee;cursor:pointer}
button:hover{background:#444}
#b{background:#2b7;color:#000;font-weight:bold}
#a.actif{background:#3a3;color:#fff;font-weight:bold}
#q{background:#a33;color:#fff;font-weight:bold;margin-left:14px}
.t{font-size:13px;color:#9ad;margin:0 3px 0 9px}
#e{font-size:13px;color:#fc6;margin-left:auto}
</style></head><body>
<div id='barre'>
<button id='b' onclick="go('/fond')">FOND (plateau vide)</button>
<button id='a' onclick="go('/auto')">AUTO</button>
<span class='t'>pose</span>
<button onclick="go('/reglage?quoi=pose&sens=-1')">&minus;</button>
<button onclick="go('/reglage?quoi=pose&sens=1')">+</button>
<span class='t'>gain</span>
<button onclick="go('/reglage?quoi=gain&sens=-1')">&minus;</button>
<button onclick="go('/reglage?quoi=gain&sens=1')">+</button>
<span class='t'>seuil lum</span>
<button onclick="go('/reglage?quoi=lum&sens=-1')">&minus;</button>
<button onclick="go('/reglage?quoi=lum&sens=1')">+</button>
<span class='t'>coul</span>
<button onclick="go('/reglage?quoi=coul&sens=-1')">&minus;</button>
<button onclick="go('/reglage?quoi=coul&sens=1')">+</button>
<button id='q' onclick="if(confirm('Arreter le trieur ?'))go('/quitter')">
QUITTER</button>
<span id='e'></span>
</div>
<img id='v'><script>
const v=document.getElementById('v'),e=document.getElementById('e');
function go(u){fetch(u).then(r=>r.text()).then(t=>{e.textContent=t;});}
function t(){v.src='/image?'+Date.now();}
// L'etat vient du trieur : AUTO se coupe aussi quand on touche un + ou un -,
// ici ou sur l'ecran de la carte.
setInterval(()=>fetch('/auto?lire=1').then(r=>r.text()).then(t=>{
 document.getElementById('a').className=(t==='1')?'actif':'';})
 .catch(()=>{}),1000);
// Taille gardee ici : pendant qu'une image se recharge, c'est-a-dire presque
// tout le temps, naturalWidth vaut 0.
let L=0,H=0;
v.onload=()=>{L=v.naturalWidth;H=v.naturalHeight;t();}; v.onerror=()=>setTimeout(t,400); t();
// L'image est reduite et centree dans son cadre : on ramene le clic aux
// pixels d'origine, en ignorant les bandes vides autour.
v.addEventListener('click',ev=>{
 const r=v.getBoundingClientRect();
 if(!L||!H)return;
 const k=Math.min(r.width/L,r.height/H);
 const x=Math.round((ev.clientX-r.left-(r.width-L*k)/2)/k);
 const y=Math.round((ev.clientY-r.top-(r.height-H*k)/2)/k);
 if(x>=0&&y>=0&&x<L&&y<H)go('/clic?x='+x+'&y='+y);});
document.addEventListener('keydown',ev=>{
 if(ev.key==='ArrowUp')go('/reglage?quoi=pose&sens=1');
 if(ev.key==='ArrowDown')go('/reglage?quoi=pose&sens=-1');
 if(ev.key==='ArrowRight')go('/reglage?quoi=gain&sens=1');
 if(ev.key==='ArrowLeft')go('/reglage?quoi=gain&sens=-1');
 if(ev.key==='f')go('/fond');
 if(ev.key==='a')go('/auto');});
</script></body></html>"""


def publier(vue):
    """Met une image a disposition de la page. Elle ne sera encodee que si
    quelqu'un la demande : le JPEG etait fabrique a chaque tour, page
    ouverte ou non."""
    _derniere[0] = vue
    _numero[0] += 1


class Page(BaseHTTPRequestHandler):
    _verrou = threading.Lock()
    _jpeg = (0, None)
    _servie = {}            # adresse -> numero de la derniere image envoyee

    @classmethod
    def jpeg(cls, client):
        """L'image courante, en attendant un peu si ce client l'a deja."""
        fin = time.time() + 0.5
        while cls._servie.get(client) == _numero[0] and time.time() < fin:
            time.sleep(0.01)
        with cls._verrou:
            numero, vue = _numero[0], _derniere[0]
            if vue is None:
                return None
            if cls._jpeg[0] != numero:
                cls._jpeg = (numero, cv2.imencode(
                    ".jpg", vue, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes())
            cls._servie[client] = numero
            return cls._jpeg[1]

    def log_message(self, *_):
        pass

    def _texte(self, message):
        corps = message.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Content-Length", str(len(corps)))
        self.end_headers()
        self.wfile.write(corps)

    def do_GET(self):
        if self.path.startswith("/quitter"):
            _arret[0] = True
            return self._texte("arret demande")
        if self.path.startswith("/fond"):
            _demande_fond[0] = True
            return self._texte("fond demande")
        if self.path.startswith("/reglage"):
            from urllib.parse import parse_qs, urlparse
            q = parse_qs(urlparse(self.path).query)
            quoi = (q.get("quoi") or ["pose"])[0]
            try:
                sens = int((q.get("sens") or ["1"])[0])
            except ValueError:
                sens = 1
            # La camera n'est touchee que par la boucle principale : deux
            # fils qui ecrivent les memes controles V4L2 se marchent dessus.
            _commandes.append((quoi, 1 if sens > 0 else -1))
            return self._texte("%s %s" % (quoi, "+" if sens > 0 else "-"))
        if self.path.startswith("/auto"):
            if "lire" in self.path:
                return self._texte("1" if _auto[0] else "0")
            _commandes.append(("auto", 1))
            return self._texte("auto : " + ("coupe" if _auto[0] else "en marche"))
        if self.path.startswith("/clic"):
            from urllib.parse import parse_qs, urlparse
            q = parse_qs(urlparse(self.path).query)
            try:
                x, y = int(q["x"][0]), int(q["y"][0])
            except (KeyError, ValueError):
                return self._texte("clic illisible")
            return self._texte(basculer_description(x, y)
                               or "aucun composant a cet endroit")
        if self.path.startswith("/image"):
            img = self.jpeg(self.client_address[0])
            if img is None:
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(img)))
            self.end_headers()
            self.wfile.write(img)
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(PAGE)))
        self.end_headers()
        self.wfile.write(PAGE)


def seuils_de_la_collecte(racine):
    """Les seuils reellement utilises pendant la collecte, s'ils sont la.

    Ce sont eux qui ont decoupe les 2922 vignettes d'entrainement. Les
    reprendre n'est pas un confort : une vignette decoupee avec d'autres
    seuils n'a pas le meme cadrage, la piece n'y occupe pas la meme part,
    et l'ombre y entre ou non. Le reseau recoit alors des images qui ne
    ressemblent a rien de ce qu'il a appris.

    Le reglage automatique, lui, se cale sur le bruit du plateau vide. Il
    protege des faux positifs dus au bruit, mais il ignore l'ombre portee,
    qui n'est pas du bruit : elle est stable, etendue, et elle franchit
    allegrement un seuil pose trop bas.
    """
    chemin = os.path.join(racine, "_seuils.json")
    try:
        with open(chemin) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    lum, coul = d.get("lum"), d.get("coul")
    if lum is None or coul is None:
        return None
    return int(lum), int(coul)


def basculer_description(x, y):
    """Montre ou cache la description du cadre situe en (x, y), en pixels
    de l'image. Rend un message, ou None hors de tout cadre. Sert au clic
    sur l'ecran HDMI comme a celui de la page web."""
    for (bx, by, bl, bh), serie, defaut in list(_zones):
        if serie and bx <= x < bx + bl and by <= y < by + bh:
            if serie in _bascule:
                _bascule.discard(serie)
            else:
                _bascule.add(serie)
            return "description %s : %s" % (
                serie, "montree" if defaut != (serie in _bascule)
                else "masquee")
    return None


def souris(evenement, x, y, drapeaux, param):
    """Clic sur un bouton de l'affichage natif.

    Dans quel repere arrivent x et y ? Selon la facon dont OpenCV a ete
    compile, ce sont les coordonnees de la FENETRE, ou bien celles de
    l'IMAGE deja remises a l'echelle. Les deux conventions existent, et se
    tromper fait tomber chaque clic a cote sans rien signaler.

    Plutot que de parier, on essaie les deux : le clic brut d'abord, puis
    le clic converti par le rapport entre la taille affichee et celle de
    l'image. Un seul des deux peut designer un bouton, les barres etant
    petites devant l'image. Le dernier clic est garde pour l'afficher dans
    le bandeau, de quoi comprendre si rien ne repond.
    """
    if evenement not in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE):
        return
    hauteur, largeur = param
    essais = [(int(x), int(y))]
    try:
        _, _, la, ha = cv2.getWindowImageRect(TITRE)
        if la > 0 and ha > 0 and (la != largeur or ha != hauteur):
            essais.append((int(x * largeur / float(la)),
                           int(y * hauteur / float(ha))))
    except cv2.error:
        pass

    action = None
    for xi, yi in essais:
        action = bouton_sous(xi, yi)
        if action:
            break

    _survol[0] = action
    if evenement == cv2.EVENT_MOUSEMOVE:
        return

    _dernier_clic[0] = "clic %s -> %s" % (
        " ou ".join("%d,%d" % p for p in essais), action or "(hors bouton)")

    if action is None:
        # Hors bouton : un clic dans un cadre montre ou cache sa
        # description. On essaie les deux reperes, comme pour les boutons.
        for xi, yi in essais:
            message = basculer_description(xi, yi)
            if message:
                _dernier_clic[0] = message
                return
        return

    if action == "fond":
        _demande_fond[0] = True
    elif action == "quitter":
        _arret[0] = True
    elif action == "auto":
        _commandes.append(("auto", 1))
    elif action:
        _commandes.append((action[:-1], 1 if action.endswith("+") else -1))


def noter_reglages(img, evenement):
    """Une ligne par reglage : ce que vaut l'image, et ce qui a ete choisi.

    Les corrections faites a la main disent quelle image convient. C'est
    sur elles, et non sur une valeur devinee, que se calera l'exposition
    automatique.
    """
    try:
        neuf = not os.path.exists(JOURNAL_REGLAGES)
        p99, _ = hautes_lumieres(img)
        b, g, r = np.median(img[::8, ::8].reshape(-1, 3), axis=0)
        with open(JOURNAL_REGLAGES, "a", encoding="utf-8") as f:
            if neuf:
                f.write("instant,evenement,pose,gain,lum,coul,"
                        "plateau_b,plateau_g,plateau_r,p99,brules\n")
            f.write("%s,%s,%d,%d,%d,%d,%.0f,%.0f,%.0f,%.0f,%.2f\n"
                    % (time.strftime("%Y-%m-%d %H:%M:%S"), evenement,
                       _reglages["pose"], _reglages["gain"],
                       seg.SEUIL_L, seg.SEUIL_AB, b, g, r, p99,
                       100.0 * np.mean(img[::8, ::8].max(axis=2) >= 254)))
    except Exception as e:                  # un journal ne doit rien casser
        print("  journal des reglages : %s" % e)


TOUCHES = {"+": ("pose", 1), "=": ("pose", 1), "-": ("pose", -1),
           "g": ("gain", 1), "b": ("gain", -1),
           "l": ("lum", 1), "m": ("lum", -1),
           "c": ("coul", 1), "v": ("coul", -1)}


def traiter_touche(touche):
    """Rend True s'il faut quitter."""
    if touche in (ord("q"), 27):
        return True
    if touche == ord("f"):
        _demande_fond[0] = True
    elif touche == ord("a"):
        _commandes.append(("auto", 1))
    elif chr(touche) in TOUCHES:
        _commandes.append(TOUCHES[chr(touche)])
    return False


def ouvrir_fenetre(forme, plein_ecran=True):
    cv2.namedWindow(TITRE, cv2.WINDOW_NORMAL)
    if plein_ecran:
        cv2.setWindowProperty(TITRE, cv2.WND_PROP_FULLSCREEN,
                              cv2.WINDOW_FULLSCREEN)
    cv2.setMouseCallback(TITRE, souris, forme)


def consigne_en_grand(vue, texte, sous_texte):
    """Une consigne lisible de loin, au centre de l'image."""
    H, W = vue.shape[:2]
    y0, y1 = H // 2 - 170, H // 2 + 150
    vue[y0:y1] = (vue[y0:y1] * 0.25).astype(vue.dtype)
    for t, y, ech, ep in ((texte, H // 2 - 10, 3.4, 9),
                          (sous_texte, H // 2 + 95, 1.7, 4)):
        l = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, ech, ep)[0][0]
        if l > W - 40:
            ech *= (W - 40) / float(l)
            l = W - 40
        cv2.putText(vue, t, ((W - l) // 2, y), cv2.FONT_HERSHEY_SIMPLEX,
                    ech, BLANC, ep, cv2.LINE_AA)


def bandeau_alerte(vue, texte):
    """Une consigne en travers du bas de l'image, sans masquer le plateau."""
    H, W = vue.shape[:2]
    y1 = H - 64
    y0 = y1 - 74
    cv2.rectangle(vue, (0, y0), (W, y1), (0, 110, 220), -1)
    l = cv2.getTextSize(texte, cv2.FONT_HERSHEY_SIMPLEX, 1.7, 4)[0][0]
    cv2.putText(vue, texte, ((W - l) // 2, y1 - 20),
                cv2.FONT_HERSHEY_SIMPLEX, 1.7, BLANC, 4, cv2.LINE_AA)


def poser_seuils(flux, fond, n=6, marge=1.5):
    """Seuils poses sur le bruit du plateau vide, comme a la collecte."""
    dls, dabs = [], []
    for _ in range(n):
        ok, img = flux.read()
        if not ok:
            time.sleep(0.05)
            continue
        dL, dab = seg.ecarts(img, fond)
        dls.append(float(np.percentile(dL, 99.9)))
        dabs.append(float(np.percentile(dab, 99.9)))
    if dls:
        seg.SEUIL_L = int(max(10, min(160, max(12, marge * max(dls)))))
        seg.SEUIL_AB = int(max(6, min(80, marge * max(dabs))))


def lire_options():
    p = argparse.ArgumentParser()
    p.add_argument("--modele", default=os.path.expanduser("~/trieur.onnx"))
    p.add_argument("--config", default=os.path.expanduser("~/config_trieur.json"))
    p.add_argument("--device", type=int, default=-1)
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--focus", type=int, default=FOCUS_SERVICE)
    p.add_argument("--numero", action="store_true",
                   help="affiche aussi la reference article complete")
    p.add_argument("--groupe", default=None,
                   help=("familles proches soumises au seuil, separees par"
                         " des virgules ; remplace celles de la config"))
    p.add_argument("--lum", type=int, default=None,
                   help="seuil de luminance ; sinon ceux de la collecte")
    p.add_argument("--coul", type=int, default=None,
                   help="seuil de couleur ; sinon ceux de la collecte")
    p.add_argument("--seuils-auto", action="store_true",
                   help="recalcule les seuils sur le bruit du plateau vide")
    p.add_argument("--dataset", default=os.path.expanduser("~/dataset_trieur"))
    p.add_argument("--carte-mm", default=None,
                   help="dimensions d'une carte, ex. 63x88 (mesurees)")
    p.add_argument("--hdmi", action="store_true",
                   help="afficher dans une fenetre sur l'ecran de la carte, "
                        "sans navigateur")
    p.add_argument("--sans-serveur", action="store_true",
                   help="ne pas servir la page web ; l'affichage HDMI "
                        "devient alors le seul retour")
    p.add_argument("--fenetre", action="store_true",
                   help="avec --hdmi : fenetre plutot que plein ecran")
    return p.parse_args()


class Trieur:
    """Le trieur en service : une camera, un reseau, deux affichages.

    `demarrer` prepare tout, `tourner` fait la boucle. Chaque tour enchaine :
    prendre_fond (si demande), appliquer_commandes, analyser, regler_seul
    (si AUTO), etiqueter, montrer.
    """

    def __init__(self, args):
        self.args = args
        self.clf = self.camera = self.flux = self.lecteur = None
        self.seuils_auto = False        # seuils calcules sur le bruit
        self.memoire = self.reglage_auto = None
        self.fond = None
        self.fenetre_ouverte = False
        self.hauteur_barre = 0
        self.deja_vue, self.deja_montre = None, None
        self.instants = []              # dates des dernieres images traitees

    # -------------------------------------------------------- preparation

    def demarrer(self):
        """Rend 0 si tout est pret, sinon le code de sortie."""
        args = self.args
        if args.carte_mm:
            try:
                a, b = (float(v) for v in args.carte_mm.lower().split("x"))
                globals()["CARTE_MM"] = tuple(sorted((a, b)))
                print("Carte attendue : %.0f x %.0f mm" % CARTE_MM)
            except ValueError:
                print("--carte-mm attend deux nombres, par exemple 63x88")
                return 1

        for chemin in (args.modele, args.config):
            if not os.path.isfile(chemin):
                print("Introuvable : %s" % chemin)
                return 1

        code = self.charger_reseau()
        if code:
            return code
        self.choisir_seuils()
        self.ouvrir_camera()
        return self.ouvrir_affichages()

    def charger_reseau(self):
        args = self.args
        print("Chargement du reseau...")
        clf = Classifieur(args.modele, args.config, args.numero)
        demande = args.groupe.split(",") if args.groupe is not None \
            else GROUPE_DEFAUT
        clf.groupe = {d.strip() for d in demande if d.strip()}
        inconnues = clf.groupe - set(clf.familles)
        if inconnues:
            print("Familles inconnues dans le groupe : %s"
                  % ", ".join(sorted(inconnues)))
            return 1
        seg.regler_echelle(clf.mm_par_px)
        print("  %d familles, entree %dx%d" % (len(clf.familles),
                                               clf.definition, clf.definition))
        print("  seuil %.2f sur %s" % (
            clf.seuil_groupe,
            ", ".join(libelle(d) for d in sorted(clf.groupe)) or "(aucune)"))
        self.clf = clf
        self.memoire = Memoire(clf)
        return 0

    def choisir_seuils(self):
        args = self.args
        # Les seuils decoupent les vignettes : ils doivent etre ceux de la
        # collecte, sans quoi le reseau voit des cadrages inconnus de lui.
        auto = bool(args.seuils_auto)
        if args.lum is not None or args.coul is not None:
            if args.lum is not None:
                seg.SEUIL_L = args.lum
            if args.coul is not None:
                seg.SEUIL_AB = args.coul
            auto = False
            print("Seuils imposes : lum %d, coul %d" % (seg.SEUIL_L, seg.SEUIL_AB))
        elif not auto:
            repris = seuils_de_la_collecte(args.dataset)
            if repris:
                seg.SEUIL_L, seg.SEUIL_AB = repris
                print("Seuils repris de la collecte : lum %d, coul %d"
                      % (seg.SEUIL_L, seg.SEUIL_AB))
            else:
                auto = True
                print("Seuils de la collecte introuvables : calcul automatique.")
        self.seuils_auto = auto

    def ouvrir_camera(self):
        args = self.args
        device = args.device if args.device >= 0 else trouver_device()
        cap, obtenue = ouvrir(device, *DEFINITION)
        print("Camera /dev/video%d en %dx%d" % (device, obtenue[0], obtenue[1]))
        poser_focus(cap, device, args.focus)
        exposer_plateau(cap, device)
        camera = Camera(device)
        _reglages["pose"], _reglages["gain"] = camera.lire()
        print("Pose %d (sur %d-%d), gain %d (sur %d-%d)"
              % (_reglages["pose"], camera.bornes_pose[0], camera.bornes_pose[1],
                 _reglages["gain"], camera.bornes_gain[0], camera.bornes_gain[1]))
        lecteur = LectureCartes(self.clf.mm_par_px)
        if lecteur.actif:
            print("Lecture des cartes : %d noms connus" % len(lecteur.noms))
        else:
            print("Lecture des cartes indisponible (pytesseract absent) :")
            print("   sudo apt install -y tesseract-ocr")
            print("   python3 -m pip install pytesseract")

        self.camera, self.lecteur = camera, lecteur
        self.reglage_auto = Auto(camera.bornes_pose, camera.bornes_gain)
        self.flux = Flux(cap)
        self.flux.attendre(8)

    def ouvrir_affichages(self):
        args = self.args
        if args.sans_serveur and not args.hdmi:
            print("Ni page web ni ecran : il n'y aurait aucun retour.")
            print("Ajoute --hdmi, ou retire --sans-serveur.")
            return 2

        if args.sans_serveur:
            print("Page web desactivee.")
        else:
            serveur = ThreadingHTTPServer(("0.0.0.0", args.port), Page)
            threading.Thread(target=serveur.serve_forever, daemon=True).start()
            print("Retour : http://<carte>:%d" % args.port)
        if args.hdmi:
            print("Affichage sur l'ecran de la carte. Touches :")
            print("   q ou Echap : quitter      f : reprendre le fond")
            print("   + / -      : pose         g / b : gain")
            print("   l / m      : seuil lum    c / v : seuil couleur")
            print("   a          : reglage automatique, en marche ou coupe")
            print("   clic dans un cadre : montrer ou cacher sa description")
        return 0

    # ------------------------------------------------------------- ecran

    def montrer_hdmi(self, vue):
        """Affiche dans la fenetre, avec la barre de boutons."""
        dessiner_boutons(vue)
        if not self.fenetre_ouverte:
            ouvrir_fenetre(vue.shape[:2], not self.args.fenetre)
            self.fenetre_ouverte = True
        cv2.imshow(TITRE, vue)

    def montrer(self, img, resultats, ms_seg, ms_ia, alerte):
        """Annote et affiche. Rend True s'il faut quitter."""
        vue = annoter(img, resultats, ms_seg, ms_ia, _etat[0],
                      reserve_haut=self.hauteur_barre)
        if alerte:
            bandeau_alerte(vue, alerte)
        # La page web a ses propres boutons en HTML : si on dessinait les
        # boutons natifs dans l'image, ils y apparaitraient en double, et
        # inertes. L'image servie reste donc nue, et seule la copie envoyee
        # a la fenetre porte la barre.
        publier(vue)
        if not self.args.hdmi:
            return False
        self.montrer_hdmi(vue if self.args.sans_serveur else vue.copy())
        self.hauteur_barre = (_boutons[0][1] + _boutons[0][3] + 30
                              if _boutons else 0)
        return traiter_touche(cv2.waitKey(1) & 0xFF)

    def compte_a_rebours(self):
        print()
        print("DEGAGE LE PLATEAU : le fond est pris dans %.0f secondes."
              % ATTENTE_FOND)
        fin, affiche = time.time() + ATTENTE_FOND, None
        while time.time() < fin and not _demande_fond[0] and not _arret[0]:
            reste = int(fin - time.time()) + 1
            if reste != affiche:
                ok, img = self.flux.read()
                if ok:
                    affiche = reste
                    _etat[0] = "fond dans %d s - plateau vide" % reste
                    vue = annoter(img, [], 0, 0, _etat[0])
                    consigne_en_grand(vue, "DEGAGE LE PLATEAU",
                                      "photo du fond dans %d s" % reste)
                    publier(vue)
                    if self.args.hdmi:
                        # La fenetre ne s'ouvrait qu'une fois le fond pris :
                        # lance par l'icone, rien ne disait de degager.
                        self.montrer_hdmi(vue.copy())
            if self.fenetre_ouverte:
                if cv2.waitKey(30) & 0xFF in (ord("q"), 27):
                    _arret[0] = True
            else:
                time.sleep(0.05)

    # -------------------------------------------------------- un tour

    def prendre_fond(self):
        """Photographie le plateau vide, reference de toute la suite."""
        _demande_fond[0] = False
        if _auto[0]:
            # Le plateau est vide : c'est le moment de regler la
            # lumiere, avant de le photographier.
            self.reglage_auto.raz()
            _etat[0] = "auto : reglage de la lumiere"
            for _ in range(20):
                ok, img = self.flux.attendre(3, delai=1.5)
                if not ok or _arret[0]:
                    break
                voulu = self.reglage_auto.avant_fond(
                    img, _reglages["pose"], _reglages["gain"],
                    time.time())
                if not voulu:
                    break
                _reglages["pose"], _reglages["gain"] = self.camera.fixer(
                    voulu.get("pose"), voulu.get("gain"))
        ok, img = self.flux.attendre(4)
        if not ok:
            time.sleep(0.1)
            return
        self.fond = seg.preparer_fond(img)
        if self.seuils_auto:
            poser_seuils(self.flux, self.fond)
        _etat[0] = ("fond pris, seuils lum %d coul %d%s"
                    % (seg.SEUIL_L, seg.SEUIL_AB,
                       "" if self.seuils_auto else " (collecte)"))
        print("  " + _etat[0])
        noter_reglages(img, "fond")

    def appliquer_commandes(self):
        """Boutons et touches en attente. Rend le dernier, pour le journal."""
        regle = None
        while _commandes:
            quoi, sens = _commandes.pop(0)
            if quoi == "auto":
                _auto[0] = not _auto[0]
                self.reglage_auto.raz()
                _etat[0] = ("reglage automatique en marche" if _auto[0]
                            else "reglage manuel")
                regle = "auto " + ("marche" if _auto[0] else "coupe")
                continue
            # Toucher un reglage a la main, c'est vouloir le garder.
            _auto[0] = False
            if quoi == "lum":
                seg.SEUIL_L = int(max(4, min(200, seg.SEUIL_L + 4 * sens)))
                _etat[0] = "seuil lum %d" % seg.SEUIL_L
            elif quoi == "coul":
                seg.SEUIL_AB = int(max(2, min(120, seg.SEUIL_AB + 3 * sens)))
                _etat[0] = "seuil coul %d" % seg.SEUIL_AB
            else:
                pose, gain = self.camera.ajuster(quoi, sens)
                _reglages["pose"], _reglages["gain"] = pose, gain
                _etat[0] = "pose %d, gain %d" % (pose, gain)
                self.flux.attendre(3, delai=1.5)
            regle = "%s%s" % (quoi, "+" if sens > 0 else "-")
        return regle

    def rien_de_neuf(self, numero_img):
        """Vrai si l'image et l'affichage sont ceux du tour precedent."""
        # La camera donne environ quatre images par seconde. Refaire le
        # travail sur une image deja traitee ne change rien au resultat :
        # on ne redessine que si l'affichage a change (bouton survole,
        # description ouverte, carte lue).
        montre = (_auto[0], _etat[0], _dernier_clic[0], _survol[0],
                  sorted(_bascule),
                  [e[1] for e in self.lecteur.memoire], seg.SEUIL_L,
                  seg.SEUIL_AB, id(self.fond))
        if numero_img == self.deja_vue and montre == self.deja_montre:
            return True
        if numero_img != self.deja_vue:
            self.instants = self.instants[-9:] + [time.time()]
            if len(self.instants) > 2:
                _reglages["cadence"] = ((len(self.instants) - 1)
                                        / max(1e-3, self.instants[-1] - self.instants[0]))
        self.deja_vue, self.deja_montre = numero_img, montre
        return False

    def analyser(self, img):
        """Decoupe l'image. Rend (toutes les formes, composants, cartes)."""
        toutes = seg.pieces(img, self.fond)

        # Les cartes d'abord : tout ce qui tombe dans l'une d'elles est
        # imprime dessus, donc jamais un composant pose sur le plateau.
        # Le logo WE, en particulier, ressort volontiers comme une
        # piece a part entiere.
        emprises = []
        for q in toutes:
            if q.motif.startswith("trop grosse"):
                d = getattr(q, "dims", None)
                c = getattr(q, "centre", None)
                if d and c:
                    emprises.append(cv2.boxPoints((c, d, float(q.angle))))

        def dans_une_carte(piece):
            c = getattr(piece, "centre", None)
            if not c:
                x, y, l, h = piece.boite
                c = (x + l / 2.0, y + h / 2.0)
            for poly in emprises:
                if cv2.pointPolygonTest(np.float32(poly),
                                        (float(c[0]), float(c[1])),
                                        False) >= 0:
                    return True
            return False

        trouvees, cartes, masquees = [], [], 0
        for q in toutes:
            if q.valide:
                if dans_une_carte(q):
                    masquees += 1
                    continue
                trouvees.append(q)
            elif q.motif.startswith("trop grosse"):
                # Candidate carte : trop grande pour un composant, ce
                # qui est precisement ce qu'on attend d'une carte.
                ok, petit, grand, part = mesure_carte(
                    img, q, self.clf.mm_par_px)
                cartes.append((q, ok, petit, grand, part))
        _reglages["masquees"] = masquees
        return toutes, trouvees, cartes

    def regler_seul(self, img, toutes):
        """Mode AUTO. Rend l'alerte a afficher, ou None."""
        voulu = self.reglage_auto.pas(img, self.fond, [q.boite for q in toutes],
                                 _reglages["pose"], _reglages["gain"],
                                 time.time())
        alerte = self.reglage_auto.alerte()
        if "lum" in voulu:
            seg.SEUIL_L, seg.SEUIL_AB = voulu["lum"], voulu["coul"]
        if "pose" in voulu or "gain" in voulu:
            _reglages["pose"], _reglages["gain"] = self.camera.fixer(
                voulu.get("pose"), voulu.get("gain"))
            self.flux.attendre(3, delai=1.5)
        if voulu:
            _etat[0] = "auto : " + ", ".join(
                "%s %d" % kv for kv in voulu.items())
            noter_reglages(img, "auto " + "+".join(voulu))
        return alerte

    def etiqueter(self, img, trouvees, probas, cartes):
        """Les cadres a dessiner. Met aussi a jour les zones cliquables."""
        resultats = []
        zones = []

        def avec_description(boite, titre, couleur, detail, serie,
                             defaut=True):
            """Ajoute un cadre, sa description, et le rend cliquable.

            `defaut` dit si la description se montre d'elle-meme : vrai
            pour une carte, faux pour un composant physique, qu'elle
            recouvrirait au milieu du plateau.
            """
            zones.append((boite, serie, defaut))
            texte = ""
            if serie and defaut != (serie in _bascule):
                # Trois familles portent le nom imprime et non la
                # serie du catalogue (MagI3C-FDSM, WR-CIRCM, WR-DC).
                texte = self.lecteur.description(
                    self.lecteur.alias.get(serie, serie))
            resultats.append((boite, titre, couleur, detail, texte))

        for q, proba in zip(trouvees, probas):
            x, y, l, h = q.boite
            grand_mm = max(l, h) * self.clf.mm_par_px
            texte, couleur, detail, serie = self.clf.juger(proba, grand_mm)
            avec_description(q.boite, texte, couleur, detail, serie,
                             defaut=False)

        for q, ok, petit, grand, part in cartes:
            if not ok:
                resultats.append((q.boite, "trop grand", ROUGE,
                                  "%.0f x %.0f mm, %.0f%% de rouge"
                                  % (petit, grand, 100 * part)))
                continue
            nom, texte, score, famille = self.lecteur.lire(img, q)
            if nom:
                avec_description(q.boite, nom, BLEU,
                                 "carte Wurth, lecture sure a %.0f%%"
                                 % (100 * score), nom)
            elif famille:
                # Deux series se disputent la lecture : on annonce ce
                # qu'elles ont en commun plutot que d'en choisir une.
                resultats.append((q.boite, famille + "...", ORANGE,
                                  "famille probable, serie incertaine",
                                  ""))
            elif score < 0:
                resultats.append((q.boite, "CARTE", BLEU, "lecture..."))
            elif texte:
                # Lu, mais aucun nom du catalogue n'est assez proche :
                # on montre ce qui a ete lu plutot qu'un nom invente.
                resultats.append((q.boite, "CARTE", ORANGE,
                                  "lu : %s (non reconnu)" % texte))
            else:
                resultats.append((q.boite, "CARTE", BLEU,
                                  "%.0f x %.0f mm, nom illisible"
                                  % (petit, grand)))

        # Le clic arrive entre deux images : il lui faut les cadres de celle
        # qui est a l'ecran.
        _zones[:] = zones
        return resultats

    def tour(self):
        """Un tour de boucle. Rend True s'il faut quitter."""
        if self.fond is None or _demande_fond[0]:
            self.prendre_fond()
            if self.fond is None:
                return False                    # pas d'image : on reessaie
        regle = self.appliquer_commandes()

        numero_img, img = self.flux.derniere()
        if img is None:
            time.sleep(0.05)
            return False
        if self.rien_de_neuf(numero_img):
            if self.fenetre_ouverte:
                return traiter_touche(cv2.waitKey(15) & 0xFF)
            time.sleep(0.01)
            return False
        if regle:
            noter_reglages(img, regle)

        # Part de pixels satures : le seul chiffre qui dise si l'image
        # est brulee. Mesure sur une vignette, l'image pleine coute cher.
        petite = img[::8, ::8]
        _reglages["brules"] = float(100.0 * np.mean(petite.max(axis=2) >= 254))

        t0 = time.time()
        toutes, trouvees, cartes = self.analyser(img)
        t1 = time.time()
        probas = self.memoire.classer(img, trouvees)
        t2 = time.time()
        alerte = self.regler_seul(img, toutes) if _auto[0] else None
        resultats = self.etiqueter(img, trouvees, probas, cartes)
        return self.montrer(img, resultats, int(1000 * (t1 - t0)),
                            int(1000 * (t2 - t1)), alerte)

    def tourner(self):
        try:
            self.compte_a_rebours()
            while not _arret[0]:
                if self.tour():
                    break
                if _arret[0]:
                    print("\nArret demande depuis la page.")
        except KeyboardInterrupt:
            print("\nArret.")
        finally:
            self.flux.arreter()
            self.flux.release()
            if self.fenetre_ouverte:
                cv2.destroyAllWindows()
                cv2.waitKey(1)


def main():
    trieur = Trieur(lire_options())
    code = trieur.demarrer()
    if code:
        return code
    trieur.tourner()
    return 0


if __name__ == "__main__":
    sys.exit(main())
