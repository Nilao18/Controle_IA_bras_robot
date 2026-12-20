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
from trieur_camera import (FOCUS_SERVICE, Flux, ouvrir, regler_exposition,
                           trouver_device)

try:
    import trieur_familles as fam
except ImportError:
    fam = None

PORT = 8082                # 8080 : simulateur du bras, 8081 : cadrage
DEFINITION = (2048, 1536)
ATTENTE_FOND = 5.0         # secondes pour degager le plateau

# Tolerance autour de la plage observee d'une famille, avant de juger la
# taille incoherente avec la prediction. Large a dessein : la segmentation
# ajoute un halo variable, et une piece vue de biais parait plus longue.
TOLERANCE_BASSE = 0.65
TOLERANCE_HAUTE = 1.45

VERT = (60, 220, 60)
ORANGE = (40, 170, 240)
ROUGE = (60, 60, 230)
BLANC = (245, 245, 245)

_derniere = [None]
_etat = ["demarrage"]
_demande_fond = [False]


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
        """(libelle, couleur, detail) pour une piece."""
        ordre = np.argsort(-proba)
        nom = self.familles[ordre[0]]
        score = float(proba[ordre[0]])

        if not (self.plage[0] * TOLERANCE_BASSE <= grand_mm
                <= self.plage[1] * TOLERANCE_HAUTE):
            return "inconnu", ROUGE, "%.0f mm hors catalogue" % grand_mm

        stats = self.par_famille.get(nom)
        if stats:
            bas = stats["grand_mm"]["p02"] * TOLERANCE_BASSE
            haut = stats["grand_mm"]["p98"] * TOLERANCE_HAUTE
            if not (bas <= grand_mm <= haut):
                return ("incertain", ORANGE,
                        "%s ? mais %.0f mm au lieu de %.0f-%.0f"
                        % (libelle(nom), grand_mm, bas, haut))

        if nom in self.groupe and score < self.seuil_groupe:
            return ("incertain", ORANGE, "%s ou %s, %.0f%%"
                    % (libelle(nom), libelle(self.familles[ordre[1]]),
                       100 * score))

        detail = "%.0f%%" % (100 * score)
        if self.montrer_numero:
            ref = numero(nom)
            if ref:
                detail = "%s   %s" % (ref, detail)
        return libelle(nom), VERT, detail


def annoter(img, resultats, ms_seg, ms_ia, etat):
    out = img.copy()
    for (x, y, l, h), texte, couleur, detail in resultats:
        cv2.rectangle(out, (x, y), (x + l, y + h), couleur, 3)
        base = max(y - 10, 28)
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

    bandeau = "%d piece(s)   segmentation %d ms   reseau %d ms   seuils %d/%d" % (
        len(resultats), ms_seg, ms_ia, seg.SEUIL_L, seg.SEUIL_AB)
    H = out.shape[0]
    cv2.rectangle(out, (0, H - 64), (out.shape[1], H), (20, 20, 20), -1)
    cv2.putText(out, bandeau, (14, H - 38), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, BLANC, 2, cv2.LINE_AA)
    cv2.putText(out, etat, (14, H - 12), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (150, 220, 255), 1, cv2.LINE_AA)
    return out


PAGE = b"""<!DOCTYPE html><html><head><meta charset='utf-8'>
<title>trieur</title><style>
body{margin:0;background:#111;color:#ddd;font-family:sans-serif}
#v{display:block;max-width:100vw;max-height:88vh;margin:auto}
#b{position:fixed;top:12px;left:12px;padding:12px 20px;font-size:17px;
border:0;border-radius:6px;background:#2b7;color:#000;cursor:pointer}
#e{position:fixed;top:12px;right:16px;font-size:15px}
</style></head><body>
<button id='b' onclick="fetch('/fond').then(()=>{e.textContent='fond demande'})">
PRENDRE LE FOND (plateau vide)</button>
<span id='e'></span><img id='v'><script>
const v=document.getElementById('v'),e=document.getElementById('e');
function t(){v.src='/image?'+Date.now();}
v.onload=t; v.onerror=()=>setTimeout(t,400); t();
</script></body></html>"""


class Page(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def do_GET(self):
        if self.path.startswith("/fond"):
            _demande_fond[0] = True
            self.send_response(200)
            self.send_header("Content-Length", "2")
            self.end_headers()
            self.wfile.write(b"ok")
            return
        if self.path.startswith("/image"):
            img = _derniere[0]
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


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--modele", default=os.path.expanduser("~/trieur.onnx"))
    p.add_argument("--config", default=os.path.expanduser("~/config_trieur.json"))
    p.add_argument("--device", type=int, default=-1)
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--focus", type=int, default=FOCUS_SERVICE)
    p.add_argument("--numero", action="store_true",
                   help="affiche aussi la reference article complete")
    args = p.parse_args()

    for chemin in (args.modele, args.config):
        if not os.path.isfile(chemin):
            print("Introuvable : %s" % chemin)
            return 1

    print("Chargement du reseau...")
    clf = Classifieur(args.modele, args.config, args.numero)
    seg.regler_echelle(clf.mm_par_px)
    print("  %d familles, entree %dx%d, seuil %.2f sur %s"
          % (len(clf.familles), clf.definition, clf.definition,
             clf.seuil_groupe, ", ".join(sorted(clf.groupe)) or "(aucun)"))

    device = args.device if args.device >= 0 else trouver_device()
    cap, obtenue = ouvrir(device, *DEFINITION)
    print("Camera /dev/video%d en %dx%d" % (device, obtenue[0], obtenue[1]))
    regler_exposition(cap, device)
    flux = Flux(cap)
    flux.attendre(8)

    serveur = ThreadingHTTPServer(("0.0.0.0", args.port), Page)
    threading.Thread(target=serveur.serve_forever, daemon=True).start()
    print("Retour : http://<carte>:%d" % args.port)
    print()
    print("DEGAGE LE PLATEAU : le fond est pris dans %.0f secondes."
          % ATTENTE_FOND)
    for reste in range(int(ATTENTE_FOND), 0, -1):
        _etat[0] = "fond dans %d s - plateau vide" % reste
        ok, img = flux.read()
        if ok:
            _derniere[0] = cv2.imencode(
                ".jpg", annoter(img, [], 0, 0, _etat[0]),
                [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        time.sleep(1.0)

    fond = None
    try:
        while True:
            if fond is None or _demande_fond[0]:
                _demande_fond[0] = False
                ok, img = flux.attendre(4)
                if not ok:
                    time.sleep(0.1)
                    continue
                fond = seg.preparer_fond(img)
                poser_seuils(flux, fond)
                _etat[0] = ("fond pris, seuils lum %d coul %d"
                            % (seg.SEUIL_L, seg.SEUIL_AB))
                print("  " + _etat[0])

            ok, img = flux.read()
            if not ok:
                time.sleep(0.05)
                continue

            t0 = time.time()
            trouvees = [q for q in seg.pieces(img, fond) if q.valide]
            ms_seg = int(1000 * (time.time() - t0))

            t1 = time.time()
            decoupes = [seg.decouper(img, q) for q in trouvees]
            probas = clf.classer(decoupes)
            ms_ia = int(1000 * (time.time() - t1))

            resultats = []
            for q, proba in zip(trouvees, probas):
                x, y, l, h = q.boite
                grand_mm = max(l, h) * clf.mm_par_px
                texte, couleur, detail = clf.juger(proba, grand_mm)
                resultats.append((q.boite, texte, couleur, detail))

            _derniere[0] = cv2.imencode(
                ".jpg", annoter(img, resultats, ms_seg, ms_ia, _etat[0]),
                [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
    except KeyboardInterrupt:
        print("\nArret.")
    finally:
        flux.arreter()
        flux.release()
    return 0


if __name__ == "__main__":
    sys.exit(main())
