#!/usr/bin/env python3
"""Retour camera pour placer la camera au-dessus du plateau, servi en HTTP.

A lancer AVANT collecte_trieur.py. La collecte, elle, ne s'affiche que sur
l'ecran HDMI de la carte ; ici le retour passe par le reseau, pour pouvoir
regler la hauteur de la camera en regardant son PC, les deux mains libres.

  python3 cadrage_plateau.py                  retour simple
  python3 cadrage_plateau.py --plateau 210    avec un plateau de 210 mm de large
  python3 cadrage_plateau.py --point          fait la mise au point au demarrage

Puis ouvrir http://<adresse de la carte>:8081/

CE QUE MONTRE L'IMAGE

- une CROIX au centre : le plateau doit etre centre dessus, sinon on gache
  d'un cote le champ qui manquera de l'autre ;
- un CADRE DE SECURITE a 4 % des bords : la segmentation rejette toute piece
  qui touche le bord de l'image, donc rien d'utile ne doit depasser de ce
  cadre ;
- une GRILLE des tiers, pour juger si la camera est bien perpendiculaire au
  plateau : un plateau rectangulaire vu de biais a des cotes qui ne sont pas
  paralleles aux lignes.

CE QUE DIT LE BANDEAU

La definition reellement obtenue, et - si --plateau est donne - combien de
millimetres par pixel et combien de pixels fera une MLCC 1812, qui est la
plus petite piece de la demo et donc celle qui decide.

Le calcul suppose un champ horizontal de 46 degres, deduit de la calibration
du 16 decembre (fx = 754,7 px en 640 x 480). Pour le VERIFIER sur place :
poser une regle en travers du plateau, lire la largeur reellement visible
d'un bord a l'autre de l'image, et la comparer a la valeur annoncee.
"""

import argparse
import math
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from trieur_camera import (CHAMP_H_DEG, bornes_controle, faire_le_point,
                           hautes_lumieres, lire_controle, ouvrir,
                           regler_exposition, trouver_device, v4l2, vider)

DEFINITION = (2048, 1536)      # la meme que la collecte, sinon on cadre a cote
MLCC_MM = 4.5                  # cote long d'un boitier 1812
PORT = 8081                    # 8080 est pris par le simulateur du bras

_derniere = [None]      # derniere image encodee, partagee avec le serveur


def nettete(img):
    """Variance du laplacien sur le quart le plus detaille de l'image.

    Mesuree par tuiles plutot que globalement : une image surtout vide, ce
    qui est le cas d'un plateau blanc, noierait la zone nette dans la
    moyenne. Ne se compare qu'a elle-meme, a definition constante.
    """
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    h, w = g.shape
    vals = []
    for i in range(4):
        for j in range(4):
            t = g[i * h // 4:(i + 1) * h // 4, j * w // 4:(j + 1) * w // 4]
            vals.append(cv2.Laplacian(t, cv2.CV_64F).var())
    vals.sort()
    k = max(1, len(vals) // 4)
    return float(sum(vals[-k:]) / k)


def distance_estimee(largeur_px, plateau_mm, vu_mm):
    """(mm par pixel, distance camera-plateau en mm) ou (None, None).

    Si la largeur reellement visible a ete mesuree a la regle, elle fait foi
    et le champ n'intervient pas. Sinon on la deduit du champ calibre.
    """
    if vu_mm:
        mm_px = float(vu_mm) / largeur_px
        d = float(vu_mm) / (2.0 * math.tan(math.radians(CHAMP_H_DEG) / 2.0))
        return mm_px, d
    return None, None


def annoter(img, plateau_mm, vu_mm, focus, fps):
    h, w = img.shape[:2]
    c = img.copy()
    blanc, jaune, vert = (255, 255, 255), (0, 200, 255), (0, 220, 0)

    # grille des tiers : un plateau vu de biais n'a pas ses cotes paralleles
    for i in (1, 2):
        cv2.line(c, (w * i // 3, 0), (w * i // 3, h), (70, 70, 70), 1)
        cv2.line(c, (0, h * i // 3), (w, h * i // 3), (70, 70, 70), 1)

    # cadre de securite : la segmentation rejette une piece qui touche le bord
    mx, my = int(w * 0.04), int(h * 0.04)
    cv2.rectangle(c, (mx, my), (w - mx, h - my), jaune, 2)

    # croix centrale
    cx, cy = w // 2, h // 2
    cv2.line(c, (cx - 40, cy), (cx + 40, cy), vert, 2)
    cv2.line(c, (cx, cy - 40), (cx, cy + 40), vert, 2)

    p99, brules = hautes_lumieres(img)
    lignes = ["%d x %d   %.1f img/s   nettete %.0f" % (w, h, fps, nettete(img))]
    if focus is not None:
        lignes[0] += "   focus %d" % focus
    etat = "OK" if p99 <= 245 and brules < 1.0 else "BLANC BRULE"
    lignes.append("blanc : 99e centile %.0f, %.1f %% de pixels satures  -  %s"
                  % (p99, brules, etat))
    mm_px, d = distance_estimee(w, plateau_mm, vu_mm)
    if mm_px is None:
        # pas de mesure a la regle : on annonce ce que le champ calibre donne
        lignes.append("largeur visible inconnue - mesure-la a la regle et"
                      " relance avec --vu <mm>")
        if plateau_mm:
            k = 2.0 * math.tan(math.radians(CHAMP_H_DEG) / 2.0)
            lignes.append("pour un plateau de %d mm : camera a %.0f mm,"
                          " soit %.3f mm/px et MLCC %.0f px"
                          % (plateau_mm, plateau_mm / k, plateau_mm / float(w),
                             MLCC_MM * w / plateau_mm))
    else:
        lignes.append("largeur visible %d mm  ->  %.3f mm/px,"
                      " camera a environ %.0f mm" % (vu_mm, mm_px, d))
        lignes.append("MLCC 1812 : %.0f px de long" % (MLCC_MM / mm_px))
        if plateau_mm:
            tient = "TIENT" if plateau_mm <= vu_mm * 0.92 else "NE TIENT PAS"
            lignes.append("plateau de %d mm : %s dans le cadre de securite"
                          % (plateau_mm, tient))

    y = 34
    for i, t in enumerate(lignes):
        ech = 0.9 if i == 0 else 0.7
        (lw, lh), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, ech, 2)
        cv2.rectangle(c, (10, y - lh - 8), (14 + lw, y + 8), (0, 0, 0), -1)
        cv2.putText(c, t, (12, y), cv2.FONT_HERSHEY_SIMPLEX, ech, blanc, 2)
        y += lh + 18
    return c


class Page(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def do_GET(self):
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
        corps = (b"<!DOCTYPE html><html><head><meta charset='utf-8'>"
                 b"<title>cadrage plateau</title>"
                 b"<style>body{margin:0;background:#111;display:flex;"
                 b"align-items:center;justify-content:center;height:100vh}"
                 b"img{max-width:100vw;max-height:100vh}</style></head>"
                 b"<body><img id='v'><script>"
                 b"function t(){document.getElementById('v').src="
                 b"'/image?'+Date.now();}"
                 b"document.getElementById('v').onload=t;"
                 b"document.getElementById('v').onerror=()=>setTimeout(t,300);"
                 b"t();</script></body></html>")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(corps)))
        self.end_headers()
        self.wfile.write(corps)


def balayer_focus(cap, device, pas=12, mini=None):
    """Parcourt focus_absolute et mesure la nettete, en RELISANT ce qu'on ecrit.

    Deux precautions, chacune payee une fois :

    - RELIRE LA VALEUR. Un balayage qui ne verifie pas que le pilote a
      accepte la consigne ne mesure rien : une courbe plate avec un seul
      point haut ressemble a un objectif qui n'a jamais bouge, et c'est
      exactement ce que c'etait en decembre.
    - MESURER AU CENTRE. Le plateau est quasi vide ; une nettete calculee
      sur toute l'image serait celle du papier. On ne regarde donc que le
      carre central, la ou la consigne demande de poser la piece.
    """
    lo, hi = bornes_controle(device, "focus_absolute") or (200, 860)
    if mini is not None:
        # La plage annoncee par le pilote n'est pas toujours celle que le
        # moteur accepte. Si la nettete monte encore a la borne, l'optimum
        # est peut-etre dessous : on essaie, et la relecture dira si la
        # valeur a ete prise ou ramenee a la borne.
        lo = int(mini)
    print("\n  balayage de la mise au point, %d a %d" % (lo, hi))
    print("  Pose une piece BIEN CONTRASTEE au centre et ne bouge plus.\n")
    print("  %8s %8s %10s" % ("demande", "obtenu", "nettete"))
    resultats, ecarts = [], 0
    for i in range(pas):
        f = lo + (hi - lo) * i // max(1, pas - 1)
        v4l2(device, focus_absolute=f)
        time.sleep(0.6)
        vider(cap, 8)
        ok, img = cap.read()
        if not ok:
            continue
        relu = lire_controle(device, "focus_absolute")
        if relu != f:
            ecarts += 1
        h, w = img.shape[:2]
        centre = img[h // 2 - h // 8:h // 2 + h // 8,
                     w // 2 - w // 8:w // 2 + w // 8]
        g = cv2.cvtColor(centre, cv2.COLOR_BGR2GRAY)
        n = float(cv2.Laplacian(g, cv2.CV_64F).var())
        # On retient la valeur RELUE, pas la demandee : annoncer "plus net a
        # focus = 0" alors que le pilote l'a ramenee a 200 serait un
        # mensonge, et la consigne reecrite plus bas serait fausse.
        resultats.append((relu if relu is not None else f, n))
        print("  %8d %8s %10.1f  %s"
              % (f, "ok" if relu == f else str(relu), n,
                 "#" * min(50, int(n / 2))))
    if not resultats:
        return None
    if ecarts:
        print("\n  ATTENTION : %d valeurs refusees par le pilote. L'objectif"
              " n'a pas bouge comme demande." % ecarts)
    meilleur = max(resultats, key=lambda x: x[1])
    pire = min(r[1] for r in resultats)
    print("\n  plus net a focus_absolute = %d (nettete %.1f, la plus floue"
          " %.1f)" % (meilleur[0], meilleur[1], pire))
    if meilleur[0] <= 210:
        print("  Optimum sur la butee basse, qui correspond a 20 cm : c'est")
        print("  la plus grande distance que ce module macro sait mettre au")
        print("  point. C'est NORMAL a 19-20 cm de hauteur, et sans")
        print("  consequence tant que l'image est nette - seule l'image en")
        print("  juge, pas la position du pic. Si elle est molle, en")
        print("  revanche, DESCENDS la camera : elle est trop loin.")
    if meilleur[1] < 3 * max(pire, 0.1):
        print("  COURBE TROP PLATE : la mise au point ne change presque rien.")
        print("  Soit l'objectif ne bouge pas, soit le flou vient d'ailleurs")
        print("  - verifie qu'il ne reste pas un film de protection dessus.")
    v4l2(device, focus_absolute=meilleur[0])
    vider(cap, 8)
    return meilleur[0]


def principal(a):
    device = a.device if a.device >= 0 else trouver_device()
    definition = tuple(int(v) for v in a.definition.lower().split("x"))
    cap, obtenue = ouvrir(device, *definition)

    # L'EXPOSITION D'ABORD. La camera est en manuel ; sans cette etape elle
    # garde la pose laissee par le programme precedent, et un plateau blanc
    # vu avec la pose du pilotage du bras est entierement brule.
    if a.exposition:
        v4l2(device, exposure_time_absolute=a.exposition)
        print("exposition imposee a %d" % a.exposition)
    else:
        regler_exposition(cap, device, cible=a.blanc, pose_max=a.pose_max)

    focus = lire_controle(device, "focus_absolute")
    if a.balayage:
        focus = balayer_focus(cap, device, a.pas, a.focus_min) or focus
    elif a.point:
        print("mise au point : pose une piece au centre, ne bouge plus...")
        focus = faire_le_point(cap, device)
        print("focus fige a %s" % focus)

    serveur = ThreadingHTTPServer(("0.0.0.0", a.port), Page)
    threading.Thread(target=serveur.serve_forever, daemon=True).start()
    print("\n  retour camera : http://<adresse de la carte>:%d/" % a.port)
    print("  %d x %d, champ horizontal suppose %.0f deg" % (obtenue + (CHAMP_H_DEG,)))
    k = 2.0 * math.tan(math.radians(CHAMP_H_DEG) / 2.0)
    print("\n  %8s %10s %10s %10s %10s"
          % ("distance", "largeur", "hauteur", "mm/px", "MLCC 1812"))
    for d in (250, 300, 350, 400, 450):
        l = k * d
        print("  %6d mm %7.0f mm %7.0f mm %9.3f %7.0f px"
              % (d, l, l * 3 / 4, l / obtenue[0], MLCC_MM * obtenue[0] / l))
    print("\n  Ctrl+C pour arreter.\n")

    t0, n, fps = time.time(), 0, 0.0
    try:
        while True:
            ok, img = cap.read()
            if not ok:
                continue
            n += 1
            if time.time() - t0 >= 1.0:
                fps, n, t0 = n / (time.time() - t0), 0, time.time()
            vue = annoter(img, a.plateau, a.vu, focus, fps)
            if max(vue.shape[:2]) > 1280:
                ech = 1280.0 / vue.shape[1]
                vue = cv2.resize(vue, None, fx=ech, fy=ech,
                                 interpolation=cv2.INTER_AREA)
            ok, jpg = cv2.imencode(".jpg", vue, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                _derniere[0] = jpg.tobytes()
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--device", type=int, default=-1,
                   help="/dev/videoN ; -1 = detection automatique")
    p.add_argument("--definition", default="%dx%d" % DEFINITION,
                   help="la meme que la collecte (defaut %dx%d)" % DEFINITION)
    p.add_argument("--plateau", type=float, default=0,
                   help="largeur du plateau en mm, pour dire s'il tient")
    p.add_argument("--vu", type=float, default=0,
                   help="largeur reellement visible mesuree a la regle, en mm."
                        " Elle fait foi et donne les vrais mm/px")
    p.add_argument("--exposition", type=int, default=0,
                   help="imposer exposure_time_absolute au lieu de le regler")
    p.add_argument("--blanc", type=float, default=235.0,
                   help="99e centile vise pour le blanc du plateau"
                        " (defaut 235 : franc mais non sature)")
    p.add_argument("--point", action="store_true",
                   help="faire la mise au point au demarrage")
    p.add_argument("--balayage", action="store_true",
                   help="parcourir focus_absolute et garder le plus net."
                        " Pose une piece contrastee au centre d'abord")
    p.add_argument("--pas", type=int, default=12,
                   help="nombre de points du balayage (defaut 12)")
    p.add_argument("--focus-min", type=int, default=None,
                   help="borne basse du balayage, sous celle annoncee par le"
                        " pilote (essayer 0 ou 50)")
    p.add_argument("--pose-max", type=int, default=0,
                   help="plafonner exposure_time_absolute ; le gain prend"
                        " alors le relais")
    p.add_argument("--port", type=int, default=PORT)
    sys.exit(principal(p.parse_args()))
