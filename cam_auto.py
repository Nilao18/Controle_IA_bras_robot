#!/usr/bin/env python3
"""Retour camera en TOUT AUTOMATIQUE, servi en HTTP. Aucune valeur imposee.

Ce script ne regle rien. Il active les automatismes de la camera et la
laisse decider seule de l'exposition, du gain, de la balance des blancs et
de la mise au point. Il se contente de RELIRE ce qu'elle a choisi et de
l'afficher, pour qu'on voie ce dont elle est capable sans intervention.

  python3 cam_auto.py                  2048 x 1536
  python3 cam_auto.py --definition 1920x1080
  python3 cam_auto.py --brut           n'ecrit meme pas les automatismes :
                                       les controles restent a leur defaut,
                                       l'ouverture du peripherique les y
                                       ayant remis

Puis ouvrir http://<adresse de la carte>:8081/
"""

import argparse
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

# Les automatismes, actives et laisses libres. auto_exposure=3 est le mode
# automatique en V4L2 (1 serait le manuel).
AUTOMATISMES = {
    "auto_exposure": 3,
    "white_balance_automatic": 1,
    "focus_automatic_continuous": 1,
}

# Ce qu'on relit pour l'afficher, sans jamais y toucher.
SUIVIS = ("exposure_time_absolute", "gain", "focus_absolute",
          "white_balance_temperature", "brightness", "contrast",
          "exposure_dynamic_framerate", "backlight_compensation")

_derniere = [None]
_valeurs = [{}]
# Maximum de nettete observe depuis le lancement. Sert a TROUVER LA DISTANCE
# DE MISE AU POINT MINIMALE : on eloigne lentement la camera et on regarde
# ou le maximum cesse de monter. Un chiffre instantane ne permet pas ce
# reglage, puisqu'il faut regarder l'ecran et bouger la camera en meme temps.
_record = [0.0]


def v4l2(device, **valeurs):
    if not valeurs:
        return
    arg = ",".join("%s=%d" % (k, int(v)) for k, v in valeurs.items())
    try:
        subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % device,
                        "--set-ctrl=" + arg], check=False, capture_output=True)
    except FileNotFoundError:
        pass


def lire_tout(device, noms):
    """Valeurs courantes de plusieurs controles, en un seul appel."""
    try:
        r = subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % device,
                            "-C", ",".join(noms)], capture_output=True, text=True)
    except FileNotFoundError:
        return {}
    d = {}
    for ligne in r.stdout.splitlines():
        if ":" in ligne:
            cle, _, val = ligne.partition(":")
            try:
                d[cle.strip()] = int(val)
            except ValueError:
                pass
    return d


def trouver_device():
    try:
        from bras_main import trouver_camera
        return trouver_camera(640, 480, bavard=False)
    except Exception:
        return 2


def hautes_lumieres(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)[::4, ::4]
    return float(np.percentile(g, 99)), 100.0 * float((g >= 250).mean())


def nettete_centre(img):
    """Variance du laplacien sur le carre central, la ou on pose la piece.

    Ne se compare qu'a elle-meme, a definition ET a hauteur de camera
    constantes : un objet plus gros dans l'image fait monter ce chiffre
    sans que la mise au point ait change.
    """
    h, w = img.shape[:2]
    c = img[h // 2 - h // 8:h // 2 + h // 8, w // 2 - w // 8:w // 2 + w // 8]
    return float(cv2.Laplacian(cv2.cvtColor(c, cv2.COLOR_BGR2GRAY),
                               cv2.CV_64F).var())


def annoter(img, vals, fps):
    c = img.copy()
    h, w = c.shape[:2]
    p99, brules = hautes_lumieres(img)

    cx, cy = w // 2, h // 2
    cv2.rectangle(c, (cx - w // 8, cy - h // 8), (cx + w // 8, cy + h // 8),
                  (0, 220, 0), 2)

    n = nettete_centre(img)
    if n > _record[0]:
        _record[0] = n
    lignes = [
        "%d x %d   %.1f img/s   nettete centre %.0f   (record %.0f)"
        % (w, h, fps, n, _record[0]),
        "blanc : 99e centile %.0f, %.1f %% de pixels satures" % (p99, brules),
        "pose %s   gain %s   focus %s   blancs %s K" % (
            vals.get("exposure_time_absolute", "?"),
            vals.get("gain", "?"),
            vals.get("focus_absolute", "?"),
            vals.get("white_balance_temperature", "?")),
        "luminosite %s   contraste %s   cadence dynamique %s   contre-jour %s" % (
            vals.get("brightness", "?"), vals.get("contrast", "?"),
            vals.get("exposure_dynamic_framerate", "?"),
            vals.get("backlight_compensation", "?")),
    ]
    y = 34
    for i, t in enumerate(lignes):
        ech = 0.9 if i == 0 else 0.7
        (lw, lh), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, ech, 2)
        cv2.rectangle(c, (10, y - lh - 8), (14 + lw, y + 8), (0, 0, 0), -1)
        cv2.putText(c, t, (12, y), cv2.FONT_HERSHEY_SIMPLEX, ech,
                    (255, 255, 255), 2)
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
                 b"<title>camera, tout automatique</title>"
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


def principal(a):
    device = a.device if a.device >= 0 else trouver_device()
    largeur, hauteur = (int(v) for v in a.definition.lower().split("x"))

    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)
    if not cap.isOpened():
        raise SystemExit("camera /dev/video%d inaccessible" % device)

    # Ouvrir le peripherique remet deja les controles a leur defaut. En
    # --brut on s'arrete la ; sinon on active les automatismes, qui ne sont
    # pas tous actifs par defaut - focus_automatic_continuous vaut 0.
    if not a.brut:
        v4l2(device, **AUTOMATISMES)
    if a.zoom:
        # Recadrage dans le capteur. La question est de savoir s'il recadre
        # dans les 3280 x 2464 natifs AVANT de reduire a la definition
        # demandee - auquel cas il rend la resolution spatiale que la
        # distance fait perdre - ou s'il se contente d'agrandir une image
        # deja reduite, auquel cas il n'apporte rien. Cela se voit : a
        # taille d'affichage egale, un vrai recadrage montre des details
        # que l'agrandissement ne fait que grossir.
        v4l2(device, zoom_absolute=a.zoom)
        print("zoom_absolute = %d" % a.zoom)

    obtenue = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
               int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    print("/dev/video%d  %dx%d demande, %dx%d obtenu"
          % (device, largeur, hauteur, obtenue[0], obtenue[1]))
    print("mode : %s" % ("defauts du pilote, rien ecrit" if a.brut
                         else "automatismes actives, aucune valeur imposee"))

    serveur = ThreadingHTTPServer(("0.0.0.0", a.port), Page)
    threading.Thread(target=serveur.serve_forever, daemon=True).start()
    print("\n  retour camera : http://<adresse de la carte>:%d/" % a.port)
    print("  Ctrl+C pour arreter.\n")

    t0, n, fps, prochain = time.time(), 0, 0.0, 0.0
    try:
        while True:
            ok, img = cap.read()
            if not ok:
                continue
            n += 1
            if time.time() - t0 >= 1.0:
                fps, n, t0 = n / (time.time() - t0), 0, time.time()
            if time.time() > prochain:
                prochain = time.time() + 0.5
                _valeurs[0] = lire_tout(device, SUIVIS)
            vue = annoter(img, _valeurs[0], fps)
            if vue.shape[1] > 1280:
                ech = 1280.0 / vue.shape[1]
                vue = cv2.resize(vue, None, fx=ech, fy=ech,
                                 interpolation=cv2.INTER_AREA)
            ok, jpg = cv2.imencode(".jpg", vue, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                _derniere[0] = jpg.tobytes()
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--device", type=int, default=-1)
    p.add_argument("--definition", default="2048x1536")
    p.add_argument("--zoom", type=int, default=0,
                   help="zoom_absolute, 100 a 500. 100 = pas de recadrage")
    p.add_argument("--brut", action="store_true",
                   help="n'ecrire aucun controle, meme pas les automatismes")
    p.add_argument("--port", type=int, default=8081)
    sys.exit(principal(p.parse_args()))
