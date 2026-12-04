#!/usr/bin/env python3
"""Banc des definitions de la camera (demo B, trieur).

Deux temps :

1. REGLAGE DE LA NETTETE, avec retour camera dans le navigateur. Le panneau
   affiche la nettete de la zone centrale (variance du laplacien) et le
   meilleur score atteint : on tourne la bague jusqu'au maximum, en
   repassant le pic pour le reconnaitre. Une loupe montre le centre au
   pixel pres. La nettete ne se compare qu'a definition et scene egales.

2. MESURE, au bouton : la MEME scene immobile est capturee dans chaque
   definition MJPG, pour savoir si les grandes definitions portent vraiment
   plus de detail que le 640 x 480 -- beaucoup de cameras USB annoncent du
   1080p interpole.

   Indice de detail : on reduit l'image a 640 de large puis on la remet a
   sa taille. Ce que cet aller-retour efface est le detail que le 640 ne
   peut pas porter. Indice seulement : le verdict se fait sur les images.

Usage (bras_main arrete : la camera ne s'ouvre qu'une fois) :
    python3 ~/capture_definitions.py              # retour camera, port 8080
    python3 ~/capture_definitions.py --direct     # mesure seule, sans vue

Scene conseillee : un reglet et quelques composants sur fond blanc, camera
au-dessus a la hauteur prevue, rien ne bouge pendant la mesure.
"""

import argparse
import json
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

DEFINITIONS = [(1920, 1080), (1280, 720), (640, 480)]
ZONE = 0.30            # cote de la zone centrale mesuree, en fraction du cadre
LOUPE = (480, 360)     # taille de la loupe, pixels natifs
PERIODE_VUE_S = 0.2    # encodage JPEG limite a 5 vues par seconde


# ---------------------------------------------------------------- mesures

def ouvrir(device, largeur, hauteur):
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)
    cap.set(cv2.CAP_PROP_FPS, 30)
    if not cap.isOpened():
        raise SystemExit(f"camera /dev/video{device} inaccessible")
    return cap


def capturer(device, largeur, hauteur, attente_s, moyenne):
    """Laisse l'exposition se poser, puis moyenne quelques images
    pour que le bruit du capteur ne passe pas pour du detail."""
    cap = ouvrir(device, largeur, hauteur)
    t0 = time.monotonic()
    while time.monotonic() - t0 < attente_s:
        cap.read()
    images = []
    while len(images) < moyenne:
        ok, img = cap.read()
        if ok:
            images.append(img.astype(np.float32))
    cap.release()
    return np.mean(images, axis=0)


def detail_au_dela_de_640(img):
    """Ecart moyen (niveaux de gris, 0-255) entre l'image et son
    aller-retour par 640 de large. ~0 : aucune information en plus."""
    gris = cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_BGR2GRAY).astype(np.float32)
    h, w = gris.shape
    if w <= 640:
        return 0.0
    petit = cv2.resize(gris, (640, round(h * 640 / w)), interpolation=cv2.INTER_AREA)
    retour = cv2.resize(petit, (w, h), interpolation=cv2.INTER_CUBIC)
    return float(np.mean(np.abs(gris - retour)))


def zone_centrale(img, fraction=ZONE):
    h, w = img.shape[:2]
    c = int(min(w, h) * fraction)
    x0, y0 = (w - c) // 2, (h - c) // 2
    return img[y0:y0 + c, x0:x0 + c], (x0, y0, c)


def nettete(img, fraction=None):
    """Variance du laplacien, a la taille native, sur l'image entiere
    ou sur la zone centrale."""
    if fraction is not None:
        img, _ = zone_centrale(img, fraction)
    gris = cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gris, cv2.CV_64F).var())


def mesurer(device, dossier, attente_s, moyenne, dire=print):
    os.makedirs(dossier, exist_ok=True)
    lignes = [f"{'demandee':>11}  {'obtenue':>11}  {'detail>640':>10}  "
              f"{'nettete':>8}  {'centre':>8}  fichier"]
    dire(lignes[0])
    for largeur, hauteur in DEFINITIONS:
        img = capturer(device, largeur, hauteur, attente_s, moyenne)
        h, w = img.shape[:2]
        chemin = os.path.join(dossier, f"def_{w}x{h}.png")
        cv2.imwrite(chemin, img.astype(np.uint8))
        ligne = (f"{largeur:>5}x{hauteur:<5}  {w:>5}x{h:<5}  "
                 f"{detail_au_dela_de_640(img):>10.2f}  {nettete(img):>8.1f}  "
                 f"{nettete(img, ZONE):>8.1f}  {chemin}")
        lignes.append(ligne)
        dire(ligne)
    dire("'detail>640' et les nettetes ne se comparent qu'entre definitions,")
    dire("sur la meme scene. Le verdict se fait en regardant les images.")
    return lignes


def commandes_focus(device):
    """Ce que la camera expose comme reglage de mise au point. Rien :
    objectif a bague (ou fixe). focus_automatic : l'autofocus decide."""
    try:
        sortie = subprocess.run(["v4l2-ctl", "-d", f"/dev/video{device}",
                                 "--list-ctrls"], capture_output=True,
                                text=True, timeout=3).stdout
    except Exception:
        return ["v4l2-ctl indisponible"]
    lignes = [l.strip() for l in sortie.splitlines() if "focus" in l.lower()]
    return lignes or ["aucun reglage de mise au point expose par la camera"]


# ---------------------------------------------------------------- vue

PAGE = b"""<!doctype html><html><head><meta charset="utf-8">
<title>nettete et definitions</title>
<style>
body{background:#111;color:#eee;font:14px system-ui;margin:0;padding:10px}
.l{display:flex;gap:10px;flex-wrap:wrap;align-items:flex-start}
img{display:block;max-width:100%;border:1px solid #333}
#vue{width:960px}
#p{min-width:320px;font:13px ui-monospace,monospace}
#n{font:700 40px ui-monospace,monospace}
.b{height:14px;background:#333;margin:6px 0}
#barre{height:100%;background:#4c8}
button{font:600 14px system-ui;padding:8px 12px;margin:4px 4px 0 0;
background:#234;color:#eee;border:1px solid #456;cursor:pointer}
button.on{background:#4c8;color:#111}
pre{white-space:pre-wrap;margin:8px 0 0}
</style></head><body><div class="l">
<img id="vue" src="vue.jpg">
<div id="p">
 <div>nettete du centre (cadre vert)</div>
 <div id="n">-</div>
 <div class="b"><div id="barre" style="width:0"></div></div>
 <div id="m">max -</div>
 <div id="defs"></div>
 <button onclick="cmd('raz=1')">remettre le max a zero</button>
 <button onclick="cmd('mesurer=1')" id="go">lancer la mesure</button>
 <pre id="t"></pre>
 <div>loupe : centre, pixels natifs</div>
 <img id="loupe" src="loupe.jpg">
</div></div>
<script>
var DEFS=["1920x1080","1280x720","640x480"];
function cmd(q){fetch("cmd?"+q,{cache:"no-store"});}
document.getElementById("defs").innerHTML=DEFS.map(function(d){
 return '<button id="d'+d+'" onclick="cmd(\\'def='+d+'\\')">'+d+'</button>';}).join("");
function rafraichir(id,url){var i=new Image();i.src=url+"?"+Date.now();
 (i.decode?i.decode():Promise.resolve()).then(function(){
  document.getElementById(id).src=i.src;}).catch(function(){});}
setInterval(function(){
 rafraichir("vue","vue.jpg"); rafraichir("loupe","loupe.jpg");
 fetch("etat",{cache:"no-store"}).then(function(r){return r.json();}).then(function(e){
  document.getElementById("n").textContent=e.nettete.toFixed(1);
  document.getElementById("m").textContent="max "+e.max.toFixed(1)+
   "   ("+(e.max>0?Math.round(100*e.nettete/e.max):0)+" % du max)";
  document.getElementById("barre").style.width=
   (e.max>0?Math.min(100,100*e.nettete/e.max):0)+"%";
  DEFS.forEach(function(d){document.getElementById("d"+d).className=
   d==e.definition?"on":"";});
  document.getElementById("go").disabled=e.occupe;
  document.getElementById("t").textContent=e.texte;
 }).catch(function(){});
},250);
</script></body></html>"""


class Etat:
    def __init__(self, definition):
        self.verrou = threading.Lock()
        self.vue = b""
        self.loupe = b""
        self.nettete = 0.0
        self.max = 0.0
        self.definition = definition
        self.demande_def = None
        self.demande_mesure = False
        self.occupe = False
        self.texte = ""

    def json(self):
        with self.verrou:
            return json.dumps({
                "nettete": self.nettete, "max": self.max,
                "definition": "%dx%d" % self.definition,
                "occupe": self.occupe, "texte": self.texte}).encode()


def serveur(etat, port):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def do_GET(self):
            chemin, _, requete = self.path.partition("?")
            t = "image/jpeg"
            if chemin == "/vue.jpg":
                with etat.verrou:
                    corps = etat.vue
            elif chemin == "/loupe.jpg":
                with etat.verrou:
                    corps = etat.loupe
            elif chemin == "/etat":
                corps, t = etat.json(), "application/json"
            elif chemin == "/cmd":
                with etat.verrou:
                    for morceau in requete.split("&"):
                        cle, _, val = morceau.partition("=")
                        if cle == "def":
                            w, h = val.split("x")
                            etat.demande_def = (int(w), int(h))
                        elif cle == "raz":
                            etat.max = 0.0
                        elif cle == "mesurer" and not etat.occupe:
                            etat.demande_mesure = True
                corps, t = b"ok", "text/plain"
            else:
                corps, t = PAGE, "text/html; charset=utf-8"
            self.send_response(200)
            self.send_header("Content-Type", t)
            self.send_header("Content-Length", str(len(corps)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(corps)

    s = ThreadingHTTPServer(("0.0.0.0", port), H)
    threading.Thread(target=s.serve_forever, daemon=True).start()


def retour_camera(a):
    etat = Etat((1280, 720))
    serveur(etat, a.port)
    focus = commandes_focus(a.device)
    print("Reglages de mise au point exposes par la camera :")
    for l in focus:
        print("   " + l)
    print(f"\nretour camera : http://<adresse de la carte>:{a.port}/")
    print("Regle la nettete sur la zone verte, puis clique 'lancer la mesure'.")
    print("Ctrl+C pour quitter.\n")
    with etat.verrou:
        etat.texte = "focus camera :\n" + "\n".join(focus)

    cap = ouvrir(a.device, *etat.definition)
    derniere_vue = 0.0
    try:
        while True:
            with etat.verrou:
                demande_def, etat.demande_def = etat.demande_def, None
                demande_mesure, etat.demande_mesure = etat.demande_mesure, False

            if demande_def and demande_def != etat.definition:
                cap.release()
                cap = ouvrir(a.device, *demande_def)
                with etat.verrou:
                    etat.definition = demande_def
                    etat.max = 0.0      # nettete non comparable d'une definition a l'autre

            if demande_mesure:
                cap.release()
                with etat.verrou:
                    etat.occupe = True
                    etat.texte = "mesure en cours, ne touche a rien..."
                lignes = mesurer(a.device, a.dossier, a.attente, a.moyenne)
                with etat.verrou:
                    etat.occupe = False
                    etat.texte = "\n".join(lignes)
                cap = ouvrir(a.device, *etat.definition)

            ok, img = cap.read()
            if not ok:
                continue
            n = nettete(img, ZONE)
            with etat.verrou:
                etat.nettete = n
                etat.max = max(etat.max, n)

            t = time.monotonic()
            if t - derniere_vue < PERIODE_VUE_S:
                continue
            derniere_vue = t
            _, (x0, y0, c) = zone_centrale(img)
            vue = img.copy()
            cv2.rectangle(vue, (x0, y0), (x0 + c, y0 + c), (0, 220, 0), 2)
            h, w = vue.shape[:2]
            if w > 960:
                vue = cv2.resize(vue, (960, round(h * 960 / w)),
                                 interpolation=cv2.INTER_AREA)
            lw, lh = LOUPE
            cx, cy = w // 2, h // 2
            loupe = img[max(0, cy - lh // 2):cy + lh // 2,
                        max(0, cx - lw // 2):cx + lw // 2]
            jv = cv2.imencode(".jpg", vue, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            jl = cv2.imencode(".jpg", loupe, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()
            with etat.verrou:
                etat.vue, etat.loupe = jv, jl
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--device", type=int, default=0)
    p.add_argument("--dossier", default=os.path.expanduser("~/definitions"))
    p.add_argument("--attente", type=float, default=2.0,
                   help="secondes laissees a l'exposition automatique")
    p.add_argument("--moyenne", type=int, default=8,
                   help="images moyennees par definition")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--direct", action="store_true",
                   help="mesure immediate, sans retour camera")
    a = p.parse_args()
    if a.direct:
        mesurer(a.device, a.dossier, a.attente, a.moyenne)
    else:
        retour_camera(a)


if __name__ == "__main__":
    main()
