#!/usr/bin/env python3
"""Fenetre du simulateur pour la GenioBoard : la page de bras_viewer dans un
WebKit pilote par programme, en plein ecran sans toucher au clavier.

Lancee par genio_lanceur.py, qui lui donne son environnement :
  - LD_LIBRARY_PATH vers la bibliotheque Mali de MediaTek, et
    WEBKIT_DISABLE_SANDBOX_THIS_IS_DANGEROUS=1 pour que le processus de page
    l'atteigne : sans eux, le rendu 3D retombe sur llvmpipe (CPU) ;
  - son affinite (les petits coeurs), heritee par les processus de WebKit.

Interpreteur : le Python du systeme (/usr/bin/python3), qui a GTK 4 et
WebKit 6.0. Pas celui de hand_env, qui ne les a pas.

Sortie : bouton Quitter en haut a droite, ou Echap. F11 bascule le plein
ecran.

  /usr/bin/python3 genio_vue.py --url http://localhost:8080/ --plein-ecran
"""
import argparse
import socket
import sys
import time
from urllib.parse import urlparse

import gi
gi.require_version("Gtk", "4.0")
gi.require_version("WebKit", "6.0")
from gi.repository import GLib, Gtk, WebKit  # noqa: E402

# Le serveur demarre avec bras_main.py, quelques secondes apres cette
# fenetre : tant qu'il ne repond pas, on reessaie a ce rythme.
REESSAI_MS = 700

# Ecran d'attente, affiche des l'ouverture : bras_main.py met ~15 s a
# demarrer (MediaPipe, camera) avant que son serveur reponde, et un ecran
# blanc ressemble a une panne. Memes couleurs que la page, clair ou sombre.
ATTENTE = """<!doctype html><meta charset="utf-8"><style>
:root{--bg:#eceef0;--fg:#16191c;--dim:#5d666e}
@media (prefers-color-scheme:dark){:root{--bg:#14181a;--fg:#e7ecee;--dim:#9aa5ac}}
html,body{margin:0;height:100%;background:var(--bg);color:var(--fg);
 font-family:"IBM Plex Sans",system-ui,sans-serif;display:grid;place-items:center}
div{text-align:center}
h1{font-weight:600;font-size:34px;margin:0 0 14px}
p{color:var(--dim);font-size:18px;margin:6px 0;font-family:"IBM Plex Mono",monospace}
</style><div><h1>Démarrage…</h1>
<p>chargement de MediaPipe et de la caméra</p>
<p id="t">0 s</p></div>
<script>var t0=Date.now();setInterval(function(){
document.getElementById("t").textContent=Math.round((Date.now()-t0)/1000)+" s"},500)
</script>"""


def journal(texte):
    print(time.strftime("%H:%M:%S"), texte, flush=True)


class Vue(Gtk.Application):
    def __init__(self, url, plein_ecran):
        super().__init__(application_id="fr.genio.bras.vue")
        self.url = url
        self.plein_ecran = plein_ecran

    def do_activate(self):
        fen = Gtk.ApplicationWindow(application=self, title="Bras robot")
        fen.set_default_size(1080, 1920)

        vue = WebKit.WebView()
        reglages = vue.get_settings()
        reglages.set_enable_webgl(True)
        reglages.set_hardware_acceleration_policy(
            WebKit.HardwareAccelerationPolicy.ALWAYS)
        vue.connect("load-failed", self._echec)
        vue.connect("load-changed", self._etape)
        vue.connect("web-process-terminated", self._plantage)
        self.derniere_erreur = None
        self.echoue = False
        # Bouton Quitter par-dessus la page, en haut a droite (coin libre de
        # la vue 3D) : sans clavier, c'est la seule sortie. Meme effet
        # qu'Echap : le lanceur arrete bras_main.py et ramene les options.
        quitter = Gtk.Button(label="Quitter", halign=Gtk.Align.END,
                             valign=Gtk.Align.START, margin_top=14,
                             margin_end=14)
        quitter.add_css_class("osd")
        quitter.connect("clicked", lambda b: fen.close())
        superpose = Gtk.Overlay()
        superpose.set_child(vue)
        superpose.add_overlay(quitter)
        fen.set_child(superpose)

        touches = Gtk.EventControllerKey()
        touches.connect("key-pressed", self._touche, fen)
        fen.add_controller(touches)

        if self.plein_ecran:
            fen.fullscreen()
        fen.present()
        self.vue = vue
        # L'ecran d'attente d'abord ; la page seulement quand son serveur
        # accepte les connexions (simple essai de connexion, sans la page).
        vue.load_html(ATTENTE, None)
        if self._sonder():                     # pas encore pret
            GLib.timeout_add(REESSAI_MS, self._sonder)

    def _sonder(self):
        """Vrai (et page lancee) des que le serveur accepte une connexion ;
        sinon faux, et GLib nous rappelle."""
        u = urlparse(self.url)
        try:
            socket.create_connection((u.hostname, u.port or 80),
                                     timeout=0.3).close()
        except OSError:
            return True                        # rappeler
        journal("serveur pret, chargement de la page")
        self.vue.load_uri(self.url)
        return False

    def _echec(self, vue, evenement, uri, erreur):
        self.echoue = True
        # Serveur pas encore la : pas de page d'erreur, on reessaie. Chaque
        # raison nouvelle va au journal (~/bras_genio_vue.log), une fois.
        if erreur.message != self.derniere_erreur:
            self.derniere_erreur = erreur.message
            journal(f"chargement de {uri} impossible : {erreur.message}"
                    " (on reessaie)")
        GLib.timeout_add(REESSAI_MS, self._recharger)
        return True

    def _etape(self, vue, evenement):
        # FINISHED arrive aussi apres un echec : seul un chargement sans
        # echec compte.
        if evenement == WebKit.LoadEvent.STARTED:
            self.echoue = False
        elif evenement == WebKit.LoadEvent.FINISHED and not self.echoue \
                and (vue.get_uri() or "").startswith(self.url) \
                and self.derniere_erreur != "__chargee__":
            self.derniere_erreur = "__chargee__"
            journal(f"page chargee : {vue.get_uri()}")

    def _plantage(self, vue, raison):
        # Le processus de page de WebKit est mort (pilote graphique, bac a
        # sable...) : sans ce message, on ne voit qu'un ecran blanc.
        journal(f"processus de page de WebKit arrete : {raison.value_nick}"
                " (on recharge)")
        self.derniere_erreur = None
        GLib.timeout_add(REESSAI_MS, self._recharger)

    def _recharger(self):
        self.vue.load_uri(self.url)
        return False

    def _touche(self, controleur, cle, code, etat, fen):
        if cle == 0xff1b:                      # Echap
            fen.close()
            return True
        if cle == 0xffc8:                      # F11
            if fen.is_fullscreen():
                fen.unfullscreen()
            else:
                fen.fullscreen()
            return True
        return False


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--url", default="http://localhost:8080/")
    p.add_argument("--plein-ecran", action="store_true")
    a = p.parse_args()
    import os
    journal("simulateur : " + a.url + (" plein ecran" if a.plein_ecran else "")
            + " | LD_LIBRARY_PATH=" + os.environ.get("LD_LIBRARY_PATH", "-")
            + " | coeurs " + ",".join(map(str, sorted(os.sched_getaffinity(0)))))
    return Vue(a.url, a.plein_ecran).run([sys.argv[0]])


if __name__ == "__main__":
    sys.exit(main())
