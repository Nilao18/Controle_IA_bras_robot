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

Touches : Echap ferme, F11 bascule le plein ecran.

  /usr/bin/python3 genio_vue.py --url http://localhost:8080/ --plein-ecran
"""
import argparse
import sys

import gi
gi.require_version("Gtk", "4.0")
gi.require_version("WebKit", "6.0")
from gi.repository import GLib, Gtk, WebKit  # noqa: E402

# Le serveur demarre avec bras_main.py, quelques secondes apres cette
# fenetre : tant qu'il ne repond pas, on reessaie a ce rythme.
REESSAI_MS = 700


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
        fen.set_child(vue)

        touches = Gtk.EventControllerKey()
        touches.connect("key-pressed", self._touche, fen)
        fen.add_controller(touches)

        if self.plein_ecran:
            fen.fullscreen()
        fen.present()
        self.vue = vue
        vue.load_uri(self.url)

    def _echec(self, vue, evenement, uri, erreur):
        # Serveur pas encore la : pas de page d'erreur, on reessaie.
        GLib.timeout_add(REESSAI_MS, self._recharger)
        return True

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
    return Vue(a.url, a.plein_ecran).run([sys.argv[0]])


if __name__ == "__main__":
    sys.exit(main())
