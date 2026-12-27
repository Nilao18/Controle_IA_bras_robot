#!/usr/bin/env python3
"""Lanceur du trieur de composants sur la GenioBoard.

Une petite fenetre, une camera deja choisie, un bouton Lancer. Tout ce qui
concerne les processus et la recherche de la camera vient de genio_lanceur.py,
le lanceur du bras, qui n'est pas modifie : il est seulement importe.

Le trieur a son propre environnement, ~/trieur_env, pour ne rien changer a
hand_env, celui de la demo du bras. Journal : ~/trieur_genio.log.

  /usr/bin/python3 genio_trieur.py
"""
import collections
import os
import subprocess
import sys

import gi
gi.require_version("Gtk", "4.0")
from gi.repository import GLib, Gtk  # noqa: E402

from genio_lanceur import DEPOT, _prepare, arreter, cameras  # noqa: E402

PYTHON = os.environ.get("TRIEUR_PYTHON",
                        os.path.expanduser("~/trieur_env/bin/python3"))
PROGRAMME = os.path.join(DEPOT, "trieur_direct.py")
JOURNAL = os.path.expanduser("~/trieur_genio.log")
MAISON = os.path.expanduser("~")
FICHIERS = ("trieur.onnx", "config_trieur.json")

ECRANS = [("Ecran de la carte et page web", ["--hdmi"]),
          ("Ecran de la carte seul", ["--hdmi", "--sans-serveur"]),
          ("Page web seule (port 8082)", [])]


def manques():
    """Ce qui empeche de lancer, en clair. Liste vide si tout est la."""
    m = []
    if not os.path.exists(PYTHON):
        m.append("Environnement ~/trieur_env absent : lancer"
                 " installer_trieur_genio.sh")
    for f in FICHIERS:
        if not os.path.isfile(os.path.join(MAISON, f)):
            m.append("Fichier ~/%s absent : a copier depuis l'UNO Q" % f)
    return m


def fin_journal(n=15):
    try:
        with open(JOURNAL, errors="replace") as f:
            return "".join(collections.deque(f, n)).rstrip()
    except OSError:
        return "(pas de journal)"


class Lanceur(Gtk.Application):
    def __init__(self):
        super().__init__(application_id="fr.genio.trieur.lanceur")
        self.trieur = self.journal = None

    def do_activate(self):
        if getattr(self, "fen", None):
            self.fen.present()
            return
        fen = Gtk.ApplicationWindow(application=self,
                                    title="Trieur - GenioBoard")
        fen.set_default_size(560, -1)
        fen.connect("close-request", self._fermeture)
        g = Gtk.Grid(row_spacing=12, column_spacing=16, margin_top=24,
                     margin_bottom=24, margin_start=24, margin_end=24)

        titre = Gtk.Label(xalign=0)
        titre.set_markup("<span size='x-large' weight='bold'>"
                         "Trieur de composants</span>\n"
                         "Reconnaissance des composants Wurth Elektronik")
        g.attach(titre, 0, 0, 2, 1)

        self.cams, choix = cameras()
        self.camera = Gtk.DropDown.new_from_strings(
            [c[1] for c in self.cams] or ["aucune camera trouvee"])
        self.camera.set_selected(choix)
        g.attach(Gtk.Label(label="Camera", xalign=0), 0, 1, 1, 1)
        g.attach(self.camera, 1, 1, 1, 1)

        self.ecran = Gtk.DropDown.new_from_strings([e[0] for e in ECRANS])
        g.attach(Gtk.Label(label="Affichage", xalign=0), 0, 2, 1, 1)
        g.attach(self.ecran, 1, 2, 1, 1)

        self.etat = Gtk.Label(xalign=0, wrap=True, selectable=True)
        g.attach(self.etat, 0, 3, 2, 1)

        boutons = Gtk.Box(spacing=12, halign=Gtk.Align.END)
        quitter = Gtk.Button(label="Quitter")
        quitter.connect("clicked", lambda b: fen.close())
        lancer = Gtk.Button(label="Lancer")
        lancer.add_css_class("suggested-action")
        lancer.connect("clicked", self._lancer)
        boutons.append(quitter)
        boutons.append(lancer)
        g.attach(boutons, 0, 4, 2, 1)

        fen.set_child(g)
        fen.set_default_widget(lancer)
        self.fen = fen
        absents = manques()
        if absents:
            self.etat.set_text("\n".join(absents))
            lancer.set_sensitive(False)
        fen.present()

    def commande(self):
        cmd = [PYTHON, "-u", PROGRAMME] + ECRANS[self.ecran.get_selected()][1]
        if self.cams:
            cmd += ["--device", str(self.cams[self.camera.get_selected()][0])]
        return cmd

    def _lancer(self, bouton):
        if self.trieur:
            return
        cmd = self.commande()
        if os.path.exists(JOURNAL):
            os.replace(JOURNAL, JOURNAL + ".1")
        self.journal = open(JOURNAL, "w")
        self.journal.write("$ " + " ".join(cmd) + "\n")
        self.journal.flush()
        # La fenetre OpenCV du paquet pip ne parle que X11 : sous GNOME
        # Wayland, elle passe par XWayland.
        env = dict(os.environ, QT_QPA_PLATFORM="xcb")
        tous = set(range(os.cpu_count() or 1))
        self.trieur = subprocess.Popen(
            cmd, cwd=DEPOT, env=env, stdout=self.journal,
            stderr=subprocess.STDOUT, start_new_session=True,
            preexec_fn=lambda: _prepare(tous))
        self.etat.set_text("")
        self.fen.set_visible(False)
        GLib.timeout_add(500, self._surveiller)

    def _surveiller(self):
        code = self.trieur.poll()
        if code is None:
            return True
        self.trieur = None
        self.journal.close()
        self.etat.set_text("" if code == 0 else
                           "Le trieur s'est arrete (code %d). Fin de %s :\n\n%s"
                           % (code, JOURNAL, fin_journal()))
        self.fen.set_visible(True)
        self.fen.present()
        return False

    def _fermeture(self, fen):
        arreter(self.trieur)
        return False


if __name__ == "__main__":
    sys.exit(Lanceur().run([sys.argv[0]]))
