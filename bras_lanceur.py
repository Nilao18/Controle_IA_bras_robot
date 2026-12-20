#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Fenetre de lancement des demonstrations, pour l'UNO Q.

Lance par une icone du bureau : aucune ligne de commande le jour de la
demonstration. Meme idee que genio_lanceur.py sur la branche `genio`, mais
en Tkinter plutot qu'en GTK 4 -- l'UNO Q tourne sous XFCE et X11, et
Tkinter y est deja present.

    python3 bras_lanceur.py              # choix bras ou trieur
    python3 bras_lanceur.py --trieur     # ouvre directement sur le trieur

Ce que l'ecran HDMI montre, et ce qui se choisit :

  - le retour camera et les donnees y sont TOUJOURS, c'est l'affichage
    natif de bras_main ;
  - le simulateur 3D est en plus, et au choix. Il vit dans la page web, pas
    dans l'affichage natif : l'afficher demande donc un navigateur. Quand
    il est demande, la dalle est partagee en deux -- retour camera en haut,
    simulateur en bas -- parce que deux fenetres plein ecran ne tiennent
    pas sur un seul ecran.

Les journaux vont dans ~/bras_lanceur.log et ~/trieur_lanceur.log : une
icone n'a pas de terminal, et sans journal une erreur de demarrage ne
laisse aucune trace.
"""

import argparse
import os
import re
import signal
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

RACINE = os.path.dirname(os.path.abspath(__file__))
PYTHON = os.path.expanduser("~/hand_env/bin/python3")
CHROMIUM = "/usr/bin/chromium"

JOURNAL_BRAS = os.path.expanduser("~/bras_lanceur.log")
JOURNAL_TRIEUR = os.path.expanduser("~/trieur_lanceur.log")

PORT_BRAS = 8080
PORT_TRIEUR = 8082

FOND = "#1b1b1b"
TEXTE = "#e8e8e8"
ACCENT = "#22bb77"


def taille_ecran():
    """(largeur, hauteur) de la dalle, par xrandr puis par Tk en secours."""
    try:
        sortie = subprocess.run(["xrandr", "--current"], capture_output=True,
                                text=True, timeout=5).stdout
        m = re.search(r"connected\s+(?:primary\s+)?(\d+)x(\d+)", sortie)
        if m:
            return int(m.group(1)), int(m.group(2))
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        r = tk.Tk()
        t = (r.winfo_screenwidth(), r.winfo_screenheight())
        r.destroy()
        return t
    except tk.TclError:
        return 1080, 1920


def tourner_journal(chemin):
    """Garde le journal precedent en .1 : un plantage s'examine apres coup."""
    try:
        if os.path.exists(chemin):
            os.replace(chemin, chemin + ".1")
    except OSError:
        pass


class Lanceur:
    """Demarre les programmes et s'assure qu'ils s'arretent ensemble."""

    def __init__(self):
        self.processus = []

    @staticmethod
    def liberer(motifs):
        """Arrete une instance restee en place.

        Sans cela, la camera est encore tenue par le programme precedent et
        le nouveau s'arrete sur « aucune camera exploitable » -- ce qui ne
        ressemble en rien a la vraie cause.
        """
        for motif in motifs:
            try:
                subprocess.run(["pkill", "-f", motif], check=False,
                               capture_output=True, timeout=5)
            except (OSError, subprocess.SubprocessError):
                pass
        time.sleep(1.5)

    def demarrer(self, commande, journal, env=None):
        tourner_journal(journal)
        f = open(journal, "w", buffering=1)
        f.write("$ %s\n\n" % " ".join(commande))
        f.flush()
        milieu = dict(os.environ)
        milieu.setdefault("DISPLAY", ":0")
        if env:
            milieu.update(env)
        p = subprocess.Popen(commande, stdout=f, stderr=subprocess.STDOUT,
                             cwd=RACINE, env=milieu,
                             start_new_session=True)
        self.processus.append((p, f))
        return p

    def attendre_serveur(self, port, delai=90.0):
        """Vrai des que le port repond. Le simulateur ne s'ouvre qu'apres.

        Ouvrir le navigateur trop tot afficherait une page d'erreur que
        personne ne rechargerait : bras_main met une quinzaine de secondes
        a demarrer, calibration comprise.
        """
        import socket
        fin = time.time() + delai
        while time.time() < fin:
            if any(p.poll() is not None for p, _ in self.processus):
                return False
            with socket.socket() as s:
                s.settimeout(0.5)
                try:
                    s.connect(("127.0.0.1", port))
                    return True
                except OSError:
                    time.sleep(0.4)
        return False

    def vivant(self):
        return any(p.poll() is None for p, _ in self.processus)

    def arreter(self):
        # SIGINT d'abord : bras_main range ses servos et coupe le PWM sur
        # KeyboardInterrupt. Un SIGKILL immediat les laisserait sous couple.
        for p, _ in self.processus:
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                except OSError:
                    pass
        fin = time.time() + 6.0
        while time.time() < fin and self.vivant():
            time.sleep(0.2)
        for p, _ in self.processus:
            if p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except OSError:
                    pass
        for _, f in self.processus:
            try:
                f.close()
            except OSError:
                pass
        self.processus = []


def commande_chromium(url, geometrie=None):
    """Chromium en kiosque sur l'URL donnee.

    Un profil a part evite la fenetre de restauration de session apres un
    arret brutal, et la barre d'information sur le mode automatise.
    """
    base = [
        CHROMIUM, "--kiosk" if not geometrie else "--app=" + url,
        "--user-data-dir=" + os.path.expanduser("~/.chromium-demo"),
        "--no-first-run", "--noerrdialogs", "--disable-infobars",
        "--disable-session-crashed-bubble", "--disable-translate",
        "--overscroll-history-navigation=0", "--check-for-update-interval=31536000",
    ]
    if geometrie:
        x, y, l, h = geometrie
        base += ["--window-position=%d,%d" % (x, y),
                 "--window-size=%d,%d" % (l, h)]
    else:
        base.append(url)
    return base


class Fenetre:
    def __init__(self, onglet_depart="bras"):
        self.lanceur = Lanceur()
        self.racine = tk.Tk()
        self.racine.title("Demonstrateur Wurth")
        self.racine.configure(bg=FOND)
        self.racine.protocol("WM_DELETE_WINDOW", self.fermer)
        self.ecran = taille_ecran()

        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("T.TNotebook", background=FOND, borderwidth=0)
        style.configure("T.TNotebook.Tab", padding=(22, 12),
                        font=("DejaVu Sans", 13))

        self.carnet = ttk.Notebook(self.racine, style="T.TNotebook")
        self.carnet.pack(fill="both", expand=True, padx=14, pady=(14, 6))

        self.page_bras = tk.Frame(self.carnet, bg=FOND)
        self.page_trieur = tk.Frame(self.carnet, bg=FOND)
        self.carnet.add(self.page_bras, text="  Bras robot  ")
        self.carnet.add(self.page_trieur, text="  Trieur  ")
        if onglet_depart == "trieur":
            self.carnet.select(self.page_trieur)

        self._construire_bras()
        self._construire_trieur()

        self.etat = tk.Label(self.racine, text="", bg=FOND, fg="#8fb6d6",
                             font=("DejaVu Sans", 11), anchor="w",
                             wraplength=560, justify="left")
        self.etat.pack(fill="x", padx=18, pady=(0, 12))

        self.racine.update_idletasks()
        l = max(600, self.racine.winfo_reqwidth())
        h = max(430, self.racine.winfo_reqheight())
        x = max(0, (self.ecran[0] - l) // 2)
        y = max(0, (self.ecran[1] - h) // 3)
        self.racine.geometry("%dx%d+%d+%d" % (l, h, x, y))

    # ---------------------------------------------------------- interface
    def _titre(self, parent, texte, sous_titre):
        tk.Label(parent, text=texte, bg=FOND, fg=TEXTE,
                 font=("DejaVu Sans", 19, "bold")).pack(anchor="w",
                                                        padx=18, pady=(18, 2))
        tk.Label(parent, text=sous_titre, bg=FOND, fg="#9a9a9a",
                 font=("DejaVu Sans", 11), justify="left",
                 wraplength=540).pack(anchor="w", padx=18, pady=(0, 14))

    def _case(self, parent, texte, variable, detail=None):
        c = tk.Checkbutton(parent, text=texte, variable=variable, bg=FOND,
                           fg=TEXTE, selectcolor="#333", activebackground=FOND,
                           activeforeground=TEXTE, font=("DejaVu Sans", 13),
                           anchor="w", highlightthickness=0, bd=0)
        c.pack(anchor="w", padx=18, pady=3)
        if detail:
            tk.Label(parent, text=detail, bg=FOND, fg="#8a8a8a",
                     font=("DejaVu Sans", 10), justify="left",
                     wraplength=520).pack(anchor="w", padx=48, pady=(0, 6))
        return c

    def _bouton(self, parent, texte, commande):
        b = tk.Button(parent, text=texte, command=commande, bg=ACCENT,
                      fg="#06250f", activebackground="#19a265",
                      font=("DejaVu Sans", 15, "bold"), relief="flat",
                      padx=26, pady=12, cursor="hand2")
        b.pack(side="left", padx=18, pady=16)
        return b

    def _construire_bras(self):
        p = self.page_bras
        self._titre(p, "Bras robot",
                    "Le retour camera et les donnees s'affichent toujours "
                    "sur l'ecran HDMI.")
        self.v_servos = tk.BooleanVar(value=True)
        self.v_serveur = tk.BooleanVar(value=False)
        # L'ecran HDMI montre une chose ou l'autre, jamais les deux : la
        # page web porte deja le retour camera et les donnees, en plus du
        # simulateur. Les afficher tous les deux revient a composer le
        # meme retour deux fois -- une fois par OpenCV, une fois par le
        # navigateur -- ce que cette carte ne peut pas suivre. C'est le
        # choix que fait genio_lanceur.py depuis le debut.
        self.v_ecran = tk.StringVar(value="natif")   # le seul fluide ici
        self._case(p, "Piloter les servos", self.v_servos,
                   "Decoche pour voir la detection sans faire bouger le bras.")

        tk.Label(p, text="Sur l'ecran HDMI :", bg=FOND, fg="#9ad",
                 font=("DejaVu Sans", 12)).pack(anchor="w", padx=18,
                                                pady=(10, 2))
        for valeur, titre, detail in (
                ("natif", "Retour camera et donnees",
                 "Composition native, la plus legere. Pas de simulateur."),
                ("page", "Page web complete, simulateur 3D compris",
                 "INUTILISABLE sur cette carte : Chromium n'y obtient "
                 "aucune acceleration GPU (le processus GPU meurt, WebGL "
                 "retombe en logiciel) et la detection tombe de 47 a "
                 "168 ms, soit 6 img/s. Mesure le 20/12. Le simulateur se "
                 "regarde depuis le PC, ou il est fluide."),
                ("rien", "Rien",
                 "L'ecran reste au bureau ; tout se regarde depuis le PC.")):
            tk.Radiobutton(p, text=titre, variable=self.v_ecran, value=valeur,
                           bg=FOND, fg=TEXTE, selectcolor="#333",
                           activebackground=FOND, activeforeground=TEXTE,
                           font=("DejaVu Sans", 13), anchor="w",
                           highlightthickness=0, bd=0).pack(anchor="w",
                                                            padx=18, pady=2)
            tk.Label(p, text=detail, bg=FOND, fg="#8a8a8a",
                     font=("DejaVu Sans", 10), justify="left",
                     wraplength=520).pack(anchor="w", padx=48, pady=(0, 4))

        self._case(p, "Page web accessible depuis le PC", self.v_serveur,
                   "http://<carte>:%d — molettes de reglage comprises."
                   % PORT_BRAS)
        barre = tk.Frame(p, bg=FOND)
        barre.pack(fill="x", side="bottom")
        self._bouton(barre, "Lancer le bras", self.lancer_bras)

    def _construire_trieur(self):
        p = self.page_trieur
        self._titre(p, "Trieur de composants",
                    "Reconnait 29 familles Wurth et lit le nom des cartes.")
        self.v_t_hdmi = tk.BooleanVar(value=True)
        self.v_t_serveur = tk.BooleanVar(value=True)
        self.v_t_numero = tk.BooleanVar(value=False)
        self._case(p, "Afficher sur l'ecran HDMI", self.v_t_hdmi,
                   "Fenetre native, sans navigateur. Touches : q pour "
                   "quitter, f pour reprendre le fond.")
        self._case(p, "Page web accessible depuis le PC", self.v_t_serveur,
                   "http://<carte>:%d — les deux affichages peuvent "
                   "cohabiter." % PORT_TRIEUR)
        self._case(p, "Afficher la reference article complete",
                   self.v_t_numero,
                   "Le numero a commander sous le nom de la famille.")
        barre = tk.Frame(p, bg=FOND)
        barre.pack(fill="x", side="bottom")
        self._bouton(barre, "Lancer le trieur", self.lancer_trieur)

    def dire(self, message):
        self.etat.configure(text=message)
        self.racine.update_idletasks()

    # ------------------------------------------------------------ actions
    def lancer_bras(self):
        mode = self.v_ecran.get()
        if mode == "rien" and not self.v_serveur.get():
            self.dire("Coche au moins un affichage : ecran HDMI ou page web.")
            return

        cmd = [PYTHON, os.path.join(RACINE, "bras_main.py")]
        if self.v_servos.get():
            cmd.append("--servos")
        if self.v_serveur.get() or mode == "page":
            cmd.append("--serveur")
        # La composition native est coupee des que la page est affichee :
        # elle porte deja le retour camera et les donnees, et les fabriquer
        # une seconde fois en OpenCV est exactement ce qui ecroulait la
        # cadence a 4 images par seconde.
        if mode != "natif":
            cmd.append("--sans-ecran")

        self.lanceur.liberer(["bras_main.py", "trieur_direct.py",
                              "chromium-demo"])
        self.racine.withdraw()
        self.dire("Demarrage du bras...")
        self.lanceur.demarrer(cmd, JOURNAL_BRAS)

        if mode == "page":
            self.dire("Simulateur sur l'ecran : attendu lent, voir la note.")
            if self.lanceur.attendre_serveur(PORT_BRAS):
                self.lanceur.demarrer(
                    commande_chromium("http://127.0.0.1:%d/" % PORT_BRAS),
                    os.path.expanduser("~/bras_simulateur.log"))
            else:
                self.dire("Le serveur du bras n'a pas repondu : "
                          "voir %s" % JOURNAL_BRAS)
        self.surveiller(JOURNAL_BRAS)

    def lancer_trieur(self):
        if not self.v_t_hdmi.get() and not self.v_t_serveur.get():
            self.dire("Coche au moins un affichage : ecran HDMI ou page web.")
            return
        cmd = [PYTHON, os.path.join(RACINE, "trieur_direct.py")]
        if self.v_t_numero.get():
            cmd.append("--numero")
        if not self.v_t_serveur.get():
            cmd.append("--sans-serveur")
        # Affichage natif, pas de navigateur. Le trieur ne montre qu'une
        # image : un Chromium en plus reclamait 400 a 500 Mio sur les 960
        # disponibles, la carte passait en memoire d'echange et l'image se
        # figeait -- segmentation de 130 a 307 ms, mesure sur la carte.
        if self.v_t_hdmi.get():
            cmd.append("--hdmi")
        self.lanceur.liberer(["trieur_direct.py", "bras_main.py",
                              "chromium-demo"])
        self.racine.withdraw()
        self.dire("Demarrage du trieur...")
        self.lanceur.demarrer(cmd, JOURNAL_TRIEUR)
        self.surveiller(JOURNAL_TRIEUR)

    def surveiller(self, journal):
        """Rend la main quand les programmes s'arretent, d'eux-memes ou non."""
        def guetter():
            while self.lanceur.vivant():
                time.sleep(0.5)
            self.racine.after(0, lambda: self.revenir(journal))
        threading.Thread(target=guetter, daemon=True).start()

    def revenir(self, journal):
        self.lanceur.arreter()
        self.racine.deiconify()
        fin = ""
        try:
            with open(journal) as f:
                lignes = [l.rstrip() for l in f if l.strip()]
            fin = lignes[-1] if lignes else ""
        except OSError:
            pass
        self.dire("Arrete. %s" % (fin[:160] if fin else ""))

    def fermer(self):
        self.lanceur.arreter()
        self.racine.destroy()

    def tourner(self):
        self.racine.mainloop()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--trieur", action="store_true",
                   help="ouvrir directement sur l'onglet du trieur")
    args = p.parse_args()
    os.environ.setdefault("DISPLAY", ":0")
    try:
        Fenetre("trieur" if args.trieur else "bras").tourner()
    except tk.TclError as e:
        print("Pas d'affichage joignable : %s" % e)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
