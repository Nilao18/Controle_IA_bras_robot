#!/usr/bin/env python3
"""Lanceur de la demo sur la GenioBoard : une fenetre d'options deja reglees
sur la configuration validee le 9 decembre 2026, et un bouton Lancer.

Lancer demarre bras_main.py (journal dans ~/bras_genio.log, faute de
terminal) puis genio_vue.py, le simulateur en plein ecran. Echap dans le
simulateur ferme les deux et ramene cette fenetre. Si bras_main.py s'arrete
seul, la fenetre revient avec la fin de son journal.

Ce que la configuration par defaut doit a chaque option, mesure le 9/12 :
  - rendu 3D sur le GPU Mali : Firefox en snap dessinait sur le CPU
    (llvmpipe), detection 36-42 ms au lieu de 12-13 ;
  - navigateur sur les petits coeurs : MediaPipe garde les deux A78,
    46,7 img/s et detection 15-16 ms au lieu de 20-22.

Interpreteur : le Python du systeme (/usr/bin/python3), qui a GTK 4.
bras_main.py, lui, tourne dans ~/hand_env.

  /usr/bin/python3 genio_lanceur.py
"""
import collections
import glob
import os
import re
import signal
import subprocess
import sys
import time

import gi
gi.require_version("Gtk", "4.0")
from gi.repository import GLib, Gtk  # noqa: E402

DEPOT = os.path.dirname(os.path.abspath(__file__))
# Remplacables pour les essais hors carte.
PYTHON_BRAS = os.environ.get("GENIO_PYTHON",
                             os.path.expanduser("~/hand_env/bin/python3"))
PROGRAMME = os.environ.get("GENIO_PROGRAMME",
                           os.path.join(DEPOT, "bras_main.py"))
SYS = os.environ.get("GENIO_SYS", "/sys")
VUE = os.path.join(DEPOT, "genio_vue.py")
JOURNAL = os.path.expanduser("~/bras_genio.log")
JOURNAL_VUE = os.path.expanduser("~/bras_genio_vue.log")
PORT = 8080
ATTENTE_PAGE_S = 90

# La bibliotheque Mali de MediaTek est installee a l'ecart : rien ne la
# charge sans ce chemin, et tout retombe sur Mesa, donc sur le CPU.
MALI = "/usr/lib/aarch64-linux-gnu/mt8188/lib"

DISPOSITIONS = [("Portrait", "--portrait"), ("Paysage", "--paysage"),
                ("Suivre l'ecran", None)]

# Modeles de camera : profil de bras_main.py --camera, et reglages qui vont
# avec. La nouvelle (InnoMaker U20CAM-8MP-AF, IMX319) se reconnait a son
# identifiant USB ; pose max 600 est le reglage retenu sur l'UNO Q le 16/12
# contre le flou de bouge (claude/camera-innomaker-reglages.md).
USB_NOUVELLE = "364d:6204"
MODELES = [("Automatique (identifiant USB)", None),
           ("Ancienne : Arducam B0490 (IMX462)", "ancienne"),
           ("Nouvelle : InnoMaker U20CAM (IMX319)", "nouvelle")]
REGLAGES_MODELE = {"ancienne": [], "nouvelle": ["--reglage", "pose_max=600"]}


def cameras(racine=SYS):
    """[(numero, libelle)] des /dev/video, et l'indice a proposer.

    Une camera se reconnait a ce qu'elle est branchee en USB, pas a son nom :
    l'InnoMaker s'appelle "U20CAM-8MP-AF", sans "usb" ni "camera", et le
    choix par le nom tombait sur l'encodeur MediaTek (18/12). Les blocs
    MediaTek (codecs, JPEG, MDP) sont dans le processeur, sans identifiant
    USB. Les numeros changent d'un demarrage a l'autre. Parmi les noeuds
    d'une camera, l'index 0 est le flux d'images, les suivants des
    metadonnees."""
    liste = []
    for chemin in sorted(glob.glob(racine + "/class/video4linux/video*"),
                         key=lambda c: int(c.rsplit("video", 1)[1])):
        n = int(chemin.rsplit("video", 1)[1])
        try:
            nom = open(os.path.join(chemin, "name")).read().strip()
        except OSError:
            nom = "?"
        try:
            idx = int(open(os.path.join(chemin, "index")).read().strip())
        except (OSError, ValueError):
            idx = 0
        liste.append((n, nom, idx, usb_id(n, racine)))
    choix = 0
    for i, (n, nom, idx, usb) in enumerate(liste):
        if idx == 0 and usb:
            choix = i
            break
    else:
        for i, (n, nom, idx, usb) in enumerate(liste):
            if idx == 0 and ("usb" in nom.lower() or "camera" in nom.lower()):
                choix = i
                break
    return [(n, f"/dev/video{n}  {nom}" + (f"  (USB {usb})" if usb else ""))
            for n, nom, idx, usb in liste], choix


def usb_id(n, racine=SYS):
    """'vvvv:pppp' de la camera /dev/videoN, ou None. Le noeud video pointe
    vers une interface USB ; l'identifiant est sur le peripherique parent."""
    dossier = os.path.realpath(
        os.path.join(racine, "class/video4linux", f"video{n}", "device"))
    for d in (dossier, os.path.dirname(dossier)):
        try:
            v = open(os.path.join(d, "idVendor")).read().strip()
            p = open(os.path.join(d, "idProduct")).read().strip()
            return f"{v}:{p}"
        except OSError:
            continue
    return None


def petits_coeurs(racine=SYS):
    """Les coeurs dont la frequence maximale est sous celle des plus
    rapides. Vide si tous se valent : l'option n'a alors pas de sens."""
    freq = {}
    for chemin in glob.glob(
            racine + "/devices/system/cpu/cpu[0-9]*/cpufreq/cpuinfo_max_freq"):
        n = int(re.search(r"/cpu(\d+)/cpufreq/", chemin).group(1))
        try:
            freq[n] = int(open(chemin).read())
        except (OSError, ValueError):
            pass
    if not freq or len(set(freq.values())) < 2:
        return set()
    haut = max(freq.values())
    return {n for n, f in freq.items() if f < haut}


def arreter(proc, delai=5.0, premier=signal.SIGINT):
    """Ctrl+C d'abord, comme a la main ; puis plus fort s'il traine."""
    if proc is None or proc.poll() is not None:
        return
    for sig, attente in ((premier, delai), (signal.SIGTERM, 2.0),
                         (signal.SIGKILL, 1.0)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(attente)
            return
        except subprocess.TimeoutExpired:
            pass


def _prepare(coeurs):
    """Dans l'enfant, avant exec : ses coeurs, et Ctrl+C retabli. Un
    lanceur parti en arriere-plan d'un shell herite d'un SIGINT ignore, que
    l'enfant heriterait a son tour ; arreter() ne pourrait plus l'arreter
    proprement."""
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    os.sched_setaffinity(0, coeurs)


def fin_journal(n=15):
    try:
        with open(JOURNAL, errors="replace") as f:
            return "".join(collections.deque(f, n)).rstrip()
    except OSError:
        return "(pas de journal)"


class Lanceur(Gtk.Application):
    def __init__(self):
        super().__init__(application_id="fr.genio.bras.lanceur")
        self.bras = self.vue = None
        self.journal = self.journal_vue = None

    # -- fenetre ----------------------------------------------------------
    def do_activate(self):
        if getattr(self, "fen", None):
            self.fen.present()
            return
        fen = Gtk.ApplicationWindow(application=self,
                                    title="Bras robot - GenioBoard")
        fen.set_default_size(560, -1)
        fen.connect("close-request", self._fermeture)

        g = Gtk.Grid(row_spacing=12, column_spacing=16, margin_top=24,
                     margin_bottom=24, margin_start=24, margin_end=24)
        ligne = 0

        def etiquette(txt):
            e = Gtk.Label(label=txt, xalign=0)
            return e

        titre = Gtk.Label(xalign=0)
        titre.set_markup("<span size='x-large' weight='bold'>"
                         "Bras robot</span>\n"
                         "Pilotage a la main par MediaPipe")
        g.attach(titre, 0, ligne, 2, 1); ligne += 1

        self.dispo = Gtk.DropDown.new_from_strings([d[0] for d in DISPOSITIONS])
        self.dispo.set_selected(0)
        g.attach(etiquette("Disposition"), 0, ligne, 1, 1)
        g.attach(self.dispo, 1, ligne, 1, 1); ligne += 1

        self.cams, choix = cameras()
        libelles = [c[1] for c in self.cams] or ["aucune camera trouvee"]
        self.camera = Gtk.DropDown.new_from_strings(libelles)
        self.camera.set_selected(choix)
        g.attach(etiquette("Camera"), 0, ligne, 1, 1)
        g.attach(self.camera, 1, ligne, 1, 1); ligne += 1

        self.modele = Gtk.DropDown.new_from_strings([m[0] for m in MODELES])
        self.modele.set_selected(0)
        g.attach(etiquette("Modele de camera"), 0, ligne, 1, 1)
        g.attach(self.modele, 1, ligne, 1, 1); ligne += 1

        self.fils = Gtk.SpinButton.new_with_range(1, max(8, os.cpu_count() or 1), 1)
        self.fils.set_value(3)
        g.attach(etiquette("Fils MediaPipe"), 0, ligne, 1, 1)
        g.attach(self.fils, 1, ligne, 1, 1); ligne += 1

        self.gpu = Gtk.CheckButton(
            label="Rendu 3D sur le GPU Mali (sinon sur le CPU, tres lent)")
        self.gpu.set_active(os.path.isdir(MALI))
        self.gpu.set_sensitive(os.path.isdir(MALI))
        g.attach(self.gpu, 0, ligne, 2, 1); ligne += 1

        self.petits = petits_coeurs()
        txt = ("Simulateur sur les petits coeurs "
               f"({self._liste(self.petits)}), MediaPipe garde les gros"
               if self.petits else
               "Simulateur sur les petits coeurs (tous les coeurs se valent ici)")
        self.coeurs = Gtk.CheckButton(label=txt)
        self.coeurs.set_active(bool(self.petits))
        self.coeurs.set_sensitive(bool(self.petits))
        g.attach(self.coeurs, 0, ligne, 2, 1); ligne += 1

        self.plein = Gtk.CheckButton(label="Plein ecran (Echap pour sortir)")
        self.plein.set_active(True)
        g.attach(self.plein, 0, ligne, 2, 1); ligne += 1

        self.defauts = Gtk.CheckButton(
            label="Ignorer les reglages sauvegardes (~/bras_molettes.json)")
        g.attach(self.defauts, 0, ligne, 2, 1); ligne += 1

        self.etat = Gtk.Label(xalign=0, wrap=True, selectable=True)
        g.attach(self.etat, 0, ligne, 2, 1); ligne += 1

        boutons = Gtk.Box(spacing=12, halign=Gtk.Align.END)
        quitter = Gtk.Button(label="Quitter")
        quitter.connect("clicked", lambda b: fen.close())
        lancer = Gtk.Button(label="Lancer")
        lancer.add_css_class("suggested-action")
        lancer.connect("clicked", self._lancer)
        boutons.append(quitter)
        boutons.append(lancer)
        g.attach(boutons, 0, ligne, 2, 1)

        fen.set_child(g)
        fen.set_default_widget(lancer)
        self.fen = fen
        if not os.path.exists(PYTHON_BRAS):
            self._message(f"Interpreteur introuvable : {PYTHON_BRAS}\n"
                          "(environnement hand_env a creer)")
            lancer.set_sensitive(False)
        fen.present()

    @staticmethod
    def _liste(coeurs):
        c = sorted(coeurs)
        if c and c == list(range(c[0], c[-1] + 1)):
            return f"{c[0]}-{c[-1]}"
        return ",".join(map(str, c))

    def _message(self, txt):
        self.etat.set_text(txt)

    # -- commandes --------------------------------------------------------
    def commande_bras(self):
        # --attendre-page : la calibration attend que le simulateur soit a
        # l'ecran, sinon elle commence pendant le chargement (15 s mesurees
        # le 10/12) et echoue faute de consignes visibles.
        cmd = [PYTHON_BRAS, "-u", PROGRAMME, "--serveur", "--sans-ecran",
               "--attendre-page", str(ATTENTE_PAGE_S),
               "--port", str(PORT), "--fils", str(int(self.fils.get_value()))]
        drapeau = DISPOSITIONS[self.dispo.get_selected()][1]
        if drapeau:
            cmd.append(drapeau)
        if self.cams:
            cmd += ["--device", str(self.cams[self.camera.get_selected()][0])]
        cmd += ["--camera", self.profil_camera()]
        cmd += REGLAGES_MODELE[self.profil_camera()]
        if self.defauts.get_active():
            cmd.append("--defauts")
        return cmd

    def profil_camera(self):
        """Profil choisi, ou deduit de l'identifiant USB en automatique."""
        choix = MODELES[self.modele.get_selected()][1]
        if choix:
            return choix
        if not self.cams:
            return "ancienne"
        n = self.cams[self.camera.get_selected()][0]
        return "nouvelle" if usb_id(n) == USB_NOUVELLE else "ancienne"

    def commande_vue(self):
        cmd = [sys.executable, VUE, "--url", f"http://localhost:{PORT}/"]
        if self.plein.get_active():
            cmd.append("--plein-ecran")
        env = dict(os.environ)
        if self.gpu.get_active():
            env["LD_LIBRARY_PATH"] = MALI + (
                ":" + env["LD_LIBRARY_PATH"] if env.get("LD_LIBRARY_PATH")
                else "")
            # Le bac a sable de WebKit cache /dev/mali0 et /sys au processus
            # de page : la bibliotheque Mali n'y demarre pas. La page est
            # locale, servie par la carte elle-meme.
            env["WEBKIT_DISABLE_SANDBOX_THIS_IS_DANGEROUS"] = "1"
        coeurs = self.petits if self.coeurs.get_active() else None
        return cmd, env, coeurs

    # -- lancement et surveillance ---------------------------------------
    def _lancer(self, bouton):
        if self.bras or self.vue:
            return
        cmd_bras = self.commande_bras()
        cmd_vue, env_vue, coeurs = self.commande_vue()
        tous = set(range(os.cpu_count() or 1))

        if os.path.exists(JOURNAL):
            os.replace(JOURNAL, JOURNAL + ".1")
        self.journal = open(JOURNAL, "w")
        self.journal.write("$ " + " ".join(cmd_bras) + "\n")
        self.journal.flush()
        self.bras = subprocess.Popen(
            cmd_bras, cwd=DEPOT, stdout=self.journal,
            stderr=subprocess.STDOUT, start_new_session=True,
            preexec_fn=lambda: _prepare(tous))
        # Journal a part : ses messages ne doivent pas masquer ceux de
        # bras_main.py dans le compte rendu d'arret.
        self.journal_vue = open(JOURNAL_VUE, "w")
        self.vue = subprocess.Popen(
            cmd_vue, cwd=DEPOT, env=env_vue, start_new_session=True,
            stdout=self.journal_vue, stderr=subprocess.STDOUT,
            preexec_fn=lambda: _prepare(coeurs or tous))
        self._message("")
        self.fen.set_visible(False)
        GLib.timeout_add(500, self._surveiller)

    def _surveiller(self):
        if self.vue and self.vue.poll() is not None:
            # Echap dans le simulateur : on ferme tout, retour aux options.
            arreter(self.bras)
            self._fin("")
            return False
        if self.bras and self.bras.poll() is not None:
            code = self.bras.returncode
            arreter(self.vue, delai=2.0, premier=signal.SIGTERM)
            self._fin(f"bras_main.py s'est arrete (code {code}). "
                      f"Fin de {JOURNAL} :\n\n{fin_journal()}")
            return False
        return True

    def _fin(self, message):
        if self.journal:
            codes = [("bras_main", self.bras), ("simulateur", self.vue)]
            self.journal.write("\n[lanceur] arretes : " + ", ".join(
                f"{n} code {p.returncode}" for n, p in codes if p) + "\n")
        self.bras = self.vue = None
        for f in (self.journal, self.journal_vue):
            if f:
                f.close()
        self.journal = self.journal_vue = None
        self._message(message)
        self.fen.set_visible(True)
        self.fen.present()

    def _fermeture(self, fen):
        arreter(self.vue, delai=2.0, premier=signal.SIGTERM)
        arreter(self.bras)
        return False


if __name__ == "__main__":
    sys.exit(Lanceur().run([sys.argv[0]]))
