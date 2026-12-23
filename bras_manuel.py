#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pilotage du bras aux curseurs, sans camera ni MediaPipe.

    python3 bras_manuel.py                 # port 8080
    python3 bras_manuel.py --port 8081
    python3 bras_manuel.py --sans-servos   # repetition, rien n'est envoye

On ouvre la page du simulateur dans un navigateur et on bouge les
curseurs : le bras reel suit. C'est le meme fichier `viewer/index.html`
que le mode camera, donc la vue 3D, les butees de collision et le blocage
au contact sont ceux qui ont ete valides ; seule la source des angles
change -- les curseurs au lieu de la main.

Deux garde-fous, parce qu'ici c'est le vrai bras qui bouge :

  - la page bloque deja un curseur au contact, mais le modele est
    revérifié ICI avant tout envoi. Une page rechargee, une commande
    forgee ou un curseur relache trop vite ne doivent pas pouvoir
    envoyer une pose qui s'auto-percute.
  - la premiere pose n'est envoyee qu'une fois la page connectee. Au
    demarrage le bras va au repos et n'en bouge plus tant que personne
    ne touche a un curseur.
"""

import argparse
import sys
import time

import bras_viewer
from bras_collision import Collisions
from bras_ik import Bras

REPOS = [90.0, 180.0, 0.0, 0.0, 5.0]
PINCE_REPOS = 95.0      # mi-course : 20 ouverte, 170 fermee
PERIODE = 0.03          # 33 poses par seconde au plus
# Le firmware relache les servos apres WATCHDOG_MS = 1500 ms de silence :
# un servo sans signal est mou, et le bras retombe des qu'on cesse de
# bouger un curseur. On reemet donc la pose courante a intervalle sur,
# meme si elle n'a pas change.
RAFRAICHIR = 0.5


def rearmer_insistant(servo, vitesse, essais=8):
    """Reessaie le reamorcage. Vrai si le bras est reparti."""
    for _ in range(essais):
        try:
            if servo.rearmer():
                print("rearme")
                servo.vitesse(vitesse)
                return True
        except Exception as e:
            print("rearmement : %s" % e)
            return False
        time.sleep(0.25)
    print("rearmement refuse : le bouton est-il toujours enfonce ?")
    return False


def rearmer_au_demarrage(servo, vitesse):
    """Leve un arret residuel avant de commencer. Vrai si le bras est arme.

    Le firmware garde son etat d'un programme a l'autre : un arret non
    leve rend le bras inerte au lancement suivant, bandeau rouge a
    l'appui, alors que le bouton n'est pas enfonce. test_servo.py le
    faisait deja, les deux pilotages non.
    """
    try:
        if not servo.en_arret():
            return True
    except Exception as e:
        print("etat d'arret illisible : %s" % e)
        return True
    print("firmware en ARRET au demarrage, rearmement...")
    return rearmer_insistant(servo, vitesse)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--vitesse", type=float, default=0.25, metavar="F",
                    help="bride la rampe du firmware, 0,05 a 1,0"
                         " (defaut 0,25 : on ne se fait pas surprendre)")
    ap.add_argument("--sans-servos", action="store_true",
                    help="ne rien envoyer aux servos, pour repeter a vide")
    a = ap.parse_args()

    bras = Bras()
    col = Collisions()

    servo = None
    if not a.sans_servos:
        try:
            from bras_servo import BrasServo
            servo = BrasServo()
        except Exception as e:
            print("servos indisponibles : %s" % e)
            print("  - le sketch doit tourner : arduino-cli compile"
                  " --fqbn arduino:zephyr:unoq --upload sketch/")
            print("  - sinon, --sans-servos pour repeter a vide")
            return 1

    if servo and not rearmer_au_demarrage(servo, a.vitesse):
        return 1
    if servo:
        f = servo.vitesse(a.vitesse)
        print("vitesse bridee a %.0f %% de la rampe du firmware" % (100 * f))

    vis = bras_viewer.Visualiseur(port=a.port)
    vis.ouvrir_pilotage()      # seul ce programme accepte les commandes
    url = vis.demarrer()
    print("Pilotage aux curseurs : %s" % url)
    print("Bouge un curseur dans la page, le bras suit.")
    print("  bouton Fermer dans la page, ou Ctrl+C ici, pour arreter.")
    if a.sans_servos:
        print("  (mode --sans-servos : rien n'est envoye au bras)")

    pose = list(REPOS)
    pince = PINCE_REPOS
    if servo:
        servo.aller_a(pose, duree=1.5)
        servo.pince_deg(pince)
    # Publiee une seule fois, pour que la page parte de la vraie pose du
    # bras. Ensuite plus rien : voir le commentaire dans la boucle.
    vis.publier(pose + [pince], ouverture=None, source="repos")

    refusees = 0
    recues = 0
    derniere = 0.0
    arrete = False
    prochain_controle = 0.0
    try:
        while not vis.arret_demande():
            time.sleep(PERIODE)

            # Bouton d'urgence : on interroge le firmware deux fois par
            # seconde. Sans cela le programme continuerait d'envoyer des
            # poses dans le vide, sans que rien ne le dise.
            if servo and time.time() > prochain_controle:
                prochain_controle = time.time() + 0.5
                try:
                    neuf = servo.en_arret()
                except Exception:
                    neuf = arrete
                if neuf != arrete:
                    arrete = neuf
                    vis.signaler_arret(arrete)
                    print("ARRET D'URGENCE" if arrete
                          else "rearme, les rails sont revenus")
            if servo and vis.rearmement_demande():
                # Plusieurs essais : le firmware exige 100 ms de
                # relachement stable avant d'accepter, donc un premier
                # appel peut echouer alors que le bouton est bien relache.
                # Avec un seul essai la demande etait perdue et il fallait
                # recliquer sans savoir pourquoi.
                if rearmer_insistant(servo, a.vitesse):
                    arrete = False
                    vis.signaler_arret(False)
                    prochain_controle = time.time() + 0.5
            if arrete:
                continue
            c = vis.commande()
            if not c:
                # Personne n'a encore touche un curseur : on tient quand
                # meme la pose de repos, sinon le watchdog la relache.
                if servo and time.time() - derniere > RAFRAICHIR:
                    servo.envoyer(pose)
                    derniere = time.time()
                continue
            recues += 1
            if recues == 1:
                print("premiere pose recue de la page : %s"
                      % [round(float(x)) for x in c.get("servos", [])])
            demande = [float(x) for x in c.get("servos", [])[:5]]
            if len(demande) != 5:
                continue
            try:
                ouv_mm = float(c.get("ouverture") or 0.0)
            except Exception:
                ouv_mm = 0.0

            # Le modele a le dernier mot, meme si la page a deja bloque.
            angles = [bras.servo_vers_angle(i, v)
                      for i, v in enumerate(demande)]
            # L'ouverture compte : mors ecartes, les patins balaient plus
            # large. On verifiait avec la pince toujours fermee, donc avec
            # une pince plus etroite que la vraie.
            souci = col.verifier_angles(angles, ouv_mm)
            if souci:
                refusees += 1
                if refusees % 30 == 1:
                    print("pose refusee : %s" % souci)
                continue

            try:
                ouv = c.get("ouverture")
                if ouv is not None:
                    pince = _pince_depuis_mm(float(ouv))
            except Exception as e:
                print("ouverture ignoree : %s" % e)

            if demande == pose and time.time() - derniere < RAFRAICHIR:
                continue
            pose = demande
            if time.time() - derniere > 2.0:
                print("pose appliquee : %s" % [round(v) for v in pose])
            derniere = time.time()
            if servo:
                servo.envoyer(pose)
                servo.pince_deg(pince)
            # On NE republie PAS la pose : la page applique ce que le
            # serveur publie, donc republier ce qu'elle vient d'envoyer
            # lui ferait ecraser ses propres curseurs. En mode camera la
            # page suit, ici elle commande.
    except KeyboardInterrupt:
        print()
        print("%d commandes recues de la page, %d refusees"
              % (recues, refusees))
    finally:
        print("retour au repos")
        if servo:
            servo.aller_a(REPOS, duree=1.5)
            servo.pince_deg(PINCE_REPOS)
            time.sleep(0.4)
            servo.relacher()
            servo.fermer()
        vis.arreter()
    return 0


def _params_pince():
    """Butees de la pince, lues du fichier et non de bras_servo.

    Importer bras_servo exigerait le routeur Arduino, ce qui ferait
    tomber le mode --sans-servos, dont tout l'interet est de tourner
    sans materiel.
    """
    import json
    import os
    d = {"servo_ouverte": 20.0, "servo_fermee": 170.0,
         "mm_ouverte": 43.0, "mm_fermee": 2.0}
    try:
        chemin = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "bras_params.json")
        with open(chemin, encoding="utf-8") as f:
            d.update({k: float(v) for k, v in json.load(f)
                      .get("pince", {}).items() if k in d})
    except Exception:
        pass
    return d


def _pince_depuis_mm(mm: float) -> float:
    """Ecartement en mm (page) -> angle servo de la pince."""
    p = _params_pince()
    mm = max(p["mm_fermee"], min(p["mm_ouverte"], mm))
    f = ((p["mm_ouverte"] - mm)
         / max(p["mm_ouverte"] - p["mm_fermee"], 1e-9))
    return p["servo_ouverte"] + (p["servo_fermee"] - p["servo_ouverte"]) * f


if __name__ == "__main__":
    sys.exit(main())
