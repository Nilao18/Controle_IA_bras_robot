#!/usr/bin/env python3
"""Amene les servos a une position connue, et l'y tient, pour poser les
palonniers.

Premiere etape du montage du bras. Le palonnier se verrouille sur son axe a
une position de reference, et ce n'est qu'ensuite qu'on balaie la course pour
relever les butees - avec regler_servo.py.

    python3 servos_zero.py                 # tous les axes a 0 deg
    python3 servos_zero.py --angle 90      # tous a 90 deg
    python3 servos_zero.py --axe 1         # l'epaule seule, les autres au repos

CABLAGE, un servo a la fois, a vide :

    signal  -> la broche de son axe, voir le tableau affiche au lancement
    +       -> le + de l'alimentation, reglee a 5,0 V
    -       -> le - de l'alimentation ET une broche GND de l'UNO Q

    Les MASSES DOIVENT ETRE RELIEES, sinon l'impulsion n'a pas de reference
    et le servo part n'importe ou - l'erreur ressemble a un servo defectueux.
    JAMAIS depuis la broche 5 V de l'UNO Q, qui ne tient pas ce courant.
    Un fusible de 1 A en serie sur le + : un servo libre tire quelques
    centaines de milliamperes, s'il fait fondre un 1 A c'est qu'il force.

DEROULEMENT : lancer le script AVANT d'alimenter le servo. La consigne est
alors deja etablie, et le servo rejoint directement la position voulue au
lieu de passer par la pose de repos du firmware.

LE SECOND SERVO D'INCLINAISON est derive du premier, en miroir : quand l'axe
3 recoit 0 degre, son jumeau recoit 180. Ce n'est pas une anomalie, c'est le
montage face a face. Poser les DEUX palonniers pendant que le script tient la
consigne : ils seront coherents par construction, ce qu'ils ne seraient pas
si on les posait separement.
"""

from __future__ import annotations

import argparse
import sys
import time

NOMS = ["base", "epaule", "coude", "inclinaison", "rotation", "pince"]
BROCHES = ["D3", "D5", "D6", "D9", "D10", "D11"]
REPOS = [90.0, 0.0, 0.0, 0.0, 90.0, 0.0]   # doit suivre REPOS[] du sketch
PERIODE = 0.25                              # bien sous les 1,5 s du watchdog
MIROIR_JUMEAU = True                        # doit suivre le sketch


def principal(a) -> int:
    from bras_servo import BrasServo

    angle = max(0.0, min(180.0, float(a.angle)))
    if a.axe is None:
        pose = [angle] * 6
        quoi = "tous les axes"
    else:
        i = int(a.axe)
        if not 0 <= i <= 5:
            raise SystemExit("axe hors bornes : %d (0 a 5)" % i)
        # Les autres restent a leur pose de repos : ils ne sont pas alimentes
        # au banc, mais autant ne pas leur envoyer une consigne qui les
        # ferait sauter le jour ou ils le seront.
        pose = list(REPOS)
        pose[i] = angle
        quoi = "axe %d - %s" % (i, NOMS[i])

    print("consigne : %s a %.1f deg\n" % (quoi, angle))
    print("  axe             broche   consigne")
    for i, v in enumerate(pose):
        marque = "  <--" if (a.axe is None or i == int(a.axe)) else ""
        print("  %-14s %-8s %6.1f deg%s" % (NOMS[i], BROCHES[i], v, marque))
    if MIROIR_JUMEAU:
        jum = 180.0 - pose[3]
        print("  %-14s %-8s %6.1f deg   (miroir de l'inclinaison)"
              % ("inclinaison 2", "D2", jum))
        # Le conseil de montage ne vaut que si l'inclinaison est l'axe
        # qu'on regle. Affiche en reglant l'epaule, il ferait poser les
        # palonniers d'un axe qu'on ne tient pas - et l'inclinaison est
        # justement l'axe ou une erreur de sens coute deux servos.
        vise_incl = a.axe is None or int(a.axe) == 3
        if vise_incl and abs(jum - pose[3]) > 0.5:
            print("\n  Les deux servos d'inclinaison sont donc a des positions")
            print("  OPPOSEES. C'est voulu : ils sont montes face a face.")
            print("  Poser les deux palonniers maintenant, sans rien bouger.")

    print("\nalimente le servo maintenant ; il rejoint la consigne.")
    print("Ctrl+C pour relacher.\n")

    with BrasServo() as m:
        print("  ", m.ping())
        vu = False
        try:
            while True:
                m.envoyer(pose[:5])
                m.pince_deg(pose[5])
                if not vu:
                    # Une seconde pour laisser la rampe du firmware converger,
                    # puis on relit : cela confirme que le MCU a bien pris la
                    # consigne, meme si rien ne bouge faute d'alimentation.
                    time.sleep(1.0)
                    lu = m.lire_tout()
                    print("  le MCU tient : %s"
                          % "  ".join("%s %.1f" % (NOMS[i], lu[i])
                                      for i in range(min(6, len(lu)))))
                    vu = True
                time.sleep(PERIODE)
        except KeyboardInterrupt:
            print("\nrelache.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="met les servos a une position connue")
    p.add_argument("--angle", type=float, default=0.0,
                   help="position visee, 0 a 180 (defaut 0)")
    p.add_argument("--axe", type=int, default=None,
                   help="un seul axe, 0 base a 5 pince ; defaut : tous")
    sys.exit(principal(p.parse_args()))
