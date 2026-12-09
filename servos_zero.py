#!/usr/bin/env python3
"""Banc de mise a zero : un servo a la fois, sur une seule broche.

Premiere etape du montage du bras, avant que quoi que ce soit ne soit visse.
Chaque servo est branche a son tour sur LA broche de banc, amene a 0 degre et
tenu la, le temps de poser son palonnier. Les butees viendront apres, bras
monte, avec regler_servo.py.

    python3 servos_zero.py              # 0 degre
    python3 servos_zero.py --angle 90   # une autre position, si besoin

CABLAGE DU BANC

    servo signal -> D3        la broche de banc, et toujours la meme
    servo +      -> + de l'alimentation, reglee a 5,0 V
    servo -      -> - de l'alimentation ET une broche GND de l'UNO Q

    D7 -> GND                 OBLIGATOIRE, voir ci-dessous
    D8 -> GND                 OBLIGATOIRE, voir ci-dessous

LES DEUX CAVALIERS NE SONT PAS FACULTATIFS. Le firmware lit D7 comme bouton
d'arret et D8 comme capteur de prise. Sur la carte de puissance ils sont
tires au 3,3 V par des resistances, mais au banc la carte n'est pas la : ces
broches flottent. Or D7 a l'etat haut signifie ARRET, et le firmware
verrouille alors tout pilotage - le servo ne bougerait pas, et rien
n'expliquerait pourquoi. D8 flottant, lui, fait croire a un objet saisi.

LE RESTE DU CABLAGE, deux erreurs classiques :

    Les MASSES DOIVENT ETRE RELIEES entre l'alimentation du servo et l'UNO Q.
    Sans cela l'impulsion n'a pas de reference et le servo part n'importe ou -
    ce qui ressemble exactement a un servo defectueux, et fait chercher au
    mauvais endroit.

    JAMAIS depuis la broche 5 V de l'UNO Q, qui ne tient pas ce courant. Un
    fusible de 1 A en serie sur le + : un servo a vide tire quelques centaines
    de milliamperes, s'il fait fondre un 1 A c'est qu'il force sur quelque
    chose.

DEROULEMENT

    1. cavaliers D7 et D8 a la masse, une fois pour toutes ;
    2. servo branche sur D3, PAS encore alimente ;
    3. lancer le script - la consigne est alors deja etablie ;
    4. alimenter : le servo rejoint 0 et s'y tient ;
    5. poser le palonnier ;
    6. couper l'alimentation, servo suivant.

Lancer le script AVANT d'alimenter evite que le servo passe d'abord par la
pose de repos du firmware pour revenir ensuite.
"""

from __future__ import annotations

import argparse
import sys
import time

# La broche de banc. C'est l'axe 0 du firmware - la base - mais ici elle ne
# designe aucun axe : c'est juste la sortie sur laquelle on branche le servo
# du moment. Choisie parmi les six PWM du firmware, et volontairement pas
# D11 : cette broche est celle de la pince, dont la consigne est filtree par
# le capteur de prise, ce qui fausserait le banc.
BROCHE_BANC = "D3"
AXE_BANC = 0

PERIODE = 0.25          # bien sous les 1,5 s du watchdog du firmware
REPOS = [90.0, 0.0, 0.0, 0.0, 90.0, 0.0]   # doit suivre REPOS[] du sketch


def principal(a) -> int:
    from bras_servo import BrasServo

    angle = max(0.0, min(180.0, float(a.angle)))

    print("banc de mise a zero\n")
    print("  servo signal  ->  %s" % BROCHE_BANC)
    print("  servo +       ->  alimentation 5,0 V, fusible 1 A")
    print("  servo -       ->  alimentation ET une broche GND de l'UNO Q")
    print("  D7            ->  GND     sinon le firmware reste en ARRET")
    print("  D8            ->  GND     sinon il croit la pince en prise")
    print("\n  consigne : %.1f degre\n" % angle)

    # Les autres sorties gardent leur pose de repos. Rien n'y est branche au
    # banc, mais autant ne pas leur preparer un saut pour le jour ou ce sera
    # le cas.
    pose = list(REPOS)
    pose[AXE_BANC] = angle

    with BrasServo() as m:
        print("  ", m.ping())
        try:
            m.envoyer(pose[:5])
            m.pince_deg(pose[5])
        except Exception as e:
            raise SystemExit("le MCU refuse la consigne : %s" % e)

        # Une seconde pour laisser la rampe converger, puis on relit. Si le
        # firmware etait verrouille en arret - cavalier D7 oublie - l'angle
        # ne suivrait pas la consigne, et c'est la qu'on le voit.
        time.sleep(1.0)
        try:
            lu = float(m.lire(AXE_BANC))
        except Exception:
            lu = float("nan")
        if not abs(lu - angle) <= 2.0:
            print("\n  ATTENTION : le MCU annonce %.1f degre au lieu de %.1f."
                  % (lu, angle))
            print("  Le plus probable est le cavalier D7 oublie : le firmware")
            print("  est alors verrouille en arret et n'applique rien.\n")
        else:
            print("  le MCU tient %s a %.1f degre" % (BROCHE_BANC, lu))

        print("\n  alimente le servo maintenant. Ctrl+C quand le palonnier"
              " est pose.\n")
        try:
            while True:
                m.envoyer(pose[:5])
                m.pince_deg(pose[5])
                time.sleep(PERIODE)
        except KeyboardInterrupt:
            print("\nrelache. Coupe l'alimentation avant de changer de servo.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="amene le servo branche sur la broche de banc a 0 degre")
    p.add_argument("--angle", type=float, default=0.0,
                   help="position visee, 0 a 180 (defaut 0)")
    sys.exit(principal(p.parse_args()))
