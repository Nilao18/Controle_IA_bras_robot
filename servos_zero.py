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
# doit suivre REPOS[] du sketch. Releve du 22/12/2026, bras monte : epaule
# 180 = bras replie (bras_params.json, ref 180 sens +1 ; 0 est le bras tendu),
# pince 20 = ouverture maximale sure, sous laquelle les mors sortent de leur
# engrenage.
REPOS = [90.0, 180.0, 0.0, 90.0, 90.0, 20.0]


def desarmer(m) -> None:
    """Sort le firmware de l'arret, s'il y est.

    Le verrou est MEMORISE, et c'est voulu : relacher le bouton ne suffit
    pas, il faut un appel a rearmer(). Sans quoi le bras repartirait de
    lui-meme des que le contact se referme, sous la main qui vient de
    l'arreter.

    Mais au banc la carte de puissance n'est pas la, donc rien ne tire D7 au
    3,3 V : la broche flotte jusqu'a ce qu'on pose le cavalier. Si elle est
    passee a l'etat haut ne serait-ce qu'un instant - au demarrage de la
    carte, avant le cavalier - le firmware s'est verrouille, et mettre D7 a
    la masse ensuite ne le deverrouille pas. D'ou cet appel, sans lequel le
    banc semble casse sans raison visible.
    """
    try:
        if not bool(m.bridge.call("en_arret", timeout=2.0)):
            return
    except Exception:
        return                      # firmware anterieur : rien a desarmer
    print("  le firmware etait en ARRET - D7 a flotte avant le cavalier.")
    for _ in range(5):
        try:
            if bool(m.bridge.call("rearmer", timeout=2.0)):
                print("  rearme.")
                return
        except Exception as e:
            print("  rearmement impossible : %s" % e)
            return
        time.sleep(0.25)            # le relachement doit etre stable 100 ms
    print("  REARMEMENT REFUSE : D7 est toujours vu a l'etat haut.")
    print("  Verifie le cavalier D7 vers GND avant d'aller plus loin.")


def principal(a) -> int:
    from bras_servo import BrasServo

    angle = max(0.0, min(180.0, float(a.angle)))

    print("banc de mise a zero\n")
    print("  servo signal  ->  %s" % BROCHE_BANC)
    print("  servo +       ->  alimentation 5,0 V, via un fusible")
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
        desarmer(m)
        try:
            m.envoyer(pose[:5])
            m.pince_deg(pose[5])
        except Exception as e:
            raise SystemExit("le MCU refuse la consigne : %s" % e)

        # On attend que l'angle se stabilise plutot qu'un delai fixe. Apres
        # chaque attachement le firmware bride vitesse et acceleration a 25 %
        # pendant 1,5 s, si bien qu'aller de la pose de repos - 90 degres sur
        # cette broche - jusqu'a 0 demande deux a trois secondes. Une premiere
        # version lisait apres une seconde et criait a l'erreur sur un
        # mouvement parfaitement normal.
        lu, bouge = float("nan"), False
        fin = time.time() + 6.0
        while time.time() < fin:
            m.envoyer(pose[:5])
            m.pince_deg(pose[5])
            time.sleep(0.25)
            try:
                v = float(m.lire(AXE_BANC))
            except Exception:
                break
            if not (v != v) and abs(v - lu) > 0.05:
                bouge = True
            lu = v
            if abs(lu - angle) <= 1.0:
                break

        if abs(lu - angle) <= 1.0:
            print("  le MCU tient %s a %.1f degre" % (BROCHE_BANC, lu))
        elif bouge:
            print("\n  le MCU est a %.1f degre et bouge encore vers %.1f."
                  % (lu, angle))
            print("  Laisse-lui le temps, puis relance si besoin.\n")
        else:
            print("\n  ATTENTION : le MCU reste a %.1f degre et ne bouge pas."
                  % lu)
            print("  Il n'est donc pas en train d'appliquer la consigne.")
            print("  A verifier, dans cet ordre :")
            print("    - D7 relie a GND, et D8 aussi ;")
            print("    - aucun autre programme ne parle au MCU"
                  " (bras_main.py) ;")
            print("    - le firmware est bien celui annonce par le ping"
                  " ci-dessus.\n")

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
