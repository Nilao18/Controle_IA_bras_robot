#!/usr/bin/env python3
"""Test d'UN servo a la fois sur la carte de puissance, avant montage du bras.

    ~/hand_env/bin/python3 test_servo.py --epaule
    ~/hand_env/bin/python3 test_servo.py --pince --amplitude 30
    ~/hand_env/bin/python3 test_servo.py --incl1 --sec     # n'active rien
    ~/hand_env/bin/python3 test_servo.py --epaule --tenir 0    # pose du palonnier

UN SEUL SERVO BRANCHE A LA FOIS, sur le connecteur de son axe. Les autres
connecteurs restent vides : leurs rails monteront quand meme, c'est normal,
EN_CMD les commande tous ensemble.

CE QUI SE PASSE, DANS L'ORDRE

 1. connexion au routeur, et rearmement si le verrou d'arret (D7) est pose ;
 2. lecture de la pose que le MCU tient deja, affichee axe par axe ;
 3. compte a rebours, puis EN_CMD passe a 1 : les six rails montent et le
    servo branche PART REJOINDRE sa valeur de la pose tenue. Lache le
    palonnier avant la fin du compte a rebours ;
 4. balayage de l'axe choisi autour de cette valeur, aller-retour, lentement -
    ou, avec --tenir ANGLE, trajet vers cet angle puis maintien ;
 5. relachement : EN_CMD retombe, les rails se coupent.

POSE DES PALONNIERS : --tenir amene l'axe a l'angle voulu et l'y tient sans
rien demander d'autre, le temps de poser le palonnier au bon repere. Sans
--maintien, il tient jusqu'a Ctrl+C.

    ~/hand_env/bin/python3 test_servo.py --base --tenir 90
    ~/hand_env/bin/python3 test_servo.py --incl2 --tenir 0 --maintien 60

Rappel pour l'inclinaison : le firmware ecrit sur le jumeau 180 - angle. A la
consigne 0, incl1 est a 0 et incl2 a 180 ; les deux palonniers ne peuvent donc
pas etre poses au meme repere. Le script affiche les deux valeurs.

Les tensions de rail se mesurent avec test_rails.py, servos DEBRANCHES : il
n'y a pas moyen d'alimenter un rail sans envoyer aussi son signal, les deux
montent avec EN_CMD.

CE QU'IL FAUT REGARDER

    le palonnier suit-il le balayage, sans a-coup ni butee ni bourdonnement ;
    le servo chauffe-t-il ou force-t-il contre quelque chose ;
    la LED du rail concerne reste-t-elle allumee pendant tout le balayage.

Ctrl+C coupe tout a n'importe quel moment.
"""

from __future__ import annotations

import argparse
import sys
import time

# nom d'option -> (index firmware, connecteur, rail nominal, remarque)
AXES = {
    "base":     (0, "J201", 6.0, ""),
    "epaule":   (1, "J301", 6.0, ""),
    "coude":    (2, "J401", 6.0, ""),
    "incl1":    (3, "J501", 5.0, "inclinaison, servo principal (D9)"),
    "incl2":    (3, "J502", 5.0, "inclinaison, jumeau (D2) : le firmware lui"
                                 " ecrit 180 - angle"),
    "rotation": (4, "J601", 5.0, ""),
    "pince":    (5, "J701", 5.0, ""),
}

NOMS = ("base", "epaule", "coude", "inclinaison", "rotation", "pince")

PERIODE = 0.25          # bien sous les 1,5 s du watchdog du firmware


def rearmer_si_besoin(m) -> bool:
    """Leve le verrou d'arret du firmware (SW801 sur D7). Vrai si arme."""
    if not bool(m.bridge.call("en_arret", timeout=2.0)):
        return True
    print("firmware en ARRET, rearmement...")
    for _ in range(8):
        if bool(m.bridge.call("rearmer", timeout=2.0)):
            print("  rearme.")
            return True
        time.sleep(0.25)
    print("REARMEMENT REFUSE : D7 est vu a l'etat haut.")
    print("  -> SW801 enfonce, ou ligne D7 coupee / R804.")
    return False


def tenir(m, pose, duree: float) -> None:
    """Reenvoie la pose pendant `duree` : garde EN_CMD haut, rien ne bouge."""
    fin = time.time() + duree
    while time.time() < fin:
        m.envoyer(pose[:5])
        m.pince_deg(pose[5])
        time.sleep(PERIODE)


def etape(m, pose, index: int, cible: float, duree: float,
          periode: float = 0.04) -> None:
    """Amene le seul axe `index` a `cible`, les autres tenus en place."""
    depart = pose[index]
    n = max(1, int(duree / periode))
    for k in range(1, n + 1):
        v = depart + (cible - depart) * (k / n)
        p = list(pose[:5])
        if index < 5:
            p[index] = v
        m.envoyer(p)
        m.pince_deg(v if index == 5 else pose[5])
        time.sleep(periode)
    pose[index] = cible


def principal(a) -> int:
    choisis = [n for n in AXES if getattr(a, n)]
    if len(choisis) != 1:
        print("choisis exactement un axe : --" + ", --".join(AXES))
        return 2
    nom = choisis[0]
    index, connecteur, rail, remarque = AXES[nom]

    print("axe        : %s  (index %d du firmware)" % (nom, index))
    print("connecteur : %s, rail %.1f V" % (connecteur, rail))
    if remarque:
        print("remarque   : %s" % remarque)
    print()

    from bras_servo import BrasServo, PINCE_OUVERTE, PINCE_FERMEE

    # La pince se demonte en dessous de PINCE_OUVERTE : on borne ici aussi,
    # pour que le plan affiche les angles qui seront reellement envoyes.
    borne_bas = PINCE_OUVERTE if nom == "pince" else 0.0
    borne_haut = PINCE_FERMEE if nom == "pince" else 180.0

    with BrasServo() as m:
        print("ping :", m.ping())
        if not rearmer_si_besoin(m):
            return 1

        pose = m.lire_tout()
        print("\npose tenue par le MCU :")
        for i, (n, v) in enumerate(zip(NOMS, pose)):
            marque = "  <-- l'axe teste" if i == index else ""
            print("   %-12s %6.1f deg%s" % (n, v, marque))

        depart = pose[index]
        maintien = a.tenir is not None
        if maintien:
            cible = max(borne_bas, min(borne_haut, a.tenir))
            if cible != a.tenir:
                print("  consigne ramenee de %.1f a %.1f deg (butee sure)"
                      % (a.tenir, cible))
            combien = ("%.0f s" % a.maintien) if a.maintien > 0 \
                else "jusqu'a Ctrl+C"
            print("\nmaintien prevu : %.1f -> %.1f deg, puis tenu %s"
                  % (depart, cible, combien))
            if nom == "incl2":
                print("  le jumeau voit l'angle complementaire : %.1f deg"
                      % (180.0 - cible))
            elif nom == "incl1":
                print("  le jumeau (incl2, J502) sera a %.1f deg"
                      % (180.0 - cible))
        else:
            bas = max(borne_bas, depart - a.amplitude)
            haut = min(borne_haut, depart + a.amplitude)
            print("\nbalayage prevu : %.1f -> %.1f -> %.1f deg,"
                  " %d aller-retour(s)" % (haut, bas, depart, a.cycles))
            if nom == "incl2":
                print("  le jumeau voit l'angle complementaire :"
                      " %.1f -> %.1f deg" % (180.0 - haut, 180.0 - bas))
            if bas == haut:
                print("amplitude nulle apres bornage : rien a balayer.")
                return 1

        if a.sec:
            print("\n--sec : rien n'a ete active, aucun rail n'est monte.")
            return 0

        print("\nLE SERVO VA PARTIR REJOINDRE %.1f deg DES QUE LES RAILS"
              " MONTENT." % depart)
        print("Lache le palonnier maintenant.")
        for reste in range(int(a.delai), 0, -1):
            print("\r  activation dans %d s " % reste, end="", flush=True)
            time.sleep(1.0)
        print("\r  activation...        ")

        try:
            # 1. rails hauts, pose tenue : le servo rejoint sa valeur.
            tenir(m, pose, a.installation)
            if bool(m.bridge.call("en_arret", timeout=1.0)):
                print("ARRET detecte (D7 haut) : rails coupes par le firmware.")
                return 1
            print("  rails actifs, pose rejointe.")

            # 2. maintien d'un angle, ou balayage de l'axe seul.
            if maintien:
                # au moins 30 deg/s, et jamais plus vite que --duree
                trajet = max(a.duree, abs(cible - depart) / 30.0)
                print("  deplacement vers %.1f deg (%.1f s)..."
                      % (cible, trajet))
                etape(m, pose, index, cible, trajet)
                print("  TENU a %.1f deg -- pose le palonnier." % cible)
                fin = time.time() + a.maintien if a.maintien > 0 else None
                while fin is None or time.time() < fin:
                    tenir(m, pose, PERIODE)
                    if fin is None:
                        print("\r  tenu, Ctrl+C pour relacher ",
                              end="", flush=True)
                    else:
                        print("\r  tenu, encore %3d s "
                              % int(fin - time.time()), end="", flush=True)
                print()
            else:
                for k in range(a.cycles):
                    print("\r  aller-retour %d/%d " % (k + 1, a.cycles),
                          end="", flush=True)
                    etape(m, pose, index, haut, a.duree)
                    tenir(m, pose, a.pause)
                    etape(m, pose, index, bas, a.duree)
                    tenir(m, pose, a.pause)
                print("\r  retour a la pose de depart ")
                etape(m, pose, index, depart, a.duree)
                tenir(m, pose, a.pause)

            applique = m.lire_tout()
            print("\nangle applique par le MCU en fin de test : %.1f deg"
                  % applique[index])
        except KeyboardInterrupt:
            print("\ninterrompu.")
        finally:
            m.relacher()
            print("relache : EN_CMD a 0, les six rails sont coupes.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="teste un seul servo de la carte de puissance",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    for nom, (_, connecteur, rail, _r) in AXES.items():
        p.add_argument("--" + nom, action="store_true",
                       help="servo sur %s, rail %.1f V" % (connecteur, rail))
    p.add_argument("--tenir", type=float, default=None, metavar="ANGLE",
                   help="au lieu de balayer : amene l'axe a cet angle servo"
                        " (0-180) et l'y tient, pour poser le palonnier")
    p.add_argument("--maintien", type=float, default=0.0, metavar="SECONDES",
                   help="duree du maintien (defaut 0 = jusqu'a Ctrl+C)")
    p.add_argument("--amplitude", type=float, default=15.0,
                   help="demi-course du balayage en degres (defaut 15)")
    p.add_argument("--cycles", type=int, default=3,
                   help="nombre d'aller-retour (defaut 3)")
    p.add_argument("--duree", type=float, default=2.0,
                   help="duree d'un trajet en secondes (defaut 2)")
    p.add_argument("--pause", type=float, default=1.0,
                   help="arret en bout de course, secondes (defaut 1)")
    p.add_argument("--delai", type=float, default=5.0,
                   help="compte a rebours avant activation (defaut 5 s)")
    p.add_argument("--installation", type=float, default=3.0,
                   help="temps laisse au servo pour rejoindre la pose tenue"
                        " (defaut 3 s)")
    p.add_argument("--sec", action="store_true",
                   help="affiche le plan du test sans rien activer")
    sys.exit(principal(p.parse_args()))
