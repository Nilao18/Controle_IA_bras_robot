#!/usr/bin/env python3
"""Test d'UN servo a la fois sur la carte de puissance, avant montage du bras.

    ~/hand_env/bin/python3 test_servo.py --epaule
    ~/hand_env/bin/python3 test_servo.py --pince --amplitude 30
    ~/hand_env/bin/python3 test_servo.py --incl1 --sec     # n'active rien

UN SEUL SERVO BRANCHE A LA FOIS, sur le connecteur de son axe. Les autres
connecteurs restent vides : leurs rails monteront quand meme, c'est normal,
EN_CMD les commande tous ensemble.

CE QUI SE PASSE, DANS L'ORDRE

 1. connexion au routeur, et rearmement si le verrou d'arret (D7) est pose ;
 2. lecture de la pose que le MCU tient deja, affichee axe par axe ;
 3. compte a rebours, puis EN_CMD passe a 1 : les six rails montent et le
    servo branche PART REJOINDRE sa valeur de la pose tenue. Lache le
    palonnier avant la fin du compte a rebours ;
 4. balayage de l'axe choisi autour de cette valeur, aller-retour, lentement ;
 5. relachement : EN_CMD retombe, les rails se coupent.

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

    from bras_servo import BrasServo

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
        bas = max(0.0, depart - a.amplitude)
        haut = min(180.0, depart + a.amplitude)
        print("\nbalayage prevu : %.1f -> %.1f -> %.1f deg, %d aller-retour(s)"
              % (haut, bas, depart, a.cycles))
        if nom == "incl2":
            print("  le jumeau voit l'angle complementaire : %.1f -> %.1f deg"
                  % (180.0 - haut, 180.0 - bas))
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

            # 2. balayage de l'axe seul.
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
