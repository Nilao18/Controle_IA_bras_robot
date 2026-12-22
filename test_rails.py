#!/usr/bin/env python3
"""Test des rails servo de la carte de puissance : EN_CMD (D4) a l'etat haut.

Les six rails servo (U201 a U701) ne demarrent que si le firmware met D4 a 1,
et il ne le fait qu'en attachant les servos, sur un ordre du Linux. Sans
ordre, ou apres 1,5 s de silence (watchdog), D4 retombe et les rails se
coupent. Ce script envoie donc un ordre en continu, le temps de mesurer.

    ~/hand_env/bin/python3 test_rails.py              # 30 s
    ~/hand_env/bin/python3 test_rails.py --duree 120

DEBRANCHER LES SERVOS AVANT. Le firmware vise la pose qu'il croit tenir
(pose de repos au demarrage) : un servo branche partirait la rejoindre.

Attendu, apres ~1 s de demarrage progressif :
    base, epaule, coude (J201, J301, J401)          6,0 V
    inclinaison x2, rotation, pince (J501..J701)    5,0 V
    une LED allumee par rail.
A la fin du script (ou sur Ctrl+C), tout se coupe.
"""

from __future__ import annotations

import argparse
import sys
import time

PERIODE = 0.25          # bien sous les 1,5 s du watchdog du firmware


def principal(a) -> int:
    from bras_servo import BrasServo

    with BrasServo() as m:
        print("ping :", m.ping())

        # Le bouton d'arret (SW801, D7) est NF : D7 haut = arret verrouille.
        # Au demarrage de la carte le verrou a pu se poser : on rearme.
        if bool(m.bridge.call("en_arret", timeout=2.0)):
            print("firmware en ARRET, rearmement...")
            ok = False
            for _ in range(8):
                if bool(m.bridge.call("rearmer", timeout=2.0)):
                    ok = True
                    break
                time.sleep(0.25)
            if not ok:
                print("REARMEMENT REFUSE : D7 est vu a l'etat haut.")
                print("  -> SW801 enfonce, ou ligne D7 coupee / R804.")
                return 1
            print("rearme.")

        # On renvoie au MCU la pose qu'il tient deja : aucun mouvement demande.
        pose = m.lire_tout()
        print("pose tenue par le MCU :", ", ".join("%.0f" % v for v in pose))

        print("\nD4 (EN_CMD) a 1 pendant %.0f s - mesure les rails maintenant."
              % a.duree)
        print("Ctrl+C pour couper avant la fin.\n")
        fin = time.time() + a.duree
        try:
            while time.time() < fin:
                m.envoyer(pose[:5])
                m.pince_deg(pose[5])
                if bool(m.bridge.call("en_arret", timeout=1.0)):
                    print("\nARRET detecte (D7 haut) : rails coupes par le"
                          " firmware.")
                    return 1
                reste = int(fin - time.time())
                print("\r  rails actifs, encore %3d s " % reste, end="",
                      flush=True)
                time.sleep(PERIODE)
        except KeyboardInterrupt:
            pass
        finally:
            m.relacher()
            print("\n\nrelache : D4 a 0, les six rails doivent etre coupes.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="met EN_CMD (D4) a 1 pour mesurer les rails servo")
    p.add_argument("--duree", type=float, default=30.0,
                   help="duree d'activation en secondes (defaut 30)")
    sys.exit(principal(p.parse_args()))
