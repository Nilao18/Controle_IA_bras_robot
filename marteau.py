#!/usr/bin/env python3
"""Marteau RPC : du trafic vers le MCU, et rien d'autre.

Dernier palier de l'echelle de vibration. Les cinq premiers sont propres -
ni les bornes d'impulsion, ni la conversion, ni l'ecriture conditionnelle,
ni le pont demarre, ni la charge par cycle, ni les sept voies attachees ne
font vibrer les servos. Il ne reste que le TRAFIC.

Ce script appelle la methode la plus creuse du sketch echelle_vibration -
`rien`, qui ne fait qu'incrementer un compteur - a la cadence demandee.
Pendant ce temps le sketch tient 90 degres et n'ecrit plus rien. Seul le
transport travaille : interruptions, tampons, reveils du pont.

    python3 marteau.py              # 4 appels par seconde, comme le banc
    python3 marteau.py --hz 20      # cinq fois plus
    python3 marteau.py --hz 1       # cinq fois moins

A FAIRE, dans cet ordre, en ecoutant les servos :

    1. sketch echelle_vibration en palier 6, marteau ARRETE : silence
       attendu, c'est le palier 5 prolonge ;
    2. lancer le marteau a 4 Hz : si la vibration apparait, c'est le trafic ;
    3. Ctrl+C : elle doit disparaitre ;
    4. relancer a 20 Hz, puis a 1 Hz. Si l'intensite suit la cadence, la
       demonstration est complete.

Si la vibration n'apparait a aucune cadence, alors les six paliers sont
propres et la difference est ailleurs que dans tout ce que j'ai enumere -
il faudra repartir du sketch du bras et lui RETIRER des couches, au lieu
d'en ajouter a un sketch nu.
"""

from __future__ import annotations

import argparse
import sys
import time


def principal(a) -> int:
    from bras_servo import Bridge      # meme paquet, meme venv

    hz = max(0.1, min(200.0, float(a.hz)))
    periode = 1.0 / hz

    pont = Bridge()
    if not pont.connect(timeout=5.0):
        raise SystemExit(
            "pas de connexion au routeur Arduino.\n"
            "  le sketch echelle_vibration doit tourner, et avoir atteint"
            " le palier 6\n"
            "  (six va-et-vient, puis immobile a 90 degres)")

    print("marteau a %.4g appel%s par seconde. Ctrl+C pour arreter."
          % (hz, "s" if hz > 1 else ""))
    print("Ecoute les servos : ils tiennent 90 degres et rien ne leur est"
          " ecrit.\n")

    n, refus, debut, dernier_point = 0, 0, time.time(), time.time()
    try:
        while True:
            t = time.time()
            try:
                pont.call("rien", 0.0, timeout=2.0)
                n += 1
            except Exception as e:
                refus += 1
                if refus == 1:
                    print("  appel refuse : %s" % e)
                    print("  le sketch est-il bien echelle_vibration, et au"
                          " palier 6 ?")
            if time.time() - dernier_point >= 2.0:
                dernier_point = time.time()
                ecoule = dernier_point - debut
                print("  %d appels en %.0f s = %.1f Hz reels%s"
                      % (n, ecoule, n / ecoule,
                         "   %d refus" % refus if refus else ""))
            reste = periode - (time.time() - t)
            if reste > 0:
                time.sleep(reste)
    except KeyboardInterrupt:
        ecoule = max(1e-3, time.time() - debut)
        print("\narrete. %d appels en %.0f s = %.1f Hz reels."
              % (n, ecoule, n / ecoule))
        print("La vibration doit cesser maintenant si c'etait le trafic.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="trafic RPC vers le MCU, sans aucun autre effet")
    p.add_argument("--hz", type=float, default=4.0,
                   help="appels par seconde, 0,1 a 200 (defaut 4,"
                        " la cadence du banc)")
    sys.exit(principal(p.parse_args()))
