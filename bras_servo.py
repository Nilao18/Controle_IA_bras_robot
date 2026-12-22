#!/usr/bin/env python3
"""Pilote Python du bras : envoie les angles au STM32 via le Bridge.

Compagnon de sketch/sketch.ino. Le Linux calcule, le MCU applique et garde
les butees, la rampe de vitesse et le watchdog.

    from bras_servo import BrasServo
    from bras_ik import Bras

    b = Bras()
    with BrasServo() as moteurs:
        sol = b.ik(x=-150.0, y=50.0, z=95.0)
        moteurs.envoyer(sol.servos)

Le sketch relache les servos apres 1,5 s sans ordre. Pour tenir une pose,
reenvoyer l'ordre periodiquement : c'est ce que fait `maintenir`.

Autotest :  python3 bras_servo.py --test
"""

from __future__ import annotations

import argparse
import math
import time
from typing import Optional, Sequence

try:
    from arduino.router_bridge import Bridge, RpcError
except ImportError as exc:  # pragma: no cover
    # Neuf fois sur dix le paquet est installe et c'est le venv qui n'est pas
    # charge - un shell neuf, et le prompt sans (hand_env). L'ancien message
    # proposait de reinstaller, ce qui envoyait chercher au mauvais endroit.
    # On distingue donc les deux cas au lieu de supposer.
    import os
    import sys

    _venv = os.path.expanduser("~/hand_env")
    _dedans = sys.prefix != getattr(sys, "base_prefix", sys.prefix)
    if os.path.isdir(_venv) and not _dedans:
        raise SystemExit(
            "l'environnement n'est pas charge dans ce shell"
            " - le prompt n'affiche pas (hand_env).\n"
            "  source ~/hand_env/bin/activate"
        ) from exc
    raise SystemExit(
        "paquet arduino-router-bridge absent de cet environnement.\n"
        "  uv pip install arduino-router-bridge"
    ) from exc

NOMS = ("base", "epaule", "coude", "inclinaison", "rotation", "pince")

# Butees de la pince, relevees sur le bras le 22 decembre 2026.
#
# ATTENTION : 0 degre est mecaniquement atteignable, mais a cette ouverture LES
# MORS SORTENT DE LEUR ENGRENAGE et la pince se demonte. Ne jamais l'envoyer.
# 20 degres est l'ouverture maximale sure ; 180 la fermeture maximale. Le sens
# est donc l'inverse de ce que supposait le code d'origine, et de ce que dit
# encore le commentaire en tete de sketch.ino.
PINCE_OUVERTE = 20.0
PINCE_FERMEE = 180.0

# Ouverture entre les faces des mors a PINCE_OUVERTE. La valeur de 40 mm
# venait de la CAO et correspond a la course a fond, donc a 0 degre : elle est
# trop grande pour la course sure. A REMESURER sur le bras, mors ecartes a
# 20 degres, avant de se fier aux conversions en millimetres.
COURSE_PINCE_MM = 40.0


class BrasServo:
    """Connexion au sketch. S'utilise comme gestionnaire de contexte."""

    def __init__(self, address: Optional[str] = None, timeout: float = 5.0):
        self.bridge = Bridge(address=address) if address else Bridge()
        if not self.bridge.connect(timeout=timeout):
            raise ConnectionError(
                "pas de connexion au routeur Arduino.\n"
                "  - l'utilisateur doit etre dans le groupe arduino-router\n"
                "  - le sketch doit tourner : arduino-cli compile --fqbn arduino:zephyr:unoq --upload sketch/"
            )
        self.derniers: Optional[tuple] = None

    # ------------------------------------------------------------- contexte

    def __enter__(self) -> "BrasServo":
        return self

    def __exit__(self, *exc) -> None:
        self.fermer()

    def fermer(self) -> None:
        try:
            self.relacher()
        except Exception:
            pass
        self.bridge.disconnect()

    # -------------------------------------------------------------- ordres

    def ping(self, timeout: float = 2.0) -> str:
        return self.bridge.call("ping", timeout=timeout)

    def envoyer(self, servos: Sequence[float], timeout: float = 1.0) -> None:
        """Cinq angles servo, dans l'ordre de bras_params.json."""
        if len(servos) < 5:
            raise ValueError("il faut cinq angles")
        v = [float(max(0.0, min(180.0, s))) for s in servos[:5]]
        self.bridge.call("set_angles", *v, timeout=timeout)
        self.derniers = tuple(v)

    def pince_deg(self, angle: float, timeout: float = 1.0) -> None:
        """Angle servo de la pince, borne aux butees sures.

        La borne basse n'est pas 0 mais PINCE_OUVERTE : en dessous les mors
        sortent de leur engrenage. Voir le commentaire en tete de module.
        """
        a = float(max(PINCE_OUVERTE, min(PINCE_FERMEE, angle)))
        self.bridge.call("set_pince", a, timeout=timeout)

    def pince_mm(self, ouverture: float, timeout: float = 1.0) -> None:
        """Ouverture en mm entre les faces des mors, convertie en angle servo.

        0 mm donne PINCE_FERMEE, COURSE_PINCE_MM donne PINCE_OUVERTE. Tant que
        COURSE_PINCE_MM n'a pas ete remesure a 20 degres, cette conversion est
        approximative - utiliser pince_deg pour les reglages fins.
        """
        f = max(0.0, min(1.0, ouverture / COURSE_PINCE_MM))
        self.pince_deg(PINCE_FERMEE - (PINCE_FERMEE - PINCE_OUVERTE) * f,
                       timeout=timeout)

    def lire(self, index: int, timeout: float = 1.0) -> float:
        """Angle reellement applique par le MCU, apres rampe."""
        return float(self.bridge.call("get_angle", int(index), timeout=timeout))

    def lire_tout(self, timeout: float = 1.0) -> list:
        return [self.lire(i, timeout) for i in range(6)]

    def relacher(self, timeout: float = 1.0) -> None:
        """Coupe le signal : les servos ne forcent plus."""
        self.bridge.call("relacher", timeout=timeout)
        self.derniers = None

    def maintenir(self, duree: float, periode: float = 0.5) -> None:
        """Reenvoie la derniere pose pour tenir le watchdog du MCU en vie."""
        if self.derniers is None:
            raise RuntimeError("aucune pose a maintenir")
        fin = time.time() + duree
        while time.time() < fin:
            self.envoyer(self.derniers)
            time.sleep(periode)

    def aller_a(self, servos: Sequence[float], duree: float = 1.5,
                periode: float = 0.04) -> None:
        """Interpolation lineaire depuis la derniere pose, cote Linux.

        La rampe du MCU limite deja la vitesse ; ceci sert a imposer une duree
        de trajet, par exemple pour synchroniser plusieurs axes.
        """
        depart = list(self.derniers) if self.derniers else list(self.lire_tout()[:5])
        arrivee = [float(s) for s in servos[:5]]
        n = max(1, int(duree / periode))
        for k in range(1, n + 1):
            f = k / n
            self.envoyer([d + (a - d) * f for d, a in zip(depart, arrivee)])
            time.sleep(periode)


# ----------------------------------------------------------------- autotest

def _test(args) -> int:
    print("connexion au routeur...")
    with BrasServo() as m:
        print("  ", m.ping())

        from bras_ik import Bras
        b = Bras()

        cibles = [(-100.0, 0.0), (-200.0, 0.0), (-280.0, 0.0)]
        for rayon, _ in cibles:
            sol = b.ik(b.base[0] + rayon, b.base[1], b.table_z + 10.0)
            if sol is None:
                print(f"  R={abs(rayon):.0f} mm : hors d'atteinte")
                continue
            s = sol.arrondi(1)
            print(f"  R={abs(rayon):.0f} mm -> " +
                  "  ".join(f"{n}={v:.1f}" for n, v in zip(NOMS, s)))
            if not args.sec:
                m.aller_a(s, duree=1.5)
                m.maintenir(0.6)
                applique = m.lire_tout()
                print("      applique par le MCU : " +
                      "  ".join(f"{n}={v:.1f}" for n, v in zip(NOMS, applique)))

        if not args.sec:
            print("  ouverture de la pince")
            for mm in (0, 20, 40, 0):
                m.pince_mm(mm)
                time.sleep(0.6)

        print("  relachement")
    print("termine")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--test", action="store_true", help="autotest complet")
    p.add_argument("--sec", action="store_true",
                   help="ne bouge aucun servo, calcule et affiche seulement")
    a = p.parse_args()
    if not a.test:
        p.print_help()
        raise SystemExit(0)
    raise SystemExit(_test(a))
