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

# Pince : butees et correspondance angle <-> ouverture, relevees sur le bras
# le 22 decembre 2026 et rangees dans bras_params.json, section "pince".
#
# ATTENTION : 0 degre est mecaniquement atteignable, mais a cette ouverture LES
# MORS SORTENT DE LEUR ENGRENAGE et la pince se demonte. Ne jamais l'envoyer.
#
#     20 deg  ->  43 mm   ouverture maximale sure
#    170 deg  ->   2 mm   fermeture maximale retenue
#
# Le sens est l'inverse de ce que supposait le code d'origine, et de ce que dit
# encore le commentaire en tete de sketch.ino ("0 = fermee").
#
# La conversion en millimetres interpole LINEAIREMENT entre ces deux points.
# Si les mors pivotent au lieu de coulisser, la vraie loi est sinusoidale et
# l'ecart est maximal au milieu de course : a verifier par une mesure a 95 deg.

def _params_pince() -> dict:
    """Mesures de la pince, lues dans bras_params.json s'il est accessible."""
    v = {"servo_ouverte": 20.0, "servo_fermee": 170.0,
         "mm_ouverte": 43.0, "mm_fermee": 2.0}
    try:
        import json
        import os
        chemin = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "bras_params.json")
        with open(chemin, encoding="utf-8") as f:
            lu = json.load(f).get("pince", {})
        v.update({k: float(lu[k]) for k in v if k in lu})
    except Exception:
        pass        # fichier absent ou illisible : on garde les valeurs ci-dessus
    return v


_PINCE_P = _params_pince()
PINCE_OUVERTE = _PINCE_P["servo_ouverte"]
PINCE_FERMEE = _PINCE_P["servo_fermee"]
PINCE_MM_OUVERTE = _PINCE_P["mm_ouverte"]
PINCE_MM_FERMEE = _PINCE_P["mm_fermee"]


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

        Interpolation lineaire entre les deux points mesures : 43 mm a 20 deg,
        2 mm a 170 deg. Une demande hors de cet intervalle est ramenee dedans -
        la pince ne se ferme pas a 0 mm, les mors se touchent a 2 mm.
        """
        mm = max(PINCE_MM_FERMEE, min(PINCE_MM_OUVERTE, float(ouverture)))
        f = ((PINCE_MM_OUVERTE - mm)
             / max(PINCE_MM_OUVERTE - PINCE_MM_FERMEE, 1e-9))
        self.pince_deg(PINCE_OUVERTE + (PINCE_FERMEE - PINCE_OUVERTE) * f,
                       timeout=timeout)

    def lire(self, index: int, timeout: float = 1.0) -> float:
        """Angle reellement applique par le MCU, apres rampe."""
        return float(self.bridge.call("get_angle", int(index), timeout=timeout))

    def lire_tout(self, timeout: float = 1.0) -> list:
        return [self.lire(i, timeout) for i in range(6)]

    def vitesse(self, facteur: float, timeout: float = 2.0) -> float:
        """Bride la rampe du firmware. 1,0 = pleine vitesse, 0,05 = mini.

        C'est le seul frein commun aux deux modes : la molette
        `vitesse_max_deg_s` du pilotage camera ne borne que la consigne
        calculee cote Linux, alors que celui-ci agit sur la rampe du MCU
        et vaut donc aussi pour les curseurs.
        """
        f = max(0.05, min(1.0, float(facteur)))
        self.bridge.call("facteur_vitesse", f, timeout=timeout)
        return f

    def en_arret(self, timeout: float = 2.0) -> bool:
        """Vrai si le bouton d'urgence a coupe les rails."""
        return bool(self.bridge.call("en_arret", timeout=timeout))

    def rearmer(self, timeout: float = 2.0) -> bool:
        """Remet sous tension. Echoue tant que le bouton est enfonce.

        Le reamorcage est volontairement manuel : relacher le bouton ne
        suffit pas, sinon le bras repartirait sous la main qui vient de
        l'arreter.
        """
        return bool(self.bridge.call("rearmer", timeout=timeout))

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
