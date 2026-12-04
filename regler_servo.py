#!/usr/bin/env python3
"""Reglage d'un servo a la fois, pour monter le bras et relever les butees.

Pourquoi cet outil existe. Pour monter le bras il faut verrouiller le
palonnier de chaque servo sur sa piece, et pour le verrouiller il faut
d'abord amener le servo a la position choisie comme reference. Ensuite
seulement on peut balayer la course et relever ses deux limites - les
fameuses BUTEE_MIN et BUTEE_MAX du firmware, qui valent encore 0 et 180 et
n'interdisent donc rien.

Ce qu'il ne faut PAS attendre de la carte pour cela. Les 6 V et les 10 A de
la carte de puissance sont dimensionnes pour six servos en charge, avec
leurs courants de blocage. Ici le bras n'est pas monte : le servo ne tourne
que son propre arbre, donc il tire quelques centaines de milliamperes
pendant le deplacement et presque rien en maintien.

    Une alimentation de 5 V et 1 a 2 A suffit, et 5 V tombe dans la plage
    des trois modeles a la fois : MS62 4,8-8,4 V, XD065 5,0-7,4 V,
    MG90S 3,7-6,0 V.

    JAMAIS depuis la broche 5 V de l'UNO Q, qui ne tient pas ce courant.
    Les MASSES DOIVENT ETRE RELIEES entre l'alimentation du servo et la
    carte, sinon l'impulsion n'a pas de reference et le servo part n'importe
    ou - c'est l'erreur classique, et elle ressemble a un servo defectueux.

Deroulement, un servo a la fois :

    1. servo NON alimente, son signal relie a la broche de son axe ;
    2. lancer cet outil et choisir l'axe ;
    3. alimenter le servo - il rejoint la consigne courante ;
    4. ajuster avec + et - jusqu'a la position de reference, puis
       `zero` pour la noter, et verrouiller le palonnier ;
    5. balayer dans un sens jusqu'a la limite mecanique, `min`, puis dans
       l'autre, `max` ;
    6. `suivant` pour l'axe d'apres, ou `q` pour enregistrer et sortir.

Le releve est ecrit dans ~/bras_butees.json. Il ne touche pas au firmware :
c'est une matiere a reporter dans BUTEE_MIN et BUTEE_MAX apres relecture.

La consigne est reenvoyee en continu, parce que le MCU relache les servos
apres 1,5 s de silence. Sortir de l'outil relache donc le bras.

    python3 regler_servo.py
    python3 regler_servo.py --axe 3
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import sys
import threading
import time
from typing import Optional

NOMS = ["base", "epaule", "coude", "inclinaison", "rotation", "pince"]
RELEVE = os.path.expanduser("~/bras_butees.json")
PERIODE = 0.25          # bien sous les 1,5 s du watchdog
PAS_FIN = 1.0
PAS_GROS = 5.0

AIDE = """
  +        +1 deg          ++       +5 deg
  -        -1 deg          --       -5 deg
  <nombre> angle absolu, 0 a 180
  zero     noter cette position comme reference du palonnier
  min      noter cette position comme limite basse
  max      noter cette position comme limite haute
  etat     rappeler le releve de cet axe
  suivant  passer a l'axe d'apres
  relache  couper le signal (le MCU relache apres 1,5 s)
  q        enregistrer et sortir
"""


def _lecteur(q: "queue.Queue[str]") -> None:
    """Lit stdin dans un fil a part : la consigne doit continuer de partir
    pendant qu'on attend une touche."""
    for ligne in sys.stdin:
        q.put(ligne.strip())
    q.put("q")


def charger() -> dict:
    try:
        with open(RELEVE, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def garder(d: dict) -> None:
    try:
        with open(RELEVE, "w", encoding="utf-8") as f:
            json.dump(d, f, indent=2, ensure_ascii=False)
        print(f"  releve enregistre dans {RELEVE}")
    except Exception as e:
        print(f"  echec de l'enregistrement : {e}")


def resume(releve: dict, i: int) -> str:
    d = releve.get(NOMS[i], {})
    morceaux = [f"{k} {d[k]:.1f}" for k in ("zero", "min", "max") if k in d]
    return "  ".join(morceaux) if morceaux else "rien de note"


def principal(a) -> int:
    from bras_servo import BrasServo

    releve = charger()
    print(__doc__.split("Deroulement")[0].rstrip())
    print("tape 'aide' pour les commandes\n")

    q: "queue.Queue[str]" = queue.Queue()
    threading.Thread(target=_lecteur, args=(q,), daemon=True).start()

    with BrasServo() as m:
        print("  ", m.ping())

        # On part de ce que le MCU croit : ainsi rien ne bouge au premier
        # envoi, et le servo rejoindra cette valeur quand on l'alimentera.
        pose = [float(v) for v in m.lire_tout()[:6]]
        i = max(0, min(5, int(a.axe)))
        actif = True

        print(f"\naxe {i} - {NOMS[i]} a {pose[i]:.1f} deg   ({resume(releve, i)})")
        print("alimente le servo maintenant ; il va rejoindre cette valeur.")

        while True:
            if actif:
                try:
                    m.envoyer(pose[:5])
                    m.pince_deg(pose[5])
                except Exception as e:
                    print(f"  envoi refuse : {e}")

            try:
                cmd = q.get(timeout=PERIODE)
            except queue.Empty:
                continue

            if cmd in ("q", "quit"):
                break
            if cmd in ("aide", "help", "?"):
                print(AIDE)
            elif cmd == "relache":
                actif = False
                try:
                    m.relacher()
                except Exception:
                    pass
                print("  signal coupe - 'aide' puis une commande pour reprendre")
            elif cmd == "suivant":
                i = (i + 1) % 6
                actif = True
                print(f"\naxe {i} - {NOMS[i]} a {pose[i]:.1f} deg"
                      f"   ({resume(releve, i)})")
            elif cmd == "etat":
                print(f"  {NOMS[i]} a {pose[i]:.1f} deg   ({resume(releve, i)})")
            elif cmd in ("zero", "min", "max"):
                releve.setdefault(NOMS[i], {})[cmd] = round(pose[i], 1)
                garder(releve)
                print(f"  {NOMS[i]} : {cmd} note a {pose[i]:.1f} deg")
            else:
                d = {"+": PAS_FIN, "-": -PAS_FIN,
                     "++": PAS_GROS, "--": -PAS_GROS}.get(cmd)
                if d is not None:
                    pose[i] = max(0.0, min(180.0, pose[i] + d))
                else:
                    try:
                        pose[i] = max(0.0, min(180.0, float(cmd.replace(",", "."))))
                    except ValueError:
                        print("  commande inconnue - 'aide'")
                        continue
                actif = True
                print(f"  {NOMS[i]} -> {pose[i]:.1f} deg")

    garder(releve)
    print("\nreleve final :")
    for k in range(6):
        print(f"  {NOMS[k]:<12} {resume(releve, k)}")
    print("\nA reporter a la main dans BUTEE_MIN et BUTEE_MAX du sketch,")
    print("apres relecture - cet outil ne touche pas au firmware.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="reglage d'un servo a la fois")
    p.add_argument("--axe", type=int, default=0,
                   help="axe de depart, 0 base a 5 pince")
    sys.exit(principal(p.parse_args()))
