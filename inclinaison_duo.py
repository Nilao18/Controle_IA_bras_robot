#!/usr/bin/env python3
"""Banc des DEUX servos d'inclinaison du poignet, ensemble, sur leurs vraies
broches.

L'inclinaison du poignet porte deux servos montes face a face, parce qu'un
seul etait trop faible. Ce script les amene a la consigne voulue et les y
tient, pour verifier avant montage qu'ils tirent bien dans le meme sens
mecanique - et pas l'un contre l'autre, ce qui casserait le poignet.

    python3 inclinaison_duo.py                # consigne 0
    python3 inclinaison_duo.py --angle 90     # le point de montage, voir plus bas
    python3 inclinaison_duo.py --min 60 --max 120   # bride la course

CABLAGE

    servo inclinaison 1  signal -> D9      l'axe 3 du firmware
    servo inclinaison 2  signal -> D2      le jumeau
    les deux +                  -> alimentation 5,0 V, via le fusible
    les deux -                  -> alimentation ET une broche GND de l'UNO Q

    D7 -> GND       sinon le firmware reste verrouille en ARRET
    D8 -> GND       sinon il croit la pince en prise

Ce sont les broches reelles de la carte de puissance, pas une broche de banc :
le firmware pilote deja les deux, et c'est lui qui applique le miroir. Le
script ne commande donc qu'un seul axe, l'inclinaison, et le second servo
suit. On teste ainsi exactement ce qui tournera sur le bras monte.

LE MIROIR, ET LE POINT DE MONTAGE

Le firmware ecrit sur le jumeau l'angle complementaire :

    angle_jumeau = 180 - angle_inclinaison

C'est ce qu'exige un montage face a face : vus de l'exterieur, les deux
servos tournent en sens oppose pour que le joint, lui, aille dans un seul
sens. La somme des deux largeurs d'impulsion reste donc constante, 3000 us.

D'ou une consequence a ne pas rater : A LA CONSIGNE 0, LE JUMEAU EST A 180
DEGRES, pas a 0. Les palonniers ne peuvent pas etre poses tous les deux a 0.

    La seule consigne ou les deux servos sont au MEME angle mecanique est 90.
    C'est la, et nulle part ailleurs, qu'il faut poser les deux palonniers si
    on les veut symetriques - puis monter le joint dans cette position.

Si les palonniers ont ete poses a 0 au banc un par un, celui du jumeau est a
reprendre : lance ce script avec --angle 90 et repose-le.

LE FUSIBLE EST LE TEMOIN

Deux servos a vide qui bougent ensemble tirent quelques centaines de
milliamperes. S'ils se battent, les deux calent en meme temps et le courant
part a plusieurs amperes : le fusible fond. C'est le resultat du test, pas une
panne. Ne le remplace pas par un calibre plus gros pour "voir si ca passe" -
ce qui lacherait ensuite serait le pignon de sortie, ou le poignet.

CE QUE LE SCRIPT NE PEUT PAS VOIR

Le MCU ne renvoie que l'angle de l'axe 3. Le jumeau n'a ni cible ni retour
propre : son angle est calcule a l'ecriture. Le script affiche donc la valeur
qu'il DEVRAIT avoir, et ne peut pas confirmer qu'il l'a. Celui qui verifie,
c'est toi, en regardant les deux palonniers.

DEROULEMENT

    1. cavaliers D7 et D8 a la masse ;
    2. les deux servos branches, D9 et D2, PAS encore alimentes ;
    3. lancer le script - la consigne est etablie avant la puissance ;
    4. alimenter : les deux rejoignent la consigne ;
    5. verifier a la main, SERVOS DEMONTES, qu'ils vont dans le meme sens
       mecanique - 'balayage' fait l'aller-retour pour ca ;
    6. seulement ensuite, monter le joint.

COMMANDES

    +  -      1 degre
    ++ --     5 degres
    <nombre>  consigne absolue
    montage   aller a 90, le seul angle commun aux deux servos
    balayage [passes] [deg/s]
              aller-retours lents entre min et max, pour les regarder
              suivre ; par defaut 3 passes a 40 deg/s, 'balayage 5 20'
              pour cinq aller-retours a 20 deg/s
    trame <Hz|us>
              frequence de trame des servos ; 'trame 100' pour 100 Hz,
              'trame 50' pour revenir au nominal. C'est la derniere limite
              a la finesse du mouvement.
    reecriture off|on   reecrire ou non une largeur inchangee
    impulsion [nombre]
              mesurer la largeur et la periode REELLEMENT emises, par un
              cavalier de la sortie a observer vers D12 ; a faire a 45 deg
    cadence   mesurer la periode reelle de la boucle du firmware
    tenue     mesurer si le firmware tient vraiment un angle fige
    etat      rappeler consigne, angle lu et angle attendu du jumeau
    relache   couper le signal (le MCU relache apres 1,5 s)
    q         sortir
"""

from __future__ import annotations

import argparse
import queue
import sys
import threading
import time

from servos_zero import desarmer      # meme verrou d'arret a lever

BROCHE_INCL = "D9"          # BROCHE[3] du sketch
BROCHE_JUMEAU = "D2"        # BROCHE_JUMEAU du sketch
AXE = 3                     # IDX_INCL

MONTAGE = 90.0              # le seul angle ou les deux servos coincident
# Periode de rafraichissement de la consigne. Elle ne sert qu'a nourrir le
# watchdog de 1,5 s du firmware : la cible, elle, est memorisee. Inutile donc
# de marteler le MCU - chaque appel coute une latence, et c'est elle qui
# hachait le balayage de la premiere version. C'est aussi le delai d'attente
# du clavier, mais une touche reveille la boucle sans attendre la fin.
PERIODE = 0.5
PAS_FIN, PAS_GROS = 1.0, 5.0
V_MAX_INCL = 250.0          # doit suivre V_MAX[IDX_INCL] du sketch, en deg/s
# Zone morte du servo, fiche TowerPro MG90S. C'est le bon critere pour juger
# une dispersion d'impulsion : en dessous, le servo ne peut pas reagir, quel
# que soit le tremblement mesure. Les MS62 et XD065 annoncent 3 us.
ZONE_MORTE_US = 5.0
PASSES = 3                  # aller-retours par balayage, si rien n'est dit
VITESSE = 40.0              # deg/s du balayage, si rien n'est dit
# doit suivre REPOS[] du sketch. Releve du 22/12/2026, bras monte : epaule
# 180 = bras replie (bras_params.json, ref 180 sens +1 ; 0 est le bras tendu),
# pince 20 = ouverture maximale sure, sous laquelle les mors sortent de leur
# engrenage.
REPOS = [90.0, 180.0, 0.0, 90.0, 90.0, 20.0]


def miroir(angle: float) -> float:
    """L'angle du jumeau, tel que le firmware l'ecrit. Voir ecrire_jumeau()."""
    return 180.0 - angle


def _lecteur(q: "queue.Queue[str]") -> None:
    """stdin dans un fil a part : la consigne doit continuer de partir
    pendant qu'on attend une touche, sinon le watchdog relache."""
    for ligne in sys.stdin:
        q.put(ligne.strip())
    q.put("q")


COUTS: list = []        # ms par envoi, pour mesurer au lieu de supposer


def envoyer(m, pose) -> bool:
    """Un seul appel RPC par envoi.

    La pince ne bouge pas de tout ce banc : l'envoyer a chaque tour doublait
    le trafic vers le MCU pour rien, et chaque appel coute une latence qui
    n'est ni nulle ni reguliere. Elle est posee une fois au demarrage.
    """
    t = time.time()
    try:
        m.envoyer(pose[:5])
    except Exception as e:
        print("  envoi refuse : %s" % e)
        return False
    COUTS.append((time.time() - t) * 1000.0)
    del COUTS[:-200]
    return True


def cout() -> str:
    if not COUTS:
        return "aucun envoi mesure"
    return ("envoi %.1f ms en moyenne, %.1f au pire, sur %d"
            % (sum(COUTS) / len(COUTS), max(COUTS), len(COUTS)))


def alerter_watchdog() -> None:
    """Un envoi tres lent expliquerait a lui seul lenteur ET saccade.

    Si l'intervalle entre deux consignes depasse les 1,5 s du watchdog, le
    firmware detache, puis rattache a l'envoi suivant - et chaque
    rattachement rouvre 1,5 s de reprise bridee a 25 %. Le bras serait alors
    lent en permanence et repartirait par secousses, sans que rien ne soit
    casse. Autant le dire si la mesure s'en approche.
    """
    if COUTS and max(COUTS) > 500.0:
        print("    un envoi a pris %.0f ms. Au-dela de 1,5 s le firmware"
              " detache," % max(COUTS))
        print("    puis rebride a 25 % a chaque rattachement : ce serait"
              " lent et saccade")
        print("    sans qu'aucun servo n'ait de probleme.")


def attendre_arrivee(m, pose, visee: float) -> None:
    """Attend que l'axe 3 rejoigne la consigne, au lieu d'un delai fixe.

    Apres chaque attachement le firmware bride vitesse et acceleration a
    25 % pendant 1,5 s : le trajet depuis la pose de repos prend plusieurs
    secondes, et une lecture trop tot crierait a l'erreur sur un mouvement
    parfaitement normal.
    """
    lu, bouge = float("nan"), False
    fin = time.time() + 6.0
    while time.time() < fin:
        envoyer(m, pose)
        time.sleep(PERIODE)
        try:
            v = float(m.lire(AXE))
        except Exception:
            return
        if not (v != v) and abs(v - lu) > 0.05:
            bouge = True
        lu = v
        if abs(lu - visee) <= 1.0:
            break

    if abs(lu - visee) <= 1.0:
        print("  l'axe 3 tient %.1f deg   ->  %s %.1f   %s %.1f"
              % (lu, BROCHE_INCL, lu, BROCHE_JUMEAU, miroir(lu)))
    elif bouge:
        print("\n  l'axe 3 est a %.1f deg et bouge encore vers %.1f."
              % (lu, visee))
        print("  Laisse-lui le temps.\n")
    else:
        print("\n  ATTENTION : l'axe 3 reste a %.1f deg et ne bouge pas." % lu)
        print("  A verifier, dans cet ordre :")
        print("    - D7 relie a GND, et D8 aussi ;")
        print("    - les servos alimentes, masses communes avec l'UNO Q ;")
        print("    - aucun autre programme ne parle au MCU (bras_main.py).\n")


def balayage(m, pose, bas: float, haut: float,
             passes: int = 3, degres_s: float = 40.0) -> None:
    """Aller-retour lent, repete, pour REGARDER les deux servos.

    Deux choses a obtenir en meme temps : lent, et fluide.

    Lent ne s'obtient pas en avancant la consigne par petits pas depuis ici.
    La rampe du firmware va a V_MAX, six fois plus vite : elle rattrape
    chaque cible intermediaire et s'arrete entre deux envois, ce qui donne
    exactement la saccade de la premiere version de ce balayage. Le levier
    est donc dans le firmware - facteur_vitesse - qui ralentit la RAMPE et
    laisse le mouvement etre un seul trajet continu.

    Le facteur est remis a 1 en sortant, y compris sur Ctrl+C : on ne laisse
    pas le MCU bride derriere soi.
    """
    facteur = max(0.05, min(1.0, degres_s / V_MAX_INCL))
    reel = facteur * V_MAX_INCL
    try:
        m.bridge.call("facteur_vitesse", facteur, timeout=2.0)
    except Exception as e:
        print("  le firmware ne connait pas 'facteur_vitesse' : %s" % e)
        print("  reflashe le sketch, le facteur vient d'etre ajoute.")
        return

    depart = pose[AXE]
    print("  balayage : %d aller-retours %.0f <-> %.0f deg a ~%.0f deg/s"
          % (passes, bas, haut, reel))
    if abs(reel - degres_s) > 1.0:
        print("  (%.0f deg/s demandes, borne a %.0f : le facteur va de 5"
              " a 100 %% de %.0f)" % (degres_s, reel, V_MAX_INCL))
    print("  Ctrl+C pour arreter.")

    try:
        for n in range(1, passes + 1):
            for cible in (bas, haut):
                aller(m, pose, cible, reel, "%d/%d" % (n, passes))
        aller(m, pose, depart, reel, "retour")
    except KeyboardInterrupt:
        print("\n  balayage interrompu, consigne %.1f deg" % pose[AXE])
    finally:
        try:
            m.bridge.call("facteur_vitesse", 1.0, timeout=2.0)
            print("  vitesse rendue a 100 %")
        except Exception:
            print("  ATTENTION : le facteur de vitesse n'a pas pu etre"
                  " remis a 1.")
    print("  balayage fini a %.1f deg   (%s)" % (pose[AXE], cout()))
    alerter_watchdog()


def aller(m, pose, cible: float, degres_s: float, etiquette: str) -> None:
    """Envoie une destination et attend l'arrivee, en nourrissant le watchdog.

    Le delai d'attente suit la distance et la vitesse reelle : a 20 deg/s un
    trajet de 180 deg demande neuf secondes, et un plafond fixe de douze
    secondes crierait a l'echec sur un balayage lent parfaitement normal.
    """
    try:
        avant = float(m.lire(AXE))
    except Exception:
        avant = pose[AXE]
    pose[AXE] = cible
    envoyer(m, pose)

    marge = 2.0 + abs(cible - avant) / max(1.0, degres_s) * 2.0
    t0, lu, fin = time.time(), avant, time.time() + marge
    while time.time() < fin:
        time.sleep(0.4)                 # bien sous les 1,5 s du watchdog
        envoyer(m, pose)
        try:
            lu = float(m.lire(AXE))
        except Exception:
            break
        if abs(lu - cible) <= 1.0:
            break

    dt = time.time() - t0
    print("    %-7s %5.0f deg   parcouru %3.0f deg en %4.1f s   (~%3.0f deg/s)"
          % (etiquette, cible, abs(lu - avant), dt,
             abs(lu - avant) / dt if dt > 0.01 else 0.0))


US_PAR_DEG = (2500.0 - 500.0) / 180.0   # US_MAX - US_MIN du sketch


def tenue(m, pose, duree: float = 3.0) -> None:
    """Le MCU bouge-t-il sa propre consigne quand l'axe est cense tenir ?

    `lire` renvoie `courant[i]`, c'est-a-dire l'angle exact dont le firmware
    derive la largeur d'impulsion. S'il est fige, les servos recoivent une
    impulsion constante et une vibration ne peut alors venir que de
    l'electrique ou du mecanique - alimentation sans reservoir, ou les deux
    servos qui se poussent l'un l'autre. S'il bouge, meme d'un dixieme de
    degre, c'est la rampe qui oscille : un dixieme de degre vaut 11 us, ce
    qu'un servo voit tres bien.

    Separer les deux est tout l'objet de cette mesure. Sans elle on ne
    pourrait que supposer.
    """
    print("  mesure de la tenue sur %.0f s, ne touche a rien..." % duree)
    # Seuls set_angles et set_pince rafraichissent le watchdog du firmware,
    # pas get_angle : une mesure de plus de 1,5 s sans renvoyer la consigne
    # ferait detacher les servos en plein milieu, et on mesurerait le
    # relachement plutot que la tenue.
    vus, fin = [], time.time() + duree
    prochain_envoi = 0.0
    while True:
        maintenant = time.time()
        if maintenant >= fin:
            break
        if maintenant >= prochain_envoi:
            envoyer(m, pose)
            prochain_envoi = maintenant + 0.5
        try:
            vus.append(float(m.lire(AXE)))
        except Exception as e:
            print("  lecture refusee : %s" % e)
            return
        time.sleep(0.02)            # ~50 lectures par seconde, sans noyer le pont
    if not vus:
        return

    bas, haut = min(vus), max(vus)
    ecart = haut - bas
    print("    %d lectures   consigne %.2f   lu de %.2f a %.2f"
          % (len(vus), pose[AXE], bas, haut))
    print("    ecart %.3f deg = %.1f us d'impulsion" % (ecart, ecart * US_PAR_DEG))
    if ecart < 0.01:
        print("    La consigne du firmware est FIGEE : la largeur demandee"
              " est constante.")
        print("    La vibration ne vient donc pas de la valeur envoyee."
              " Reste a savoir")
        print("    si c'est de la REECRIRE qui gene : 'reecriture off'.")
    else:
        print("    La consigne du firmware BOUGE : la rampe n'est pas stable"
              " a l'arret.")
        print("    C'est elle qu'il faut corriger, pas le cablage.")


def us_pour(angle: float) -> float:
    """Largeur d'impulsion d'un angle, comme largeur() du sketch."""
    return 500.0 + angle / 180.0 * 2000.0


def impulsion(m, pose, cmd: str) -> None:
    """Mesure ce que la broche EMET, et non ce que la rampe demande.

    CABLAGE : un cavalier de la sortie a observer vers D12. D9 pour le servo
    d'inclinaison, D2 pour son jumeau. A faire a 45 degres et non a 90 : au
    neutre les deux sorties valent 1500 us et seraient indiscernables, tandis
    qu'a 45 degres D9 doit donner 1000 us et D2 son miroir, 2000.

    LE JUGEMENT SE FAIT CONTRE UN ETALON, pas contre un seuil choisi
    d'avance. La periode de trame est cadencee par un timer : sa valeur vraie
    est stable au quartz pres, donc la dispersion qu'on en MESURE est le
    plancher de bruit de l'instrument. On y compare la dispersion de largeur.

    C'est la lecon de la premiere version, qui scrutait la broche en boucle :
    elle annoncait 47 us de dispersion de largeur - et 36 us sur la periode.
    Les deux etaient du bruit, et le verdict "l'impulsion tremble" n'avait
    aucune valeur. Un digitalRead coute 4,9 us sur cette carte.
    """
    mots = cmd.split()[1:]
    try:
        n = int(mots[0]) if mots else 200
    except ValueError:
        print("  'impulsion [nombre]', par exemple 'impulsion 300'")
        return

    direct, reflet = us_pour(pose[AXE]), us_pour(miroir(pose[AXE]))
    print("  cavalier attendu : la sortie a observer vers D12.")
    print("  a %.0f deg, D9 doit donner %.0f us et D2 %.0f us"
          % (pose[AXE], direct, reflet))
    if abs(direct - reflet) < 50.0:
        print("  ATTENTION : a cet angle les deux sorties sont"
              " indiscernables.")
        print("  Tape 45 avant de mesurer, puis relance 'impulsion'.")
    print("  mesure de %d impulsions, horodatees par interruption..." % n)

    envoyer(m, pose)                # servos attaches et emettant
    r = _mesurer(m, "mesurer_impulsion", n)
    if r is None:
        return
    if "aucun front" in r:
        print("    " + r)
        print("    Repli sur la scrutation, moins fine mais sans"
              " interruption...")
        r = _mesurer(m, "mesurer_scrutation", n)
        if r is None:
            return
    print("    " + r)
    envoyer(m, pose)                # le watchdog, apres une mesure bloquante

    if "aucun" in r or "aucune" in r:
        print("    Verifie le cavalier vers D12, et renvoie une consigne"
              " (tape 45) avant de relancer.")
        return

    moy = _nombre_apres(r, "moy")
    if moy is not None:
        quelle = "D9" if abs(moy - direct) <= abs(moy - reflet) else "D2"
        attendu = direct if quelle == "D9" else reflet
        print("    Largeur conforme a %s : %.0f us attendus, %.0f mesures,"
              " ecart %.0f." % (quelle, attendu, moy, abs(moy - attendu)))

    e_l, e_p = _ecarts(r)
    if e_l is None:
        return
    print("    Dispersion de largeur %.0f us = %.2f deg."
          % (e_l, e_l / US_PAR_DEG))
    if e_p is None:
        print("    Pas de periode mesuree : sans cet etalon je ne peux pas"
              " juger. Relance.")
        return
    print("    Plancher de bruit, mesure sur la periode : %.0f us." % e_p)

    if e_l <= max(e_p * 1.5, ZONE_MORTE_US):
        print("    La largeur ne disperse pas plus que l'etalon :"
              " L'IMPULSION EMISE EST PROPRE.")
        print("    La vibration ne vient donc pas de la generation"
              " d'impulsion.")
        print("    Il ne reste que le servo lui-meme - et tes neufs"
              " trancheront.")
    else:
        print("    La largeur disperse %.1f fois plus que l'etalon."
              % (e_l / max(1.0, e_p)))
        print("    L'impulsion emise tremble alors que la consigne est"
              " figee : la generation")
        print("    d'impulsion est en cause, et le correctif est de mon cote"
              " - ecrire le")
        print("    creneau a la main sur un timer materiel.")


def _mesurer(m, methode: str, n: int):
    try:
        return str(m.bridge.call(methode, n, timeout=20.0))
    except Exception as e:
        print("  le firmware ne connait pas '%s' : %s" % (methode, e))
        print("  reflashe le sketch.")
        return None


def _ecarts(texte: str):
    """Les deux 'ecart' de la chaine : largeur d'abord, periode ensuite."""
    morceaux = texte.replace(":", " ").split()
    trouves = []
    for i, x in enumerate(morceaux):
        if x == "ecart" and i + 1 < len(morceaux):
            try:
                trouves.append(float(morceaux[i + 1]))
            except ValueError:
                pass
    return (trouves[0] if trouves else None,
            trouves[1] if len(trouves) > 1 else None)


def _nombre_apres(texte: str, mot: str):
    """Premier nombre qui suit `mot` dans la chaine renvoyee par le MCU."""
    morceaux = texte.replace(":", " ").split()
    for i, x in enumerate(morceaux):
        if x == mot and i + 1 < len(morceaux):
            try:
                return float(morceaux[i + 1])
            except ValueError:
                return None
    return None


def trame(m, cmd: str) -> None:
    """Regle la frequence de trame des servos.

    C'est la derniere limite a la finesse du mouvement. Le servo ne lit
    qu'une largeur par trame : a 50 Hz et 80 deg/s il recoit 1,6 degre d'un
    coup, soit 18 us, pres de quatre fois sa zone morte. Il bouge, il
    attend, il bouge. Augmenter la cadence de la rampe n'y change rien - elle
    tourne deja a 183 Hz, mesure faite - parce que la limite est la trame.

    Doubler la frequence divise le pas par deux.

    PRUDENCE : le MG90S est analogique et concu pour 50 Hz. 100 Hz passe
    couramment ; au-dela, ecoute-le et touche-le pour voir s'il chauffe. En
    cas de doute, 'trame 50'.
    """
    mots = cmd.split()[1:]
    if not mots:
        print("  'trame 100' pour 100 Hz, ou 'trame 10000' pour 10000 us")
        return
    try:
        v = float(mots[0].replace(",", "."))
    except ValueError:
        print("  'trame 100' pour 100 Hz, ou 'trame 10000' pour 10000 us")
        return

    # Sous 1000, c'est une frequence ; au-dessus, une periode en us.
    us = 1000000.0 / v if v < 1000.0 else v
    us = max(3000.0, min(20000.0, us))
    try:
        m.bridge.call("periode_trame", us, timeout=2.0)
    except Exception as e:
        print("  le firmware ne connait pas 'periode_trame' : %s" % e)
        print("  reflashe le sketch.")
        return
    print("  trame %.0f us, soit %.0f Hz" % (us, 1000000.0 / us))
    print("  pas par trame a 80 deg/s : %.2f deg = %.0f us d'impulsion"
          % (80.0 * us / 1e6, 80.0 * us / 1e6 * US_PAR_DEG))
    print("  (zone morte du servo : %.0f us)" % ZONE_MORTE_US)


def reecriture(m, cmd: str) -> None:
    """Reecrire ou non une largeur d'impulsion qui n'a pas change.

    `tenue` a montre une consigne figee au centieme de degre : la largeur
    demandee est constante, et la cause de la vibration n'est pas la valeur.
    Reste le fait de la REECRIRE a chaque cycle. Selon l'implementation de
    Servo, writeMicroseconds peut relancer la periode PWM en cours, et
    produire une impulsion tronquee ou rallongee toutes les 20 ms - soit
    exactement un tremblement a 50 Hz.

    Trois issues, et elles se distinguent a l'oeil :

        tient sans vibrer  -> c'etait la reecriture, et c'est regle ;
        devient mou        -> cette implementation a besoin d'etre
                              rafraichie ; il faudra rendre la periode
                              exacte plutot que de cesser d'ecrire ;
        tient et vibre     -> la cause est dans le servo - zone morte et jeu
                              de pignons - et aucun code n'y changera rien.
    """
    mot = cmd.split()[-1].lower()
    if mot in ("off", "non", "0"):
        continu = False
    elif mot in ("on", "oui", "1"):
        continu = True
    else:
        print("  'reecriture off' pour n'ecrire que sur changement,"
              " 'reecriture on' pour revenir")
        return
    try:
        m.bridge.call("ecriture_continue", continu, timeout=2.0)
    except Exception as e:
        print("  le firmware ne connait pas cette methode : %s" % e)
        print("  reflashe le sketch.")
        return
    print("  ecriture %s"
          % ("a chaque cycle" if continu else "seulement sur changement"))
    print("  Regarde les servos : s'ils tiennent sans vibrer, c'etait la"
          " reecriture.")
    print("  S'ils deviennent mous, Servo a besoin d'etre rafraichi -"
          " dis-le moi.")


def cadence(m, pose, duree: float = 4.0) -> None:
    """La boucle du firmware tient-elle vraiment ses 20 ms ?

    PERIODE_MS ne garantit qu'un minimum : `dernier_cycle = t` cale le
    prochain cycle sur l'instant courant. Si loop() est appelee plus
    rarement, ou si son corps traine, la periode s'allonge - et T, code en
    dur a 0,020 s dans la rampe, devient faux. Tous les axes avancent alors
    moins vite que V_MAX ne le promet, et les trames arrivent aux servos a
    intervalle irregulier.

    C'est la piste ouverte par la mesure du balayage : ~163 deg/s pour un
    V_MAX de 250, soit 0,65 - ce que donnerait une periode de 31 ms au lieu
    de 20. A confirmer ici, ou a ecarter.
    """
    try:
        m.bridge.call("cycles_raz", timeout=2.0)
    except Exception as e:
        print("  le firmware ne connait pas 'cycles' : %s" % e)
        print("  reflashe le sketch, l'instrumentation vient d'etre ajoutee.")
        return

    print("  mesure de la cadence sur %.0f s..." % duree)
    fin = time.time() + duree
    while time.time() < fin:
        envoyer(m, pose)            # cycles complets, et watchdog nourri
        time.sleep(0.25)
    try:
        print("    " + str(m.bridge.call("cycles", timeout=2.0)))
    except Exception as e:
        print("  lecture refusee : %s" % e)
        return
    print("    Un intervalle proche de 20000 us : la rampe dit vrai.")
    print("    Un intervalle plus long, corps court : loop() n'est pas"
          " appelee assez souvent.")
    print("    Les deux longs : c'est le corps de la boucle qui traine.")


def principal(a) -> int:
    from bras_servo import BrasServo

    bas = max(0.0, min(180.0, float(a.min)))
    haut = max(0.0, min(180.0, float(a.max)))
    if haut < bas:
        bas, haut = haut, bas
    visee = max(bas, min(haut, float(a.angle)))

    print("banc des deux servos d'inclinaison\n")
    print("  inclinaison 1  ->  %s" % BROCHE_INCL)
    print("  inclinaison 2  ->  %s     le jumeau, en miroir" % BROCHE_JUMEAU)
    print("  les deux +     ->  alimentation 5,0 V, via le fusible")
    print("  les deux -     ->  alimentation ET une broche GND de l'UNO Q")
    print("  D7, D8         ->  GND")
    print("\n  consigne %.1f deg   ->  %s %.1f   %s %.1f"
          % (visee, BROCHE_INCL, visee, BROCHE_JUMEAU, miroir(visee)))
    if abs(visee - MONTAGE) > 0.01:
        print("  (les deux servos ne sont au meme angle qu'a %.0f deg :"
              " --angle %.0f)" % (MONTAGE, MONTAGE))
    print("  course bridee a [%.0f, %.0f] deg\n" % (bas, haut))

    pose = list(REPOS)
    pose[AXE] = visee

    q: "queue.Queue[str]" = queue.Queue()
    threading.Thread(target=_lecteur, args=(q,), daemon=True).start()

    with BrasServo() as m:
        print("  ", m.ping())
        desarmer(m)
        try:
            m.pince_deg(pose[5])     # une seule fois : elle ne bouge plus
        except Exception:
            pass
        if not envoyer(m, pose):
            raise SystemExit("le MCU refuse la consigne")
        attendre_arrivee(m, pose, visee)

        print("\n  alimente les deux servos maintenant.")
        print("  'balayage' pour les regarder suivre, 'q' pour sortir.\n")

        actif = True
        while True:
            if actif:
                envoyer(m, pose)
            try:
                cmd = q.get(timeout=PERIODE)
            except queue.Empty:
                continue

            if cmd in ("q", "quit"):
                break
            if cmd == "":
                continue
            if cmd == "relache":
                actif = False
                try:
                    m.relacher()
                except Exception:
                    pass
                print("  signal coupe - une consigne pour reprendre")
                continue
            if cmd.split()[0] == "balayage":
                actif = True
                mots = cmd.split()[1:]
                try:
                    n = int(mots[0]) if len(mots) > 0 else a.passes
                    v = float(mots[1]) if len(mots) > 1 else a.vitesse
                except ValueError:
                    print("  'balayage [passes] [deg/s]', par exemple"
                          " 'balayage 5 20'")
                    continue
                balayage(m, pose, bas, haut, max(1, n), v)
                continue
            if cmd.split()[0] == "impulsion":
                actif = True
                impulsion(m, pose, cmd)
                continue
            if cmd.split()[0] == "trame":
                actif = True
                trame(m, cmd)
                continue
            if cmd.startswith("reecriture"):
                actif = True
                reecriture(m, cmd)
                continue
            if cmd == "cadence":
                actif = True
                cadence(m, pose)
                continue
            if cmd == "tenue":
                actif = True
                tenue(m, pose)
                continue
            if cmd == "etat":
                try:
                    lu = "%.1f" % float(m.lire(AXE))
                except Exception:
                    lu = "?"
                print("  consigne %.1f   lu %s   %s attendu a %.1f"
                      % (pose[AXE], lu, BROCHE_JUMEAU, miroir(pose[AXE])))
                continue

            if cmd == "montage":
                nouveau = MONTAGE
            else:
                d = {"+": PAS_FIN, "-": -PAS_FIN,
                     "++": PAS_GROS, "--": -PAS_GROS}.get(cmd)
                if d is not None:
                    nouveau = pose[AXE] + d
                else:
                    try:
                        nouveau = float(cmd.replace(",", "."))
                    except ValueError:
                        print("  commande inconnue - voir l'entete du script")
                        continue

            serre = max(bas, min(haut, nouveau))
            if abs(serre - nouveau) > 0.01:
                print("  %.1f hors de la course bridee [%.0f, %.0f]"
                      % (nouveau, bas, haut))
            pose[AXE] = serre
            actif = True
            print("  consigne %.1f deg   ->  %s %.1f   %s %.1f"
                  % (serre, BROCHE_INCL, serre, BROCHE_JUMEAU, miroir(serre)))

    print("\nrelache. Coupe l'alimentation avant de demonter.")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(
        description="pilote ensemble les deux servos d'inclinaison du poignet")
    p.add_argument("--angle", type=float, default=0.0,
                   help="consigne de depart, 0 a 180 (defaut 0 ;"
                        " 90 est le seul angle commun aux deux servos)")
    p.add_argument("--min", type=float, default=0.0,
                   help="borne basse de la course autorisee (defaut 0)")
    p.add_argument("--max", type=float, default=180.0,
                   help="borne haute de la course autorisee (defaut 180)")
    p.add_argument("--passes", type=int, default=PASSES,
                   help="aller-retours par balayage (defaut %d)" % PASSES)
    p.add_argument("--vitesse", type=float, default=VITESSE,
                   help="vitesse du balayage en deg/s, 12 a 250"
                        " (defaut %.0f)" % VITESSE)
    sys.exit(principal(p.parse_args()))
