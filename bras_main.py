#!/usr/bin/env python3
"""Pilotage du bras par la main, via MediaPipe.

Chaine complete : camera -> MediaPipe -> coordonnees cylindriques -> bras_ik
-> filtre de collision -> simulateur 3D et, si demande, servos du STM32.

    gauche / droite   -> rotation de base
    haut / bas        -> hauteur du point de prise
    main proche/loin  -> distance a l'axe de base
    pouce / index     -> ouverture de la pince

La profondeur vient de la travee de paume corrigee de l'inclinaison, en
cos^0.20 : parmi dix indices mesures sur cette camera dans cinq orientations,
c'est celui dont la rotation de la main derange le moins la mesure.

Par defaut rien ne bouge physiquement : seul le simulateur est alimente.

    python3 bras_main.py              # simulateur seul
    python3 bras_main.py --servos     # + envoi au STM32
    python3 bras_main.py --mesure     # n'affiche que ce que voit la camera
"""

from __future__ import annotations

import argparse
import atexit
import glob
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from typing import Optional, Sequence, Tuple

# --------------------------------------------------------------- reglages

REGLAGES = {
    # part de l'image exploitee ; au-dela on sature
    # orientation de l'image : 0 vertical, 1 horizontal, -1 180 deg, None aucune.
    # Surtout pas de choix automatique : les quatre se valent pour la detection,
    # donc le tirage changeait d'un lancement a l'autre et avec lui le sens des
    # commandes. On fixe, et --flip permet d'essayer.
    "flip": 0,

    # Fils de calcul laisses a MediaPipe. Sur Linux il n'en prend qu'UN, en
    # dur dans inference_calculator_utils.cc, alors que sur Android il prend
    # la moitie des coeurs. Mesure sur la carte, une detection coutait 81,3 ms
    # par defaut, 46,8 a deux fils, 36,9 a trois et 31,7 a quatre.
    # Trois plutot que quatre : il reste un coeur pour le fil de capture et
    # le fil de vue, qui sinon se disputent le processeur avec la detection.
    "fils_detection": 3,

    # La profondeur vient de la racine de l'aire de la paume, en pixels.
    #
    # Mesure sur 221 images de cette camera, main immobile : cet indice est le
    # moins bruite des neuf candidats testes (3,1 % d'etendue p5-p95, contre
    # 4,4 % pour une travee de paume et 14,0 % pour l'ajustement de pose 3D
    # qui tournait ici). Et il est trois fois plus robuste a l'inclinaison :
    # a 60 degres il varie de 10 % quand une travee varie de 29 %, parce que
    # la base du pouce entre dans l'enveloppe a mesure que la paume se
    # raccourcit. Il est aussi insensible a la pince (0,5 %), les doigts
    # n'etant pas dans l'enveloppe.
    #
    # Les ajustements de pose 3D ont ete abandonnes : sur cette camera ils
    # sont deux a quatre fois plus bruites, pour un signal identique.
    "paume_ids": (0, 1, 2, 5, 9, 13, 17),
    # exposant de la correction d'inclinaison, trouve par balayage sur 351
    # images de cette camera, dans cinq orientations de main tenues au meme
    # endroit. L'aire de paume y perdait 88 % sous bascule du poignet ; la
    # travee corrigee en cos^0.20 ne perd plus que 9,8 % au pire des trois
    # rotations, pour 1,7 % de bruit de detection.
    # Deux travees perpendiculaires, et on garde la plus grande.
    #
    # La travee poignet -> bases des doigts est verticale quand les doigts
    # pointent en haut : pivoter l'avant-bras ne la raccourcit pas. La largeur
    # de paume (index -> auriculaire) est horizontale : plier le poignet ne la
    # raccourcit pas. Chacune est aveugle a l'axe qui gene l'autre, donc la
    # plus grande des deux est toujours celle que la rotation epargne.
    #
    # Mesure, meme metrique pour les deux : sur les rotations realistes, 24 %
    # d'etendue contre 37 % pour la correction en cosinus qu'elle remplace ;
    # sur toute la grille, 37 % contre 95 %. Et a 45 degres de poignet penche,
    # le cas qui genait, +0,6 % au lieu de -26 %.
    #
    # L'exposant adoucit le maximum : a 8, le passage d'une travee a l'autre
    # se fait sur une quinzaine de pour-cent au lieu d'un saut.
    "travee_exposant": 8.0,
    # distance, en metres, a laquelle correspond la pose de calibration. Les
    # millimetres affiches sont desormais rapportes a elle.
    "ref_distance_m": 0.45,

    # Redressement de la distorsion de l'objectif, si ~/bras_objectif.json
    # existe. Mesure au damier : un point du bord se deplace de 54 pixels,
    # et comme c'est la taille apparente de la paume qui donne la distance,
    # une main qui s'ecarte du centre paraissait reculer de 30 %.
    "redressement": 1.0,

    # correction de perspective : 0 = desactivee (comportement d'origine),
    # 1 = active. Reglable en direct depuis la page, pour comparer les deux
    # sur le meme lancement plutot que de memoire d'une session a l'autre.
    "deprojection": 1.0,
    # periode d'envoi de l'image camera au simulateur, en secondes. Encoder
    # un JPEG coute quelques millisecondes : a 7 images par seconde on ne peut
    # pas se le permettre a chaque image sans perdre de la cadence.
    # Retour camera : 10 images par seconde, et reduit a 400 px de large.
    # L'encodage est hors de la boucle de pilotage depuis le fil de vue, et
    # une image plus petite se decode d'autant plus vite cote navigateur.
    # Periode du retour visuel. A 0,10 s l'affichage tournait a 10/s
    # nominal et ~8/s reel : la boucle met 60 ms, donc un tour sur deux
    # seulement publiait. A 0,04 s chaque tour publie, et le retour suit la
    # cadence de pilotage. Il ne peut pas la DEPASSER : l'affichage est
    # alimente par la boucle de detection, pas par la camera.
    "periode_vue_s": 0.04, "vue_largeur": 400,
    # Periode de redessin du PANNEAU DE DONNEES, independante de celle de
    # l'image. Mesure sur la carte : une composition coute 19 a 35 ms, dont
    # l'essentiel part dans les vingt-six traces de texte anti-crenele en
    # grande taille - pas dans le redimensionnement de la camera. Or des
    # chiffres rafraichis douze fois par seconde sont illisibles : c'est
    # l'image qui doit etre fluide, pas eux. Le panneau survit d'une image a
    # l'autre dans la toile reutilisee, il suffit de ne pas le refaire.
    "periode_donnees_s": 0.30,
    # Echelle de composition. A 1,0 la toile fait la taille de l'ecran. En
    # dessous, tout devient moins cher d'un coup - redimensionnement, copie,
    # effacement, traces, ET le blit de Qt - ce qu'aucun autre levier ne fait.
    # Reste a savoir si Qt agrandit l'image a la taille de la fenetre. Si oui
    # on gagne gratuitement ; si non, l'image occupe une partie de l'ecran et
    # il faut revenir a 1,0. Un essai tranche, et il ne se devine pas.
    "echelle_ecran": 1.0,
    # L'exposition etait reglee une seule fois au demarrage, en manuel. Quand
    # la lumiere de la piece baisse - un debut de soiree suffit - l'image
    # s'assombrit, les reperes se degradent, et la profondeur part sans que
    # rien n'ait change dans le code. On surveille donc la luminosite et on
    # refait le reglage quand elle derive.
    "cible_luminosite": 112.0,
    "derive_luminosite": 10.0,
    # Un pas au plus toutes les 4 s, et seulement sur une image sans
    # main : la paume dans le champ fausse la luminosite moyenne.
    "periode_luminosite_s": 4.0,
    # La luminosite etait mesuree sur l'image ENTIERE, main comprise : une
    # main qui approche de l'objectif eclaircit l'image, et le reglage se
    # declenchait sur elle. Cinq rattrapages en une minute, chacun vidant les
    # tampons - c'etait la latence. On ne mesure donc que les images SANS
    # main, et jamais plus d'une fois par minute.
    "expo_sans_main": True,
    "expo_periode_mini_s": 4.0,
    # convertit la racine d'aire en metres : distance = cette constante / aire.
    # Valeur approchee, la calibration proche/loin absorbe l'echelle.
    "aire_echelle": 63.0,
    # mediane glissante sur la distance, en images. Une mediane elimine une
    # valeur isolee au lieu de l'etaler comme le ferait un passe-bas. Mesure :
    # 3 images ramenent le balayage du rayon au repos de 12,6 a 7,3 mm, pour
    # 550 ms de reponse en plus. Au-dela de 5, on ne gagne plus rien.
    "mediane_profondeur": 3,
    # marge, en fraction d'image, sous laquelle on refuse de mesurer la
    # profondeur. Quand la main approche du bord, l'enveloppe de la paume se
    # tronque, son aire chute, et le bras recule alors qu'on avance. On prefere
    # tenir la derniere distance connue plutot que de suivre une mesure fausse.
    # On ne rejette que les reperes VRAIMENT hors image, pas une bande de
    # securite : avec la pleine hauteur comme plage de pilotage, atteindre le
    # bas demande d'amener la main au bord, et une marge de 3 % rejetait alors
    # des centaines d'images d'affilee - la profondeur restait figee sur sa
    # derniere valeur, ce qui donnait un bras bloque puis sautant.
    # Un repere redresse peut tomber hors de l'image - un point du bord
    # gauche se deplace de 54 px vers l'exterieur - et c'est voulu. La marge
    # doit donc laisser passer ce debordement, sans quoi toute main proche
    # d'un bord serait rejetee.
    "marge_cadre": 0.12,
    # course de profondeur minimale acceptee a la calibration. En dessous, le
    # gain devient tel que le bruit sature les butees de rayon : c'est ce qui
    # rendait le bras inutilisable quand la calibration ratait.
    "course_mini_m": 0.15,
    # temps de placement avant chaque mesure de calibration : une attente
    # fixe, annoncee et decomptee a l'ecran comme en console.
    "calibration_placement_s": 5.0,
    "calibration_mesure_s": 1.5,

    # garde-fou anti-saut : vitesse maximale credible d'une main. A 7 images par
    # seconde cela autorise 214 mm d'une image a l'autre, soit tous les gestes
    # jusqu'a 0,6 m/s sans un seul faux rejet, et aucune des aberrations
    # relevees. Apres 2 refus d'affilee on cede : la main a vraiment bouge.
    # Plancher de bruit de la porte de vitesse, en mm. S'ajoute au terme de
    # vitesse pour que le seuil ne se resserre pas quand la cadence monte.
    "saut_bruit_mm": 40.0,

    "saut_v_max": 1.5,
    "saut_suite_max": 2,

    # hysteresis : sous ce seuil on ne bouge pas du tout. Evite qu'un servo
    # fremisse en corrigeant sans cesse un dixieme de degre.
    # Seuil de changement, en degres servo, repris du seul systeme publie qui
    # pilote un bras a partir d'une simple webcam (Biomimetics 2026, 88 % de
    # reussite sur 42 essais) : un axe ne bouge que si sa consigne s'ecarte de
    # plus de 2 degres de sa position. C'est la derniere barriere, posee au
    # plus pres du servo, apres tous les autres filtrages.
    # Part de l'ecart comblee a chaque image TANT QU'ON EST sous la zone
    # morte. 0 = hysteresis franche, l'axe ne bouge pas du tout ; 1 = pas de
    # zone morte du tout. Entre les deux, un geste lent passe sans a-coup
    # pendant que le tremblement, de moyenne nulle, se compense.
    "rattrapage": 0.15,
    "zone_morte_deg": 0.0,
    # moyenne glissante sur les angles envoyes, en images. Meme source : trois
    # images. Elle n'arrondit que les marches laissees par le seuil ci-dessus.
    # Lissage de sortie, en MILLISECONDES et non en nombre d'images.
    #
    # Compte en images, le reglage ment des qu'on change la cadence : trois
    # images lissaient sur 333 ms a 9 images par seconde et sur 176 ms a 17.
    # Le retard introduit vaut la moitie de l'etalement de la fenetre, quelle
    # que soit la cadence - c'est donc en temps qu'il faut l'exprimer pour
    # qu'il garde le meme sens.
    #
    # Retard introduit par le lissage, en MILLISECONDES et non en nombre
    # d'images. Compte en images, le reglage ment des qu'on change la
    # cadence : trois images retardaient de 111 ms a 9 images par seconde et
    # de 59 ms a 17. Le nombre d'images est donc recalcule a partir de la
    # cadence mesuree, ce qui redonne 2 images a 9 img/s et 3 a 17 - soit
    # exactement le reglage trouve a la main.
    "lissage_ms": 60.0,

    # Plage de l'image reellement utilisee lateralement. A 0,20-0,80 toute
    # l'amplitude du bras tenait dans les 60 % centraux : le pilotage
    # paraissait trop sensible et les bords de l'image ne servaient a rien.
    "x_min": 0.06, "x_max": 0.94,
    # pleine hauteur d'image : toute la course verticale du bras tient entre
    # le haut et le bas de l'image, sans etape de calibration.
    # La pince doit atteindre la table AVANT que le poignet ne sorte du cadre.
    # Le point pilote est la base du majeur ; le poignet est en dessous, donc
    # on arrete la course a 80 % de la hauteur plutot qu'au bord.
    "y_min": 0.12, "y_max": 0.80,

    # rotation de base, en degres servo
    "base_centre": 90.0, "base_amplitude": 55.0, "base_sens": -1,

    # hauteur du point de prise, en mm
    "z_bas": 88.0, "z_haut": 200.0,
    "z_sens": 1,          # 1 : main en haut de l'image = pince en haut

    # distance a l'axe, en mm
    "r_min": 110.0, "r_max": 310.0,
    "r_sens": 1,          # 1 : main proche de la camera = bras tendu

    # Miroir : 0 = pilotage par derriere (on se place derriere le bras, on
    # regarde dans le meme sens que lui), 1 = pilotage par devant (on lui
    # fait face). Face a face, gauche et droite s'echangent, et avancer la
    # main vers le bras correspond a l'eloigner de la camera : le miroir
    # retourne donc le lateral ET la profondeur d'un seul coup.
    "miroir": 0.0,

    # --- pilotage cartesien, mode alternatif --------------------------
    # 0 = polaire : la profondeur commande le rayon, donc le bras s'allonge
    #     dans la direction ou il pointe deja. "Avancer la main" ne veut pas
    #     dire la meme chose selon l'angle de base.
    # 1 = cartesien : la profondeur commande l'avance devant le boitier et
    #     la main laterale commande le deport lateral, independamment. Les
    #     trois zones mortes deviennent alors des millimetres, partout.
    # La verticale n'est pas touchee : elle reste celle du mode polaire.
    "cartesien": 1.0,
    "av_min": 60.0, "av_max": 320.0,    # avance devant l'axe de base, en mm
    "lat_amplitude": 280.0,             # deport lateral, +/- mm
    "lat_sens": -1,                     # meme convention que base_sens
    "ancre_lat_mm": 10.0,               # zone morte laterale, en mm

    # ouverture de pince, rapport ecart(pouce,index) / taille de main
    "pince_fermee": 0.30,

    # inclinaison de la pince toleree autour de la verticale, en degres.
    # 0 = verticale stricte, mais le volume utile n'a plus que 10 mm de haut.
    # Pince en tout ou rien. L'ecart pouce-index rapporte a la taille de la
    # paume derive avec l'orientation de la main - les deux grandeurs ne
    # raccourcissent pas pareil - donc viser une ouverture precise demandait
    # de tenir la main de face. Les seuils sont des fractions de la course
    # calibree ; ils sont distincts pour que la pince ne batte pas autour.
    # Lecture du poing. L'indicateur est l'allongement des doigts rapporte a
    # la taille de la paume - environ 2 main ouverte, environ 1 poing ferme.
    # Les deux seuils laissent entre eux une zone neutre ou rien ne change
    # d'etat : sans elle, une main a mi-chemin basculerait au gre du bruit.
    "veille_poing": 1.25,
    "veille_paume": 1.75,
    # En dessous, le poing est ignore. A 0,18 s il fallait quatre images de
    # poing d'affilee et un double clic rapide n'etait pas vu.
    "veille_tenu_s": 0.10,

    # Main EN TRAIN de se fermer. Entre la main ouverte et le poing reconnu
    # il s'ecoule un quart de seconde, pendant lequel la paume se deplace et
    # le pouce rejoint l'index. Des que les doigts raccourcissent de cette
    # valeur en moins de cette duree, bras et pince sont suspendus. Si aucun
    # poing ne suit, la suspension expire d'elle-meme.
    "fermeture_chute": 0.30,
    "fermeture_fenetre_s": 0.40,

    # Fenetre du double clic, mesuree d'une reouverture a l'autre.
    "clic_double_s": 0.90,

    # Controle fin : poing ferme, puis index seul tendu, puis main rouverte.
    # Tout le champ de la camera ne commande plus que `fin_course_mm`, dans
    # les trois directions. Les doigts sont lus separement, sur la meme
    # echelle que ci-dessus : environ 2 tendu, environ 1 replie. L'index doit
    # etre TENU, sinon une main qui se rouvre par l'index passerait en fin.
    "fin_course_mm": 50.0,
    "fin_index_mini": 1.55,
    "fin_autres_maxi": 1.40,
    "fin_tenu_s": 0.30,

    # Fin de fermeture de la pince. On la lit dans le firmware : la pince est
    # arrivee quand sa position n'avance plus. Un delai fixe supposait une
    # vitesse, donc une version du sketch, et ignorait le capteur de prise
    # qui arrete les mors avant la butee. Le delai ne sert plus que sans
    # servos ou si la lecture echoue.
    "pince_fermeture_s": 0.45,
    "pince_fermeture_max_s": 3.0,

    # Reemission de la derniere pose quand la boucle n'a rien de neuf a
    # envoyer (main hors champ, cible inatteignable). Le firmware relache les
    # servos apres 1,5 s de silence : le bras retombait des qu'on baissait la
    # main.
    "rafraichir_s": 0.30,

    # Pose de veille. L'epaule a ete relevee sur le bras le 22/12 :
    # ref 180 / sens +, donc servo 180 = repliee et servo 0 = tendue a
    # fond vers le bas, dans le couvercle. L'ancienne valeur (0) envoyait
    # le bras en collision des la mise en veille.
    "pose_repliee": (90.0, 180.0, 0.0, 0.0, 5.0),

    # Sous cette hauteur, le repli passe d'abord par un point haut. En ligne
    # directe depuis le niveau de la table, le poignet traversait le
    # couvercle : 55 trajets fautifs sur 86 en simulation, aucun au-dessus.
    "repli_z_direct": 60.0,
    "repli_z_haut": 160.0,

    # Ecartement des mors au repos, en mm. Mi-course : la pince ne serre
    # rien, ne force sur aucune butee, et se voit ouverte d'un coup d'oeil.
    "pince_repos_mm": 22.5,

    "pince_binaire": 1.0,
    "pince_seuil_bas": 0.30,        # en dessous : on ferme
    "pince_seuil_haut": 0.65,       # au-dessus : on rouvre

    "tolerance_pince": 40.0,

    # Lissage. Le filtre un euro seul ne convient pas ici : il relache sa
    # coupure selon la vitesse ESTIMEE, et a 7 images par seconde sur un signal
    # bruite cette vitesse est du bruit. Il s'ouvrait donc en permanence sur du
    # bruit - nerveux et lent a la fois - et ne tenait le bras immobile que
    # 30 % du temps. Une zone morte glissante tient 96 % du temps et repond
    # plus vite : le tremblement naturel reste dans la zone morte et ne produit
    # aucun mouvement, un vrai geste pousse l'ancre sans retard.
    #
    # Seuils par axe, dans l'unite de l'axe. Plus grand = plus ferme, mais la
    # visee devient grossiere. Mesure sur 24 essais a 8 mm de bruit : 16 mm
    # ramene les sauts visibles de 11 % des images a 4 %, pour 120 ms de plus.
    "ancre_base_deg": 0.0,
    "ancre_r_mm": 0.0,
    "ancre_z_mm": 0.0,
    # derive lente DANS la zone morte. A zero, l'hysteresis est franche : sous
    # le seuil le bras ne bouge pas du tout, et aucune derive lente ne passe.
    # C'est au prix d'un decalage residuel qui peut atteindre le seuil.
    "ancre_rattrapage": 0.15,
    # passe-bas leger APRES l'ancre, juste pour arrondir ses marches
    # 0 = pas de passe-bas apres l'ancre. Voir Lisseur : a 0,6 Hz ce filtre
    # retardait de 265 ms main posee et de 35 ms main rapide, soit un rapport
    # de huit entre viser et deplacer.
    "ancre_coupure": 0.0,
    "ancre_beta": 0.02,


    # variation maximale d'un servo entre deux images, en degres
    # Variation maximale d'un servo entre deux images. A 5 degres et 7 images
    # par seconde, cela plafonnait a 35 deg/s : un balayage de base de 90 deg
    # prenait 2,6 s. Le STM32 rampe deja a 75 deg/s de son cote, c'est lui la
    # vraie limite mecanique - inutile de brider deux fois.
    # Vitesse en degres PAR SECONDE, et non par image.
    #
    # Par image, le reglage ment des qu'on change la cadence : 8 deg/image
    # valent 75 deg/s a 9 images par seconde et 160 deg/s a 20, sans que rien
    # ne previenne. Le simulateur montrerait alors un bras deux fois plus
    # rapide que la realite. Multiplie par l'intervalle reel entre deux
    # commandes, le chiffre garde le meme sens quelle que soit la cadence.
    #
    # Plafond GLOBAL, applique en plus des limites par axe ci-dessous. Sert
    # a brider l'ensemble d'un coup de curseur sans toucher aux valeurs
    # materielles.
    # Plafond impose au temps de pose, 0 = celui mesure au demarrage. Le
    # levier contre le flou de bouge : une main qui bouge vite se brouille
    # pendant la pose, MediaPipe la perd, et le bras s'arrete net avant de
    # rattraper d'un coup - ce qui se ressent comme de la latence alors que
    # c'est une rupture de detection. Baisser ce plafond raccourcit la pose
    # et fige la main ; le gain prend automatiquement le relais pour
    # maintenir la luminosite, au prix de bruit. Le bruit gene beaucoup
    # moins la detection que le flou.
    "pose_max": 0.0,
    "vitesse_max_deg_s": 300.0,

    # Vitesses et accelerations par axe, identiques a celles du sketch du
    # STM32 : base, epaule, coude, inclinaison, rotation. Les servos donnent
    # a vide, a 6 V, 417 deg/s (MS62), 286 (XD065) et 600 (MG90S) ; on en
    # retient 40 a 45 %, la charge prendra le reste. A verifier bras cable.
    "vitesses_max_deg_s": (180.0, 120.0, 180.0, 250.0, 250.0),
    "accelerations_deg_s2": (1200.0, 800.0, 1200.0, 1700.0, 1700.0),

    # 1 = le simulateur applique la rampe d'acceleration du firmware, donc il
    # montre ce que le bras fera. 0 = pas de limite d'acceleration, plus
    # agreable a piloter mais mensonger.
    "acceleration": 1.0,

    # bornes sur l'intervalle servant a cette limite. Apres une perte de main
    # de trois secondes, l'intervalle brut autoriserait un saut de 225 degres,
    # c'est-a-dire aucune limite au moment ou elle sert le plus.
    "pas_mini_s": 0.02, "pas_maxi_s": 0.20,

    # on garde la derniere pose pendant ce temps apres la perte de la main
    "tolerance_perte_s": 0.7,
}

NOMS = ("base", "epaule", "coude", "inclinaison", "rotation")

# Reglages modifiables depuis la page du simulateur, sans relancer le
# programme. Refaire la calibration a chaque essai rendait tout reglage fin
# impraticable : une valeur se juge sur dix prises de jeton, pas sur une.
# Reglages des molettes, conserves d'un lancement a l'autre. Sans fichier,
# chaque redemarrage effacait silencieusement ce qui venait d'etre trouve au
# curseur - et on attribuait la regression au dernier correctif.
FICHIER_MOLETTES = "~/bras_molettes.json"
IGNORER_MOLETTES = False   # --defauts : ne pas relire, mais continuer a ecrire

MOLETTES = ("deprojection", "cartesien",
            "ancre_r_mm", "ancre_z_mm", "ancre_base_deg", "ancre_lat_mm",
            "zone_morte_deg", "vitesse_max_deg_s", "base_amplitude",
            "r_min", "r_max", "av_min", "av_max", "lat_amplitude",
            "lissage_ms", "ancre_coupure", "periode_vue_s",
            "redressement", "pince_binaire", "miroir",
            "veille_poing", "veille_paume",
            "pince_seuil_bas", "pince_seuil_haut",
            "rattrapage", "ancre_rattrapage", "acceleration", "pose_max",
            "x_min", "x_max", "y_min", "y_max")


def _borne(v, a, b):
    return a if v < a else (b if v > b else v)


def _interp(v, a, b, va, vb):
    if b == a:
        return va
    return va + (vb - va) * _borne((v - a) / (b - a), 0.0, 1.0)


class UnEuro:
    """Filtre « un euro » : lisse fort quand la main est posee, lache du lest
    quand elle bouge vite. C'est le bon outil a 9 images par seconde, ou un
    lissage exponentiel fixe oblige a choisir entre tremblement et retard."""

    def __init__(self, coupure_min=0.7, beta=0.025, coupure_derivee=1.0):
        self.cmin, self.beta, self.cd = coupure_min, beta, coupure_derivee
        self.x = None
        self.dx = 0.0
        self.t = None

    @staticmethod
    def _alpha(coupure, dt):
        tau = 1.0 / (2.0 * math.pi * coupure)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x: float, t: float) -> float:
        if self.x is None:
            self.x, self.t = x, t
            return x
        dt = max(1e-3, t - self.t)
        self.t = t
        d = (x - self.x) / dt
        a_d = self._alpha(self.cd, dt)
        self.dx += a_d * (d - self.dx)
        coupure = self.cmin + self.beta * abs(self.dx)
        a = self._alpha(coupure, dt)
        self.x += a * (x - self.x)
        return self.x


def _nom_v4l2(n: int) -> str:
    try:
        with open(f"/sys/class/video4linux/video{n}/name", "r") as f:
            return f.read().strip()
    except OSError:
        return ""


# noeuds a ecarter : ce sont les codecs materiels Qualcomm. Ils s'ouvrent et
# rendent des images, mais ce ne sont pas des cameras.
ENCODEURS = ("venus", "vidc", "iris", "qcom", "codec", "decoder", "encoder")
CAMERAS = ("arducam", "uvc", "usb", "camera", "webcam", "imx", "ov")

# Mise au point de l'InnoMaker U20CAM-8MP-AF (IMX319). Sa plage est 200 a 860,
# et 200 est la bonne valeur a notre distance de travail : son autofocus a
# detection de phase, laisse libre six secondes sur la scene reelle, ne bouge
# pas de cette borne. Ce n'est donc pas un pis-aller, c'est son choix.
# Une camera sans autofocus ignore ce reglage sans rien casser.
FOCUS = 200

# Plafond de chauffe. On n'attend pas ce delai : on attend que la luminosite
# se stabilise, et ce plafond ne sert que si elle ne se stabilise jamais.
CHAUFFE_MAX_S = 4.0


def plafond_pose(main, lo, hi, cible):
    """Plus longue pose qui eclaircit encore l'image : mesuree, pas supposee.

    Au-dela d'un certain temps de pose la camera ne suit plus - elle tronque
    silencieusement, sans doute a la periode de trame - et la luminosite
    cesse de repondre. Releve sur l'IMX319 le 16 decembre : de 1068 a 2595
    la luminosite montait, de 2595 a 10000 plus du tout (82 puis 88, c'est
    du bruit). La boucle de rattrapage poussait donc jusqu'a la butee sans
    rien gagner, et une pose inutilement longue, c'est du flou de bouge sur
    une main qui bouge - exactement ce que la detection supporte le moins.

    On double la pose tant que la luminosite gagne au moins 8 %. Le dernier
    palier qui a paye est le plafond. Independant de l'unite du controle,
    qui n'est pas documentee sur ce capteur.
    """
    e = min(max(lo, hi // 20), hi)
    main.ctrl(exposure_time_absolute=e)
    time.sleep(0.25); main.vider(6)
    lum = main.luminosite(4)
    plafond = e
    while e < hi:
        suivant = min(hi, e * 2)
        if suivant == e:
            break
        main.ctrl(exposure_time_absolute=suivant)
        time.sleep(0.25); main.vider(6)
        apres = main.luminosite(4)
        if apres < lum * 1.08:
            break                      # la pose ne paie plus
        e, lum, plafond = suivant, apres, suivant
        if lum >= cible:
            break                      # inutile d'aller plus loin
    return max(lo, plafond)


def pas_exposition(main, cible, lo, hi) -> bool:
    """UN seul pas d'exposition, sans attente ni image jetee.

    Le recalage complet enchaine jusqu'a six essais, chacun avec 0,25 s
    d'attente et dix images jetees : environ 3,5 secondes de bras fige. Le
    desactiver n'etait pas la bonne reponse - l'exposition restait alors
    calee sur la lumiere du demarrage, et quelques heures plus tard la
    detection ne retrouvait plus la main qu'une image sur deux, par rafales
    de cinq a huit. Releve le 6 novembre : luminosite tombee de 115 a 95,
    main vue 49 % du temps au lieu de 85, trous de 555 ms.

    Ici on pose un seul pas proportionnel et on rend la main. La mesure
    suivante viendra d'elle-meme quelques secondes plus tard, sur une image
    sans main comme toujours. La convergence prend quelques pas au lieu
    d'etre immediate, mais ne coute aucune interruption - et une lumiere qui
    derive lentement n'a pas besoin d'etre rattrapee vite.
    """
    if main.expo_courante is None or main.lum <= 2.0:
        return False
    gmin, gmax = main.gain_bornes or (0, 0)
    pas_gain = max(2, (gmax - gmin) // 10)

    # Trop clair avec du gain en banque : on rend le gain AVANT de raccourcir
    # la pose. Une pose courte ne coute rien, le gain coute du bruit.
    if (main.gain_bornes is not None and main.lum > cible + 8
            and main.gain_courant > gmin):
        main.gain_courant = max(gmin, main.gain_courant - pas_gain)
        main.ctrl(gain=main.gain_courant)
        return True

    facteur = _borne(cible / main.lum, 0.75, 1.35)      # un pas mesure
    suivant = int(_borne(round(main.expo_courante * facteur), lo, hi))
    if suivant != main.expo_courante:
        main.ctrl(exposure_time_absolute=suivant)
        main.expo_courante = suivant
        return True

    # La pose est en butee. Sans ce qui suit, cette fonction renvoyait False
    # indefiniment et laissait l'image sombre avec le gain a zero : c'est ce
    # qui s'est passe le 16 decembre, pose a 10000 et gain a 0 pendant que la
    # luminosite stagnait a 85. Le gain prend donc le relais - il ajoute du
    # bruit, que la detection supporte bien mieux que le flou de bouge.
    if (main.gain_bornes is None or main.lum >= cible - 8
            or suivant < hi or main.gain_courant >= gmax):
        return False
    main.gain_courant = min(gmax, main.gain_courant + pas_gain)
    main.ctrl(gain=main.gain_courant)
    return True


def regler_exposition(main, cible=None, bavard=True):
    """Amene la luminosite moyenne sur la cible par correction proportionnelle.

    Hors saturation la luminosite est a peu pres proportionnelle au temps de
    pose : mesurer puis multiplier par cible/mesure converge en trois ou
    quatre essais, et resiste aux mesures aberrantes mieux qu'une dichotomie,
    qui part definitivement du mauvais cote des la premiere lecture fausse.

    auto_exposure=1 veut dire MANUEL en V4L2, pas automatique. On reste en
    manuel : une exposition qui varie en pleine demonstration ferait respirer
    la detection.
    """
    # Meme cible qu'en pilotage : le demarrage visait 100 et la boucle 112,
    # si bien qu'elle repartait aussitot a la hausse apres le reglage initial.
    if cible is None:
        cible = float(REGLAGES["cible_luminosite"])
    be = main.bornes("exposure_time_absolute")
    if be is None:
        if bavard:
            print("controle d'exposition introuvable - reglage laisse tel quel")
        return
    lo, hi = max(be[0], 1), be[1]
    bg = main.bornes("gain")
    gain = 0 if bg is None else bg[0]

    # la compensation de contre-jour fausse tout : on la coupe si elle existe
    main.ctrl(auto_exposure=1, backlight_compensation=0)
    if bg is not None:
        main.ctrl(gain=gain)

    # La butee annoncee par la camera n'est pas la pose utile : on mesure
    # jusqu'ou la pose eclaircit encore, et on s'arrete la. Au-dela, la
    # luminosite ne repond plus et on n'ajoute que du flou de bouge.
    hi_utile = plafond_pose(main, lo, hi, cible)
    if hi_utile < hi:
        if bavard:
            print("pose utile plafonnee a %d (la camera annonce %d, mais"
                  " au-dela la luminosite ne repond plus)" % (hi_utile, hi))
        hi = hi_utile

    def mesurer(e):
        main.ctrl(exposure_time_absolute=int(e))
        time.sleep(0.25)
        main.vider(6)
        return main.luminosite(4)

    e = min(max(be[1] // 20, lo), hi)
    lum = mesurer(e)
    for _ in range(6):
        if abs(lum - cible) <= 8:
            break
        facteur = cible / max(lum, 2.0)
        facteur = min(max(facteur, 0.2), 5.0)
        suivant = min(max(int(round(e * facteur)), lo), hi)
        if suivant == e:
            break
        e = suivant
        lum = mesurer(e)

    # Encore trop sombre une fois la pose a son plafond utile : le gain prend
    # le relais. La condition portait sur `e >= hi` avec hi = la butee de la
    # camera ; le demarrage s'arretant bien avant, elle n'etait jamais vraie
    # et le gain restait a zero quoi qu'il arrive.
    if bg is not None:
        while lum < cible - 8 and e >= hi and gain < bg[1]:
            gain = min(bg[1], gain + max(2, (bg[1] - bg[0]) // 10))
            main.ctrl(gain=gain)
            time.sleep(0.2)
            main.vider(6)
            lum = main.luminosite(4)

    # retenus pour les pas progressifs de la boucle de pilotage
    main.expo_courante, main.expo_bornes = e, (lo, hi)
    main.gain_courant, main.gain_bornes = gain, bg

    if bavard:
        print("exposition %d (sur %d-%d), gain %d -> luminosite %.0f / 255"
              % (e, lo, hi, gain, lum))
        if lum > cible + 40:
            print("  encore surexpose au minimum : la scene est tres lumineuse,")
            print("  essaie --expo %d ou reduis l'eclairage direct" % lo)


def _expo_auto(n):
    """Remet la camera en exposition automatique, le temps du reperage.

    Sans ca, un reglage manuel laisse par une execution precedente peut rendre
    l'image blanche ou noire, et le test de contraste rejetterait la camera.
    """
    try:
        subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % n,
                        "--set-ctrl=auto_exposure=3,gain=0"],
                       check=False, capture_output=True)
    except FileNotFoundError:
        pass


def trouver_camera(largeur=640, hauteur=480, bavard=True):
    """Premier /dev/videoN qui est vraiment une camera et rend une vraie image.

    Le nom ecarte les codecs materiels. Le contraste ecarte les noeuds qui ne
    rendent qu'une image uniforme. Si rien ne passe le contraste, on retient
    quand meme le premier noeud qui a donne une image : mieux vaut une camera
    mal exposee que pas de camera du tout.
    """
    import cv2
    noeuds = sorted(int(c[len("/dev/video"):]) for c in glob.glob("/dev/video*")
                    if c[len("/dev/video"):].isdigit())
    if bavard and noeuds:
        print("peripheriques video :")
        for n in noeuds:
            print("   /dev/video%d  %s" % (n, _nom_v4l2(n)))

    def rang(n):
        nom = _nom_v4l2(n).lower()
        if any(k in nom for k in ENCODEURS):
            return 2
        if any(k in nom for k in CAMERAS):
            return 0
        return 1

    repli = None
    for n in sorted(noeuds, key=lambda n: (rang(n), n)):
        if rang(n) == 2:
            continue
        _expo_auto(n)
        cap = cv2.VideoCapture(n, cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                continue
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)
            meilleur = 0.0
            for _ in range(8):
                ok, img = cap.read()
                if not ok or img is None or not img.size:
                    continue
                if repli is None:
                    repli = n
                meilleur = max(meilleur, float(img.std()))
                if meilleur >= 3.0:
                    if bavard:
                        print("camera retenue : /dev/video%d  %s  (%dx%d, contraste %.0f)"
                              % (n, _nom_v4l2(n), img.shape[1], img.shape[0], meilleur))
                    return n
        finally:
            cap.release()

    if repli is not None:
        if bavard:
            print("aucune image contrastee ; on retient /dev/video%d par defaut." % repli)
            print("  si l'image est blanche ou noire, l'exposition est a revoir :")
            print("  v4l2-ctl -d /dev/video%d --set-ctrl=auto_exposure=3,gain=0" % repli)
        return repli

    raise SystemExit(
        "aucune camera exploitable. Verifie la liste ci-dessus et force avec "
        "--device N si tu sais lequel est le bon.")


class Ancre:
    """Zone morte glissante : absorbe le tremblement, laisse passer le geste.

    La sortie ne bouge que si l'entree s'en ecarte de plus de `seuil`, et elle
    se place alors juste au bord de la zone morte. Un tremblement de main reste
    dedans et ne produit donc exactement aucun mouvement, au lieu d'etre
    simplement atenue comme le ferait un passe-bas. Le rattrapage comble le
    decalage residuel sans reintroduire de nervosite.
    """

    def __init__(self, seuil, rattrapage=0.0):
        self.seuil, self.rattrapage = seuil, rattrapage
        self.y = None

    def __call__(self, x):
        if self.y is None:
            self.y = x
            return x
        d = x - self.y
        if abs(d) > self.seuil:
            self.y += d - math.copysign(self.seuil, d)
        else:
            self.y += self.rattrapage * d
        return self.y


class Lisseur:
    """Ancre, puis un passe-bas optionnel pour arrondir ses marches.

    Le passe-bas etait un filtre « un euro » a 0,6 Hz, soit 265 ms de
    constante de temps main posee. Sa coupure vaut 0,6 + 0,02 x vitesse :
    main rapide elle monte a 4,6 Hz, soit 35 ms, main lente elle retombe a
    0,6 et le retard est multiplie par huit.

    Autrement dit, plus on cherchait la precision, plus le bras devenait
    lent : on ralentit pour viser, le filtre se referme, le bras traine d'un
    quart de seconde, on corrige, et ce mouvement rapide rouvre le filtre et
    fait partir le bras d'un coup. C'est ce va-et-vient qui se voyait comme
    une saccade, et il etait en amont de la limite de vitesse comme du
    lissage de sortie - les toucher n'y changeait rien.

    Il avait un sens a 9 images par seconde, quand il n'y avait rien d'autre.
    Depuis, la limite de vitesse en degres par seconde et la moyenne
    glissante de sortie font ce travail sans dependre de la vitesse de la
    main. A coupure nulle, l'ancre sort directement.
    """

    def __init__(self, seuil, rattrapage, coupure, beta):
        self.ancre = Ancre(seuil, rattrapage)
        self.filtre = UnEuro(coupure, beta) if coupure > 0.0 else None

    def __call__(self, x, t):
        y = self.ancre(x)
        return self.filtre(y, t) if self.filtre is not None else y


class Porte:
    """Rejette ce qu'une main ne peut physiquement pas faire.

    Un filtre passe-bas etale une aberration au lieu de l'eliminer : une seule
    image a 1757 mm contamine la sortie pendant une seconde. Comparer a une
    mediane glissante ne marche pas non plus : pendant un deplacement reel la
    mediane est en retard, et le vrai mouvement se fait rejeter. Le seul
    critere sain est la vitesse : au-dela de ce qu'une main peut parcourir
    entre deux images, c'est une erreur de mesure, pas un geste.
    """

    def __init__(self, v_max=1.5, suite_max=2, bruit=0.040):
        self.v_max, self.suite_max, self.bruit = v_max, suite_max, bruit
        self.reset()

    def reset(self):
        self.dernier = None
        self.t = None
        self.suite = 0
        self.rejets = 0

    def __call__(self, d, t):
        if self.dernier is not None and self.t is not None:
            dt = max(1e-3, t - self.t)
            # Un terme de vitesse SEUL devient trop serre quand la cadence
            # monte : l'erreur de mesure, elle, ne diminue pas avec
            # l'intervalle. Une erreur de 10 cm vaut 0,9 m/s a 9 images par
            # seconde et 1,7 a 17 - en doublant la cadence on a double la
            # vitesse apparente du bruit, et la porte s'est mise a rejeter
            # des mesures valables (0 rejet a 8,9 img/s, 180 a 16,9). Chaque
            # rejet fige la profondeur une image, d'ou des arrets brefs en
            # plein mouvement. Le plancher de bruit ne depend pas de la
            # cadence et laisse la porte faire son vrai travail : ecarter les
            # aberrations a 1757 mm.
            seuil = self.v_max * dt + self.bruit
            if abs(d - self.dernier) > seuil and self.suite < self.suite_max:
                self.suite += 1
                self.rejets += 1
                return self.dernier
        self.suite = 0
        self.dernier, self.t = d, t
        return d


def _pince_3d(monde, lm, w, h):
    """Ecartement pouce-index, rapporte a la taille de la main.

    Sans dimension, donc independant de la distance. Calcule sur le modele 3D
    quand il est disponible : le rapport y est invariant par rotation, alors
    que le meme rapport mesure dans l'image varie de -41 % a +48 % selon
    l'orientation, a ecartement pourtant constant. C'est ce qui faisait
    s'ouvrir et se fermer la pince toute seule.
    """
    # Le modele 3D rend ce rapport invariant par rotation, mais les bouts de
    # doigts sont ce que MediaPipe estime le plus mal en profondeur : a
    # l'essai, la pince est devenue plus instable qu'en 2D, pas moins. On
    # garde donc la mesure dans l'image, qui est bruitee mais franche.
    ecart = math.hypot((lm[4].x - lm[8].x) * w, (lm[4].y - lm[8].y) * h)
    taille = sum(math.hypot((lm[0].x - lm[k].x) * w, (lm[0].y - lm[k].y) * h)
                 for k in (5, 9, 13, 17)) / 4.0
    return ecart / max(taille, 1e-6)


def _travees(lm, w, h, marge=0.0):
    """Travee poignet -> bases des doigts, et largeur de paume, en pixels.

    Les deux sont perpendiculaires dans le plan de la main. Voir REGLAGES
    pour la raison : chacune resiste a l'une des deux rotations du poignet.
    """
    for i in (0, 5, 9, 13, 17):
        if not (-marge <= lm[i].x <= 1.0 + marge
                and -marge <= lm[i].y <= 1.0 + marge):
            return None, None      # repere extrapole hors image : non fiable
    a = sum(math.hypot((lm[k].x - lm[0].x) * w, (lm[k].y - lm[0].y) * h)
            for k in (5, 9, 13, 17)) / 4.0
    b = math.hypot((lm[17].x - lm[5].x) * w, (lm[17].y - lm[5].y) * h)
    if a < 8.0 or b < 5.0:
        return None, None
    return a, b


def _inclinaison(monde):
    """Cosinus de l'inclinaison de paume : affiche seulement, plus utilise."""
    import numpy as np
    if monde is None:
        return None
    p = np.array([[q.x, q.y, q.z] for q in monde], np.float64)
    if not np.isfinite(p).all():
        return None
    n = np.cross(p[5] - p[0], p[17] - p[0])
    nn = float(np.linalg.norm(n))
    return abs(float(n[2])) / nn if nn > 1e-9 else None


class _Repere:
    """Un repere de main redresse. Memes champs que celui de MediaPipe."""
    __slots__ = ("x", "y", "z")

    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


def charger_objectif(chemin="~/bras_objectif.json"):
    """Modele de l'objectif mesure au damier, ou None."""
    chemin = os.path.expanduser(chemin)
    if not os.path.exists(chemin):
        return None
    try:
        with open(chemin, encoding="utf-8") as f:
            d = json.load(f)
        import numpy as np
        return {"K": np.array(d["K"], dtype=float),
                "dist": np.array(d["dist"], dtype=float).reshape(1, -1),
                "largeur": int(d["largeur"]), "hauteur": int(d["hauteur"]),
                "erreur": float(d.get("erreur_croisee_px", d.get("erreur_px", 0))),
                "modele": d.get("modele", "?")}
    except Exception as e:
        print("objectif : %s illisible (%s)" % (chemin, e))
        return None


def redresser(lm, w, h, obj, flip, cv2, np):
    """Annule la distorsion de l'objectif sur les reperes de la main.

    Mesure au damier : l'objectif comprime la peripherie, et un point du
    bord gauche se redresse de 54 pixels. Comme c'est la TAILLE apparente de
    la paume qui sert a estimer la distance, une main qui s'ecarte du centre
    paraissait reculer : 640 / 500 / 650 mm releves du bord gauche au bord
    droit a distance constante, soit 30 % de faux recul.

    Les reperes arrivent dans le repere de l'image RETOURNEE, alors que le
    modele a ete mesure sur l'image brute. On defait donc le retournement,
    on redresse, et on le refait. L'oublier reviendrait a appliquer la
    correction a l'envers, ce qui doublerait l'erreur au lieu de l'annuler.

    Vingt et un points : quelques microsecondes.
    """
    pts = np.empty((len(lm), 1, 2), dtype=np.float32)
    for i, p in enumerate(lm):
        x, y = p.x * w, p.y * h
        if flip in (1, -1):
            x = w - x
        if flip in (0, -1):
            y = h - y
        pts[i, 0, 0], pts[i, 0, 1] = x, y
    droits = cv2.undistortPoints(pts, obj["K"], obj["dist"], P=obj["K"])
    sortie = []
    for i, (x, y) in enumerate(droits.reshape(-1, 2)):
        if flip in (1, -1):
            x = w - x
        if flip in (0, -1):
            y = h - y
        sortie.append(_Repere(float(x) / w, float(y) / h, lm[i].z))
    return sortie


def charger_molettes(r: dict) -> str:
    """Reprend les reglages du dernier lancement. Jamais bloquant."""
    if IGNORER_MOLETTES:
        return "molettes : valeurs du code (--defauts)"
    chemin = os.path.expanduser(FICHIER_MOLETTES)
    if not os.path.exists(chemin):
        return "molettes : valeurs du code (aucun %s)" % FICHIER_MOLETTES
    try:
        with open(chemin, encoding="utf-8") as f:
            d = json.load(f)
    except Exception as e:
        return "molettes : %s illisible (%s), valeurs du code" % (chemin, e)
    repris = [k for k in MOLETTES if k in d]
    # On NOMME ce qui s'ecarte du code. Annoncer "30 reglages repris" sans
    # dire lesquels laisse un fichier vieux de plusieurs semaines remplacer
    # en silence un defaut qu'on vient de changer : on cherche alors dans le
    # code, ou le defaut est pourtant correct. Le piege a deja coute une
    # regression attribuee au mauvais correctif.
    ecarts = []
    for k in repris:
        v = float(d[k])
        if abs(v - float(r[k])) > 1e-9:
            ecarts.append("%s %g au lieu de %g" % (k, v, float(r[k])))
        r[k] = v
    msg = "molettes : %d reglages repris de %s" % (len(repris), FICHIER_MOLETTES)
    if ecarts:
        msg += "\n  ecarts au code : " + " | ".join(ecarts)
    return msg


def garder_molettes(valeurs: dict) -> None:
    """Ecrit les reglages courants. Une ecriture ratee ne doit rien casser."""
    chemin = os.path.expanduser(FICHIER_MOLETTES)
    try:
        with open(chemin + ".tmp", "w", encoding="utf-8") as f:
            json.dump({k: valeurs[k] for k in MOLETTES if k in valeurs},
                      f, indent=1, sort_keys=True)
        os.replace(chemin + ".tmp", chemin)
    except Exception as e:
        print("  molettes non sauvegardees : %s" % e)


def forcer_fils_mediapipe(n: int) -> str:
    """Donne n fils de calcul a MediaPipe. Rend un compte rendu lisible.

    Sur Linux, MediaPipe n'utilise qu'UN fil, en dur :

        #if defined(MEDIAPIPE_ANDROID) || defined(MEDIAPIPE_IOS) || ...
          return std::clamp(NumCPUCores() / 2, 1, 4);
        #else
          return 1;
        #endif

    (inference_calculator_utils.cc). Sur Android il prend la moitie des
    coeurs ; la carte est un Linux aarch64 a quatre coeurs et tombe du
    mauvais cote du #if. Mesure sur la carte : 81,3 ms par defaut, 36,9 a
    trois fils.

    Le graphe sait recevoir la consigne - le noeud InferenceCalculator porte
    `delegate { xnnpack {} }` et GetXnnpackNumThreads lit
    delegate.xnnpack.num_threads des qu'il vaut autre chose que -1 - mais ce
    champ est imbrique a trois niveaux, alors que le calculator_params de
    l'API Python n'accepte qu'un seul niveau. On intercepte donc
    _modify_calculator_options, qui recoit le graphe canonique juste avant
    la construction.

    Cette interception repose sur des details internes de MediaPipe. En cas
    d'echec on le dit et on continue au reglage par defaut : perdre de la
    cadence vaut mieux que ne pas demarrer.
    """
    if n <= 0:
        return "fils de detection : reglage par defaut de MediaPipe"
    try:
        import mediapipe.python.solution_base as sb
        from mediapipe.calculators.tensor import inference_calculator_pb2 as icp
    except Exception as e:
        return "fils de detection : impossible (%s)" % e

    ext = icp.InferenceCalculatorOptions.ext
    original = sb.SolutionBase._modify_calculator_options
    if getattr(original, "_pose_par_nous", False):
        return "fils de detection : deja a %d" % n

    def patche(self, cfg, params):
        original(self, cfg, params)
        for node in cfg.node:
            if "InferenceCalculator" not in node.calculator:
                continue
            pose = False
            for brut in node.node_options:
                if brut.Is(icp.InferenceCalculatorOptions.DESCRIPTOR):
                    o = icp.InferenceCalculatorOptions()
                    brut.Unpack(o)
                    o.delegate.xnnpack.num_threads = n
                    brut.Pack(o)
                    pose = True
            if not pose:
                node.options.Extensions[ext].delegate.xnnpack.num_threads = n
            patche.noeuds += 1

    patche._pose_par_nous = True
    patche.noeuds = 0
    sb.SolutionBase._modify_calculator_options = patche
    return "fils de detection : %d" % n


class FilCapture(threading.Thread):
    """Vide la file de tampons V4L2 et ne garde que la derniere image.

    Un seul lecteur touche `cap` : tout le reste du programme passe par
    `dernier()`. Sans cette regle, deux `read()` concurrents se disputent le
    meme peripherique.

    `cap.read()` libere le verrou global de Python pendant l'ioctl et la
    decompression MJPEG, donc ce fil travaille reellement en parallele de
    MediaPipe plutot que de lui voler du temps.
    """

    def __init__(self, cap):
        super().__init__(daemon=True)
        self.cap = cap
        self.verrou = threading.Lock()
        self.image = None
        self.t_image = 0.0
        self.n = 0
        self.perdues = 0          # images jetees sans avoir ete regardees
        self.vues = 0
        self.arret = False

    def run(self):
        while not self.arret:
            ok, img = self.cap.read()
            if not ok or img is None:
                time.sleep(0.005)
                continue
            with self.verrou:
                if self.image is not None and self.n > self.vues:
                    self.perdues += 1
                self.image = img
                self.t_image = time.time()
                self.n += 1

    def dernier(self, attendre=False):
        """La derniere image arrivee. `attendre` en reclame une neuve."""
        if attendre:
            with self.verrou:
                repere = self.n
            fin = time.time() + 1.0
            while time.time() < fin:
                with self.verrou:
                    if self.n > repere:
                        break
                time.sleep(0.002)
        with self.verrou:
            self.vues = self.n
            return self.image, self.t_image

    def fermer(self):
        self.arret = True
        self.join(timeout=1.0)


class Main:
    def __init__(self, device=-1, largeur=640, hauteur=480,
                 exposition=120, gain=28, flip=0, filee=True, focus=FOCUS):
        import cv2
        import mediapipe as mp
        self.cv2, self.mp = cv2, mp
        # avant toute construction de graphe : une fois `Hands` construit,
        # le nombre de fils est fige
        print(forcer_fils_mediapipe(int(REGLAGES["fils_detection"])))

        if device < 0:
            device = trouver_camera(largeur, hauteur)
        self.device = device

        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, largeur)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, hauteur)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        if not self.cap.isOpened():
            raise SystemExit(f"impossible d'ouvrir /dev/video{device}")
        self.reglages_camera(exposition, gain, focus)

        # confiance de suivi basse : on prefere un point un peu bruite a une
        # perte de la main, que le filtre rattrape de toute facon
        self.hands = mp.solutions.hands.Hands(
            static_image_mode=False, max_num_hands=1, model_complexity=0,
            min_detection_confidence=0.5, min_tracking_confidence=0.3)
        # 0 = vertical, 1 = horizontal, -1 = 180 deg, None = aucun
        self.flip = flip
        # chronometrage, pour savoir ou passent les millisecondes plutot que
        # de l'estimer : age de l'image servie, puis chaque etape de `lire`
        self.age_image = 0.0
        self.ms_capture = 0.0
        self.ms_detection = 0.0
        self.expo_courante = None     # temps de pose en cours, pour les pas
        self.expo_bornes = (1, 5000)
        self.gain_courant = 0         # gain analogique en cours
        self.gain_bornes = None       # (min, max), ou None si pas de controle
        self.objectif = charger_objectif()
        self.etendue = None      # allongement des doigts
        self.fil = None
        if filee:
            self.fil = FilCapture(self.cap)
            self.fil.start()
            self.fil.dernier(attendre=True)      # on attend la premiere image
        self.image = None
        self.reperes = None
        # si un ajustement de pose echoue, on reutilise la derniere distance
        # valable plutot que de jeter l'image
        self.derniere_distance = None
        self.porte = Porte(v_max=REGLAGES["saut_v_max"],
                           suite_max=REGLAGES["saut_suite_max"],
                           bruit=REGLAGES["saut_bruit_mm"] / 1000.0)
        self.recentes = []       # mediane glissante sur la distance
        self.hors_cadre = 0      # images ou la paume touchait le bord
        self.cos_t = None        # inclinaison de paume sur la derniere image
        self.ref_a = None        # travees de la pose de calibration
        self.ref_b = None
        self.travee_a = None
        self.travee_b = None
        self.lum = 0.0           # luminosite moyenne de la derniere image
        self.reglages_expo = 0   # nombre de rattrapages d'exposition

    def reglages_camera(self, exposition, gain, focus) -> None:
        """Regle la camera APRES l'ouverture, puis la laisse chauffer.

        Deux pieges, tous les deux payes comptant sur l'IMX319 :

        - ouvrir le peripherique REMET LES CONTROLES A LEUR DEFAUT. Les
          ecrire avant VideoCapture, comme faisait ce code, ne sert donc a
          rien : l'exposition manuelle etait effacee a l'ouverture.
        - les premieres images sortent pendant que le capteur etablit son
          exposition. Mesurer ou detecter dessus donne n'importe quoi. J'ai
          conclu trois fois de suite que l'image etait floue alors qu'elle
          etait seulement prise trop tot : 17 de nettete apres 0,25 s,
          216 sur la meme scene au meme focus apres quelques secondes.

        `ctrl` est silencieux sur un controle absent : les reglages propres
        a l'autofocus ne genent pas une camera a focale fixe.
        """
        self.ctrl(white_balance_automatic=0,
                  auto_exposure=1,               # 1 = MANUEL en V4L2, 3 = auto
                  exposure_time_absolute=exposition,
                  gain=gain,
                  # a 1 la camera s'autorise a baisser la cadence pour
                  # allonger la pose ; c'est elle qui decide, pas nous
                  exposure_dynamic_framerate=0,
                  focus_automatic_continuous=0,
                  focus_absolute=focus,
                  zoom_absolute=100)             # 100 = pas de recadrage

        # On attend que la luminosite cesse de deriver, plutot que de parier
        # sur un delai : la camera dit elle-meme quand elle est prete.
        t0, precedente, stables = time.time(), None, 0
        while time.time() - t0 < CHAUFFE_MAX_S:
            ok, img = self.cap.read()
            if not ok or img is None or not img.size:
                continue
            lum = float(img[::8, ::8].mean())
            if precedente is not None and abs(lum - precedente) < 0.5:
                stables += 1
                if stables >= 5:
                    break
            else:
                stables = 0
            precedente = lum
        print("camera prete en %.1f s (luminosite %.0f, focus %d)"
              % (time.time() - t0, precedente or 0.0, focus))

    def ctrl(self, **valeurs) -> None:
        """Ecrit des controles V4L2. Silencieux si l'outil ou le controle manque."""
        if not valeurs:
            return
        arg = ",".join("%s=%d" % (k, int(v)) for k, v in valeurs.items())
        try:
            subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % self.device,
                            "--set-ctrl=" + arg], check=False, capture_output=True)
        except FileNotFoundError:
            pass

    def bornes(self, nom):
        """(min, max) d'un controle V4L2, ou None s'il est introuvable."""
        try:
            r = subprocess.run(["v4l2-ctl", "-d", "/dev/video%d" % self.device,
                                "--list-ctrls"], capture_output=True, text=True)
        except FileNotFoundError:
            return None
        for ligne in r.stdout.splitlines():
            if nom not in ligne:
                continue
            mn = mx = None
            for jeton in ligne.split():
                if jeton.startswith("min="):
                    mn = int(jeton[4:])
                elif jeton.startswith("max="):
                    mx = int(jeton[4:])
            if mn is not None and mx is not None:
                return mn, mx
        return None

    def luminosite(self, n=4):
        """Luminosite moyenne de l'image, 0 a 255."""
        vals = []
        for _ in range(n):
            ok, img = self._brute(attendre=True)
            if ok and img is not None and img.size:
                vals.append(float(img.mean()))
        return sum(vals) / len(vals) if vals else 0.0

    def vider(self, n=6):
        """Jette n images. V4L2 garde quatre tampons en file : sans ca, on
        mesure la luminosite d'avant le changement de reglage. En capture
        filee le fil ne garde que la derniere image, mais il faut quand meme
        laisser passer les images d'avant le changement de reglage."""
        for _ in range(n):
            self._brute(attendre=True)

    def _brute(self, attendre=False):
        """Une image, du fil de capture s'il tourne, sinon directement.

        Le fil change tout pour la latence. La camera delivre 30 images par
        seconde, MediaPipe en consomme sept : la file de tampons V4L2 reste
        donc pleine en permanence et `cap.read()` rend systematiquement la
        plus ancienne. On traitait une image perimee a chaque tour. Le fil
        vide la file aussi vite qu'elle se remplit et ne conserve que la
        derniere arrivee, si bien que la decompression MJPEG quitte au passage
        le chemin critique - la latence baisse et la cadence monte.
        """
        if self.fil is None:
            ok, img = self.cap.read()
            self.age_image = 0.0
            return ok, img
        img, t_img = self.fil.dernier(attendre)
        self.age_image = (time.time() - t_img) if img is not None else 0.0
        return img is not None, img

    def lire(self) -> Optional[dict]:
        t_a = time.time()
        ok, image = self._brute()
        self.ms_capture = 1000.0 * (time.time() - t_a)
        if not ok:
            return None
        if self.flip is not None:
            image = self.cv2.flip(image, self.flip)
        self.image = image
        t_b = time.time()
        res = self.hands.process(self.cv2.cvtColor(image, self.cv2.COLOR_BGR2RGB))
        self.ms_detection = 1000.0 * (time.time() - t_b)
        if not res.multi_hand_landmarks:
            self.reperes = None
            return None
        lm = res.multi_hand_landmarks[0].landmark
        self.reperes = lm               # bruts : c'est eux qu'on dessine
        h, w = image.shape[:2]
        if self.objectif is not None and REGLAGES["redressement"]:
            import numpy as _np
            lm = redresser(lm, w, h, self.objectif, self.flip, self.cv2, _np)
        # quatre travees poignet -> bases des doigts plutot qu'une seule :
        # le bruit de detection se moyenne, et aucune ne s'effondre quand le
        # poing se ferme (contrairement a la largeur de paume 5-17)
        taille = sum(math.hypot((lm[0].x - lm[k].x) * w, (lm[0].y - lm[k].y) * h)
                     for k in (5, 9, 13, 17)) / 4.0
        ecart = math.hypot((lm[4].x - lm[8].x) * w, (lm[4].y - lm[8].y) * h)
        # Base du majeur (9) : le point le plus stable de la main. Le bout
        # de l'index, essaye avant, se deplace vers le pouce quand on pince -
        # fermer la pince faisait alors tourner la base.
        cx = lm[9].x
        cy = lm[9].y

        mw = getattr(res, "multi_hand_world_landmarks", None)
        pince = _pince_3d(mw[0].landmark if mw else None, lm, w, h)
        self.cos_t = _inclinaison(mw[0].landmark if mw else None)
        a, b = _travees(lm, w, h, REGLAGES["marge_cadre"])
        self.travee_a, self.travee_b = a, b
        dist = None
        if a is not None:
            if self.ref_a and self.ref_b:
                p = REGLAGES["travee_exposant"]
                # divise par 2^(1/p) pour que u vaille 1 a la pose de
                # calibration : les millimetres affiches deviennent honnetes
                u = (((a / self.ref_a) ** p + (b / self.ref_b) ** p) ** (1.0 / p)
                     / 2.0 ** (1.0 / p))
                dist = REGLAGES["ref_distance_m"] / max(u, 1e-6)
            else:
                dist = REGLAGES["aire_echelle"] / a
        if dist is None:
            self.hors_cadre += 1
        if dist is not None:
            n = max(1, int(REGLAGES["mediane_profondeur"]))
            self.recentes.append(dist)
            self.recentes = self.recentes[-n:]
            dist = sorted(self.recentes)[len(self.recentes) // 2]
            dist = self.porte(dist, time.time())
        if dist is None:
            dist = self.derniere_distance
        else:
            self.derniere_distance = dist
        if dist is None:
            return None
        self.etendue = _etendue_doigts(lm, w, h, a)
        index, autres = _index_et_autres(lm, w, h, a)
        return {"x": cx, "y": cy, "taille": taille, "pince": pince,
                "index": index, "autres": autres,
                "etendue": self.etendue,
                "distance": dist}

    def annoter(self, chemin: str) -> None:
        if self.image is None:
            return
        img = self.image.copy()
        if self.reperes is not None:
            h, w = img.shape[:2]
            pts = [(int(p.x * w), int(p.y * h)) for p in self.reperes]
            for a, b in self.mp.solutions.hands.HAND_CONNECTIONS:
                self.cv2.line(img, pts[a], pts[b], (0, 255, 0), 2)
            for p in pts:
                self.cv2.circle(img, p, 3, (0, 0, 255), -1)
        self.cv2.imwrite(chemin, img)

    def fermer(self):
        if self.fil is not None:
            self.fil.fermer()       # avant release : un seul lecteur de cap
        self.cap.release()


# ------------------------------------------------------------ calibration

def _publier_calibration(visu, main, consigne, reste=None,
                         attendu=None, ecran=None) -> None:
    """Retour camera pendant la calibration.

    Jusqu'ici la calibration se faisait a l'aveugle : le panneau camera
    n'apparait qu'une fois la boucle de pilotage lancee, c'est-a-dire apres.
    Se placer correctement relevait donc de la devinette, et un echec disait
    "main non detectee" sans qu'on puisse voir si la main etait cadree, nette,
    ou simplement absente.
    """
    if visu is None and ecran is None:
        return
    d = {"etape": consigne,
         "main": "vue" if main.reperes is not None else "ABSENTE"}
    if reste is not None:
        d["reste"] = "%.0f s" % reste
    if main.travee_a:
        d["travee px"] = "%.0f" % main.travee_a
    if attendu:
        d["attendu"] = attendu
    if ecran is not None:
        ecran.poser(_annoter(main, main.image, main.reperes), d)
    if visu is not None:
        jpeg = _vue_annotee(main)
        if jpeg is not None:
            visu.publier_image(jpeg, d)


def _recolter(main: Main, duree: float, bavard: bool = False,
              visu=None, consigne: str = "mesure", ecran=None) -> dict:
    """Accumule les mesures pendant une duree, par grandeur.

    Avec bavard, affiche la distance vue en direct : sans ca, impossible de
    savoir pendant un balayage si la mesure suit vraiment la main.
    """
    v = {"taille": [], "pince": [], "y": [], "dist": [],
         "tr_a": [], "tr_b": [], "doigts": []}
    # entre deux etapes la main fait un grand bond volontaire : sans remise a
    # zero, la porte le prendrait pour une aberration
    main.porte.reset()
    main.recentes = []
    fin = time.time() + duree
    prochaine = 0.0
    while time.time() < fin:
        m = main.lire()
        if time.time() > prochaine:
            prochaine = time.time() + 0.25
            _publier_calibration(visu, main, consigne, fin - time.time(),
                                 ecran=ecran)
        if m:
            v["taille"].append(m["taille"])
            if main.travee_a:
                v["tr_a"].append(main.travee_a)
                v["tr_b"].append(main.travee_b)
            v["pince"].append(m["pince"])
            if m.get("etendue"):
                v["doigts"].append(m["etendue"])
            v["y"].append(m["y"])
            v["dist"].append(m["distance"])
            if bavard and len(v["dist"]) % 3 == 0:
                print("\r   %.0f mm   " % (1000 * m["distance"]),
                      end="", flush=True)
    if bavard:
        print("\r" + " " * 20)
    return v


def _mediane(v):
    w = sorted(v)
    return w[len(w) // 2]


def _quantile(v, q):
    w = sorted(v)
    return w[int(q * (len(w) - 1))]


def _correlation(xs, ys):
    """Coefficient de Pearson : dit si la relation vaut quelque chose."""
    n = len(xs)
    if n < 3:
        return 0.0
    mx = sum(xs) / n
    my = sum(ys) / n
    sx = sum((x - mx) ** 2 for x in xs) ** 0.5
    sy = sum((y - my) ** 2 for y in ys) ** 0.5
    if sx < 1e-9 or sy < 1e-9:
        return 0.0
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / (sx * sy)


def _pente(xs, ys):
    """Moindres carres : pente de ys en fonction de xs."""
    n = len(xs)
    mx = sum(xs) / n
    my = sum(ys) / n
    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    den = sum((x - mx) ** 2 for x in xs)
    return num / den if den > 1e-9 else 0.0


def calibrer(main: Main, visu=None, ecran=None) -> dict:
    """Quatre temps, et du temps pour se placer.

    Le balayage vertical a disparu : la plage de pilotage est desormais la
    pleine hauteur d'image, il n'y a plus rien a y mesurer. Restent la pose de
    travail, qui fixe la reference et la pince ouverte, puis la pince fermee,
    puis les deux bouts de la course en profondeur.
    """
    attente = REGLAGES["calibration_placement_s"]
    duree = REGLAGES["calibration_mesure_s"]
    # Course de profondeur minimale acceptee, EN METRES. Cette variable
    # valait `calibration_mini_s`, un delai en secondes : 1,2. Comparee a une
    # course reelle de l'ordre de 0,30 m, la condition etait donc toujours
    # vraie, et toute calibration repartait avec une plage de +/- 1,2 m
    # autour du milieu - d_proche negatif compris. D'ou une profondeur sans
    # rapport avec les deux poses mesurees, et le message "la profondeur sera
    # approximative" a chaque fois.
    mini = REGLAGES["course_mini_m"]
    print("\ncalibration, quatre temps")
    print("place-toi, la mesure part au bout de %.0f s.\n" % attente)

    courante = [""]                     # consigne en cours, pour le panneau

    def etape(n, consigne, detail):
        """Attente fixe avant chaque mesure, avec decompte.

        La detection d'immobilite a ete retiree : elle imposait de tenir la
        main parfaitement fixe pendant une demi-seconde sur trois criteres a
        la fois, et quand elle n'y arrivait pas elle mesurait quand meme en
        noyant la console de chiffres. Une attente annoncee, qu'on voit
        descendre, se gere sans rien deviner.
        """
        courante[0] = "%d/4  %s" % (n, consigne)
        print(" %s" % courante[0])
        print("      %s" % detail)
        fin = time.time() + attente
        prochaine, affiche = 0.0, None
        while True:
            t = time.time()
            if t >= fin:
                break
            main.lire()                  # garder le flux camera vivant
            if t > prochaine:
                prochaine = t + 0.2
                _publier_calibration(visu, main, courante[0], fin - t,
                                     ecran=ecran)
            reste = int(fin - t) + 1
            if reste != affiche:
                affiche = reste
                print("      %d" % reste, flush=True)
            time.sleep(0.01)
        print("   -- mesure --", flush=True)

    etape(1, "POSE DE TRAVAIL : main OUVERTE, paume vers la camera",
          "doigts bien ecartes, a la distance ou tu piloteras le plus souvent")
    v = _recolter(main, duree, visu=visu, consigne=courante[0], ecran=ecran)
    if len(v["dist"]) < 5:
        raise SystemExit("main non detectee - verifie l'eclairage et le cadrage")
    ref = _mediane(v["taille"])
    pince_ouverte = _mediane(v["pince"])
    doigts_ouverts = _mediane(v["doigts"]) if v["doigts"] else None
    # C'est la seule pose ou la paume est franchement de face : elle fixe donc
    # les deux travees de reference, a partir desquelles la profondeur est
    # calculee ensuite.
    if len(v["tr_a"]) >= 5:
        main.ref_a = _mediane(v["tr_a"])
        main.ref_b = _mediane(v["tr_b"])
        print("      travees de reference : %.0f px (doigts) et %.0f px (paume)"
              % (main.ref_a, main.ref_b))

    etape(2, "PINCE FERMEE : pouce et index qui se TOUCHENT",
          "colle-les vraiment l'un contre l'autre, sans bouger la main")
    v = _recolter(main, duree, visu=visu, consigne=courante[0], ecran=ecran)
    pince_fermee = _mediane(v["pince"]) if len(v["pince"]) >= 5 else 0.25
    doigts_pinces = _mediane(v["doigts"]) if v["doigts"] else None

    mini = REGLAGES["course_mini_m"]
    etape(3, "LE PLUS PRES : avance la main vers la camera",
          "aussi pres que tu la piloteras, main ouverte")
    v = _recolter(main, duree, bavard=True, visu=visu, consigne=courante[0], ecran=ecran)
    if len(v["dist"]) < 5:
        raise SystemExit("main perdue pendant la calibration de profondeur")
    d_proche = _quantile(v["dist"], 0.15)

    etape(4, "LE PLUS LOIN : recule la main",
          "aussi loin que tu la piloteras, main ouverte")
    v = _recolter(main, duree, bavard=True, visu=visu, consigne=courante[0], ecran=ecran)
    if len(v["dist"]) < 5:
        raise SystemExit("main perdue pendant la calibration de profondeur")
    d_loin = _quantile(v["dist"], 0.85)

    if d_loin - d_proche < mini:
        print("\n  course de profondeur de %.0f mm seulement : trop peu pour"
              % (1000 * (d_loin - d_proche)))
        print("  piloter. On elargit a %.0f mm, la profondeur sera approximative."
              % (2000 * mini))
        milieu = (d_loin + d_proche) / 2.0
        d_proche, d_loin = milieu - mini, milieu + mini
    if pince_ouverte - pince_fermee < 0.15:
        print("  attention : course de pince faible (%.2f a %.2f)."
              % (pince_fermee, pince_ouverte))
        pince_fermee = max(0.05, pince_ouverte - 0.4)

    print("\n  taille de reference    : %.0f px" % ref)
    print("  pince                  : %.2f fermee a %.2f ouverte"
          % (pince_fermee, pince_ouverte))
    if doigts_ouverts and doigts_pinces:
        print("  doigts                 : %.2f main ouverte, %.2f en pincant"
              % (doigts_ouverts, doigts_pinces))
        # Ces deux valeurs decident si les gestes sont lisibles : une main
        # ouverte doit depasser veille_paume, et un pincement rester
        # au-dessus de veille_poing, sans quoi il passe pour un poing.
        if doigts_ouverts <= REGLAGES["veille_paume"]:
            print("  attention : main ouverte sous le seuil %.2f, la"
                  " reouverture du poing ne sera pas vue."
                  % REGLAGES["veille_paume"])
        if doigts_pinces <= REGLAGES["veille_poing"]:
            print("  attention : ton pincement est lu comme un poing"
                  " (seuil %.2f). Garde les trois autres doigts tendus."
                  % REGLAGES["veille_poing"])
    print("  profondeur pilotee     : %.0f mm (pres) a %.0f mm (loin)"
          % (1000 * d_proche, 1000 * d_loin))
    return {"ref": ref, "pince_ouverte": pince_ouverte,
            "pince_fermee": pince_fermee,
            "d_proche": d_proche, "d_loin": d_loin}


def table_hauteur(resoudre, r_min, r_max, pas=20, marge=1.0, bavard=True,
                  plancher=0.0):
    """Hauteur atteignable en fonction du rayon, relevee par dichotomie.

    La course verticale depend fortement du rayon : pres de l'axe le bras est
    bride, loin il descend jusqu'a la table. Une plage figee gaspille
    l'essentiel de la course ou propose des cibles inatteignables.
    """
    t0 = time.time()
    table = []
    for R in range(int(r_min), int(r_max) + 1, pas):
        depart = None
        for z in (40.0, 100.0, 160.0, 20.0, 220.0, 260.0,
                  plancher + 10.0, plancher + 40.0):
            if resoudre(R, z)[0] is not None:
                depart = z
                break
        if depart is None:
            continue
        bas, haut = depart, depart
        # Plus bas : la dichotomie partait de zero, ce qui etait le niveau
        # de la table avant que le boitier soit agrandi vers le bas. Depuis,
        # la table est a sol_z (-47) et un plancher a zero rendait les objets
        # poses dessus inatteignables.
        a, b = plancher, depart
        for _ in range(9):
            m = (a + b) / 2.0
            if resoudre(R, m)[0] is not None:
                b = bas = m
            else:
                a = m
        a, b = depart, 320.0        # plus haut
        for _ in range(9):
            m = (a + b) / 2.0
            if resoudre(R, m)[0] is not None:
                a = haut = m
            else:
                b = m
        if haut - bas > 15.0:
            table.append((float(R), bas + marge, haut - marge))
    if bavard:
        if table:
            print("course verticale relevee en %.1f s : R %.0f a %.0f mm, "
                  "Z de %.0f a %.0f mm"
                  % (time.time() - t0, table[0][0], table[-1][0],
                     min(t[1] for t in table), max(t[2] for t in table)))
        else:
            print("aucune hauteur atteignable - verifie les butees")
    return table


def bornes_hauteur(table, rayon):
    """Interpole la course verticale disponible au rayon demande."""
    if not table:
        return 90.0, 200.0   # repli : seulement si le releve a tout rate
    if rayon <= table[0][0]:
        return table[0][1], table[0][2]
    if rayon >= table[-1][0]:
        return table[-1][1], table[-1][2]
    for i in range(len(table) - 1):
        r0, b0, h0 = table[i]
        r1, b1, h1 = table[i + 1]
        if r0 <= rayon <= r1:
            f = (rayon - r0) / (r1 - r0)
            return b0 + (b1 - b0) * f, h0 + (h1 - h0) * f
    return table[-1][1], table[-1][2]


def _deprojeter(m: dict, r: dict):
    """Annule l'etalement de perspective quand la main s'approche.

    Une camera ne mesure pas une position mais un rapport : un point a la
    position laterale X et a la distance d tombe en pixel (u - cx) = f.X/d.
    Une main qui avance en ligne droite hors de l'axe optique garde donc X
    constant pendant que d diminue, et son image derive vers le bord. Le bras
    part alors en rotation ou en hauteur alors que rien n'a bouge lateralement.

    Retrouver X demande en principe la focale f, donc une calibration au
    damier. Elle s'annule ici : la distance est elle-meme deduite des travees
    de la paume, et le facteur d'echelle restant est absorbe par les bornes
    x_min / x_max du mappage, qui normalisent de toute facon. Il ne reste que
    le rapport des distances, sans aucune mesure a fournir.

    A la distance de calibration le facteur vaut 1 : comportement strictement
    identique a l'ancien. L'erreur heritee est celle de l'indice de
    profondeur, mais multipliee par l'ecart au centre de l'image - nulle sur
    l'axe, maximale au bord.
    """
    x, y = m["x"], m["y"]
    if not r["deprojection"] or not m.get("distance"):
        return x, y
    k = m["distance"] / r["ref_distance_m"]
    return 0.5 + (x - 0.5) * k, 0.5 + (y - 0.5) * k


def _etendue_doigts(lm, w, h, travee):
    """Allongement des quatre doigts, rapporte a la taille de la paume.

    Distance poignet -> bout de chaque doigt, divisee par la travee
    poignet -> articulations. Main ouverte, le bout d'un doigt est environ
    deux fois plus loin que son articulation ; poing ferme, il revient
    pratiquement dessus. Le rapport passe donc de ~2 a ~1, un ecart enorme
    que ni l'orientation ni le bruit ne franchissent.

    Le pouce est exclu : replie dans le poing, MediaPipe le place mal.
    """
    if not travee:
        return None
    d = sum(math.hypot((lm[k].x - lm[0].x) * w, (lm[k].y - lm[0].y) * h)
            for k in (8, 12, 16, 20)) / 4.0
    return d / travee


def _index_et_autres(lm, w, h, travee):
    """Allongement de l'index, et moyenne des trois doigts suivants."""
    if not travee:
        return None, None
    d = [math.hypot((lm[k].x - lm[0].x) * w, (lm[k].y - lm[0].y) * h) / travee
         for k in (8, 12, 16, 20)]
    return d[0], sum(d[1:]) / 3.0


class Clic:
    """Compte les clics de poing : poing ferme PUIS rouvert.

    Rend "clic" a chaque clic, et "double" si le precedent date de moins de
    `clic_double_s`. Le premier n'est pas retarde pour attendre un eventuel
    second : le bras est deja tenu depuis la fermeture du poing.
    """

    def __init__(self):
        self.etat = None        # "poing" ou "ouvert"
        self.depuis = 0.0       # depuis quand cet etat est tenu
        self.valide = False     # le poing courant a ete tenu assez longtemps
        # -1e9 et non 0 : avec 0, tout clic survenant dans les premieres
        # secondes du programme serait pris pour le second d'un double.
        self.dernier_clic = -1e9
        self.clics = 0

    def __call__(self, etendue, t, r):
        """Rend "clic", "double", ou None. Un seul evenement par appel."""
        if etendue is None:
            return None
        if etendue < r["veille_poing"]:
            etat = "poing"
        elif etendue > r["veille_paume"]:
            etat = "ouvert"
        else:
            return None                      # zone neutre : rien ne progresse
        if etat != self.etat:
            self.etat, self.depuis, = etat, t
            if etat == "poing":
                self.valide = False
            elif self.valide:
                # poing tenu assez longtemps PUIS rouvert : c'est un clic
                self.valide = False
                if t - self.dernier_clic <= r["clic_double_s"]:
                    self.dernier_clic, self.clics = -1e9, 0
                    return "double"
                self.dernier_clic, self.clics = t, self.clics + 1
                return "clic"
            return None
        if etat == "poing" and t - self.depuis >= r["veille_tenu_s"]:
            self.valide = True
        return None


class Pince:
    """Ouvert ou ferme, avec hysteresis. Pas de position intermediaire.

    L'ouverture etait proportionnelle a l'ecart pouce-index rapporte a la
    taille de la paume. Mais les deux ne raccourcissent pas de la meme facon
    quand la main tourne : l'ecart est porte par deux doigts, la taille par
    toute la paume, et leur rapport derive donc avec l'orientation. Viser une
    ouverture precise demandait de tenir la main bien de face.

    En binaire, cette derive n'a plus qu'a ne pas traverser le seuil - une
    exigence bien plus faible. Et l'hysteresis empeche de battre autour :
    on ferme sous le seuil bas, on ne rouvre qu'au-dessus du seuil haut, les
    deux etant distincts. Entre les deux, la pince garde son etat.

    Les seuils sont des fractions de la course calibree, donc ils suivent la
    main de chacun sans reglage absolu.
    """

    def __init__(self):
        self.ouverte = True
        self.bascules = 0

    # course : ouverture demandee en position ouverte, en mm. Doit valoir
    # pince.mm_ouverte de bras_params.json (43 mm releves le 22/12/2026) ;
    # non importe depuis bras_servo, qui exige le routeur Arduino et n'est
    # donc pas chargeable en mode sans servos.
    def __call__(self, pr, cal, r, course=43.0):
        plage = cal["pince_ouverte"] - cal["pince_fermee"]
        if not r["pince_binaire"] or plage <= 1e-6:
            return _interp(pr, cal["pince_fermee"], cal["pince_ouverte"],
                           0.0, course)
        bas = cal["pince_fermee"] + r["pince_seuil_bas"] * plage
        haut = cal["pince_fermee"] + r["pince_seuil_haut"] * plage
        if self.ouverte and pr < bas:
            self.ouverte, self.bascules = False, self.bascules + 1
        elif not self.ouverte and pr > haut:
            self.ouverte, self.bascules = True, self.bascules + 1
        return course if self.ouverte else 0.0


_PINCE = Pince()


class Gestes:
    """Ce que la main demande : piloter, maintenir, replier, pincer.

        poing ferme              le bras se fige tout de suite, pince inchangee
        main rouverte            le bras reste fige
        pincer / ecarter         la pince suit, le bras reste fige
        pince arrivee fermee     le pilotage est rendu
        nouveau clic de poing    le pilotage est rendu
        double clic              repos ; un clic en sort
        poing puis index tendu   controle fin, une fois la main rouverte
        clic en controle fin     pilotage normal ; la pince, elle, n'en sort pas

    Le poing et le pincement partagent le meme indicateur : fermer la main
    rapproche le pouce de l'index, et a la reouverture ils sont encore
    proches quand le poing n'est deja plus reconnu. Se contenter d'ignorer la
    pince PENDANT le poing laissait donc passer une fausse fermeture juste
    avant et juste apres. D'ou deux protections : la suspension des que les
    doigts se replient vite, et le verrou, qui garde la pince dans son etat
    apres un poing jusqu'a un vrai pincement - main d'abord rouverte, puis
    pouce et index rejoints. Une piece tenue n'est ainsi pas lachee en
    rouvrant la main : il faut pincer, puis ecarter.
    """

    def __init__(self, ouverture=43.0):
        self.clic = Clic()
        self.automate = Pince()
        self.recents = []        # (instant, etendue) pour voir la chute
        self.poing = False       # d'un poing reconnu a la main rouverte
        self.suspendu = False    # main en train de se fermer
        self.tient = False       # maintien demande par un clic
        self.repos = False
        self.fin = False         # controle fin actif
        self.fin_neuf = False    # origine de la zone fine a (re)prendre
        self.index_vu = False    # index tendu reconnu, main pas encore rouverte
        self.index_depuis = None
        self.index_perdu = None
        self.fermeture = None    # debut de la fermeture de pince en cours
        self.verrou = False      # pince gardee depuis le dernier poing
        self.arme = False        # main rouverte depuis : un pincement compte
        self.verrou_avant = (False, False)
        self.ouverture = ouverture

    @property
    def fige(self):
        """Le bras ne doit pas bouger."""
        return (self.poing or self.suspendu or self.tient
                or self.fermeture is not None)

    def _lire_index(self, index, autres, t, r):
        """Index seul tendu, poing encore ferme par ailleurs. Rend True a
        l'instant ou le geste est reconnu."""
        if index is None or autres is None or self.repos:
            return False
        if index >= r["fin_index_mini"] and autres <= r["fin_autres_maxi"]:
            self.index_perdu = None
            if self.index_depuis is None:
                self.index_depuis = t
            if not self.index_vu and t - self.index_depuis >= r["fin_tenu_s"]:
                self.index_vu = True
                return True
            return False
        self.index_depuis = None
        # index replie sans avoir rouvert la main : on renonce
        if self.index_vu and index < r["veille_poing"]:
            if self.index_perdu is None:
                self.index_perdu = t
            elif t - self.index_perdu >= r["veille_tenu_s"]:
                self.index_vu, self.index_perdu = False, None
        else:
            self.index_perdu = None
        return False

    def lire(self, etendue, t, r, index=None, autres=None):
        """Met l'etat a jour. Rend un message a afficher, ou None."""
        if etendue is None:
            return None
        fenetre = t - r["fermeture_fenetre_s"]
        self.recents = [x for x in self.recents if x[0] >= fenetre]
        self.recents.append((t, etendue))
        self.suspendu = (etendue < r["veille_paume"]
                         and max(x[1] for x in self.recents) - etendue
                         >= r["fermeture_chute"])

        evenement = self.clic(etendue, t, r)
        if etendue < r["veille_poing"]:
            if not self.poing:
                self.poing = True
                self.verrou_avant = (self.verrou, self.arme)
                self.verrou, self.arme = True, False
                self.index_vu, self.index_depuis = False, None
                self.index_perdu = None
        if self.poing and self._lire_index(index, autres, t, r):
            return "index : rouvre la main pour le controle fin"
        if not self.poing or etendue <= r["veille_paume"]:
            return None

        # la main vient de se rouvrir
        self.poing = False
        if self.index_vu:
            self.index_vu = False
            self.clic.dernier_clic = -1e9    # ce poing n'est pas un clic
            self.fin, self.fin_neuf, self.tient = True, True, False
            return "controle fin : tout le champ sur %.0f mm" % r["fin_course_mm"]
        if evenement is None:
            # poing trop bref pour etre voulu : comme s'il n'avait pas eu lieu
            self.verrou, self.arme = self.verrou_avant
            return None
        if evenement == "double":
            self.repos, self.tient, self.fermeture = True, False, None
            self.ouverture, self.automate.ouverte = r["pince_repos_mm"], True
            self.fin = False
            return "double clic : bras au repos"
        if self.repos:
            self.repos = self.tient = False
            return "clic : reprise du pilotage"
        if self.fin:
            self.fin = self.tient = False
            return "clic : retour au pilotage normal"
        self.tient = not self.tient
        return ("clic : bras maintenu, pince pilotable" if self.tient
                else "clic : bras rendu au pilotage")

    def pince(self, pr, cal, r):
        """Ouverture demandee, en mm. Meme signature que Pince."""
        if self.poing or self.suspendu:
            return self.ouverture
        if self.verrou:
            plage = cal["pince_ouverte"] - cal["pince_fermee"]
            if pr > cal["pince_fermee"] + r["pince_seuil_haut"] * plage:
                self.arme = True
            if (not self.arme
                    or pr >= cal["pince_fermee"] + r["pince_seuil_bas"] * plage):
                return self.ouverture
            self.verrou = False          # pincement volontaire
        v = self.automate(pr, cal, r)
        if v > 0.5:
            self.fermeture = None        # rouverte avant la butee
        elif self.ouverture > 0.5:
            self.fermeture = time.time()
        self.ouverture = v
        return v

    def pince_fermee(self):
        """Les mors sont arrives : le pilotage est rendu, fin ou normal."""
        self.fermeture, self.tient = None, False


def commandes(m: dict, cal: dict, r: dict, table=None, pince=None):
    # les valeurs corrigees sont rangees dans m pour que le panneau camera
    # puisse les afficher a cote des brutes, et qu'on voie l'effet en direct
    mx, my = _deprojeter(m, r)
    m["x_corr"], m["y_corr"] = mx, my

    mir = -1.0 if r.get("miroir") else 1.0
    base = r["base_centre"] + r["base_sens"] * mir * _interp(
        mx, r["x_min"], r["x_max"], -r["base_amplitude"], r["base_amplitude"])

    # distance en metres, issue de l'ajustement de pose : main pres de la
    # camera -> bras tendu. Aucune correction d'inclinaison a appliquer.
    dist = m["distance"]
    if r["r_sens"] * mir > 0:
        rayon = _interp(dist, cal["d_loin"], cal["d_proche"],
                        r["r_min"], r["r_max"])
    else:
        rayon = _interp(dist, cal["d_loin"], cal["d_proche"],
                        r["r_max"], r["r_min"])

    # la course verticale suit le rayon : toute la hauteur de l'image sert
    bas, haut = bornes_hauteur(table, rayon)
    if r["z_sens"] > 0:
        z = _interp(my, r["y_min"], r["y_max"], haut, bas)
    else:
        z = _interp(my, r["y_min"], r["y_max"], bas, haut)

    ouverture = (pince or _PINCE)(m["pince"], cal, r)
    return base, rayon, z, ouverture, 1000.0 * dist


def commandes_cartesien(m: dict, cal: dict, r: dict, pince=None):
    """Avance et deport lateral, au lieu d'un angle et d'un rayon.

    En polaire la profondeur commande le rayon : le bras s'allonge dans la
    direction ou il pointe deja, si bien qu'"avancer la main" envoie la pince
    vers l'avant-gauche quand la base est a 35 degres, et vers l'avant-droit
    a 145. La direction du geste depend de l'endroit ou l'on se trouve.

    Ici les deux grandeurs sont independantes et toutes deux en millimetres :
    l'avance devant l'axe de base, et le deport lateral. Consequence utile, la
    zone morte laterale cesse d'etre un angle dont la valeur en millimetres
    double entre le bras replie et le bras tendu.

    La verticale n'est pas touchee : elle reste calculee comme en polaire, a
    partir de la course disponible au rayon atteint. Le but est de mesurer un
    seul changement a la fois.
    """
    mx, my = _deprojeter(m, r)
    m["x_corr"], m["y_corr"] = mx, my

    mir = -1.0 if r.get("miroir") else 1.0
    lat = r["lat_sens"] * mir * _interp(mx, r["x_min"], r["x_max"],
                                        -r["lat_amplitude"], r["lat_amplitude"])
    dist = m["distance"]
    if r["r_sens"] * mir > 0:
        av = _interp(dist, cal["d_loin"], cal["d_proche"],
                     r["av_min"], r["av_max"])
    else:
        av = _interp(dist, cal["d_loin"], cal["d_proche"],
                     r["av_max"], r["av_min"])

    ouverture = (pince or _PINCE)(m["pince"], cal, r)
    return av, lat, ouverture, 1000.0 * dist


class ZoneFine:
    """Tout le champ de la camera ramene a quelques centimetres.

    On part des memes commandes filtrees que le pilotage normal et on n'en
    garde que l'ECART depuis l'entree, reduit a la course voulue. Sens,
    miroir, filtres et correction de perspective sont donc les memes, et le
    bras ne bouge pas a l'entree, ou que soit la main dans l'image.
    """

    def __init__(self, av, lat, z, main, course_z):
        self.av, self.lat, self.z = av, lat, z      # position du bras
        self.main = main                            # commandes a l'entree
        self.course_z = max(course_z, 1.0)
        self.rayon = math.hypot(av, lat)
        self.angle = math.degrees(math.atan2(lat, av))

    def __call__(self, av, lat, z, r):
        c = r["fin_course_mm"]
        d_av = (av - self.main[0]) * c / max(abs(r["av_max"] - r["av_min"]), 1.0)
        d_lat = (lat - self.main[1]) * c / max(2.0 * abs(r["lat_amplitude"]), 1.0)
        d_z = (z - self.main[2]) * c / self.course_z
        if not r["cartesien"]:
            # en polaire, avancer la main allonge le bras dans SA direction
            a = math.radians(self.angle)
            d_av, d_lat = (d_av * math.cos(a) - d_lat * math.sin(a),
                           d_av * math.sin(a) + d_lat * math.cos(a))
        # memes limites que le pilotage normal, elargies au point de depart
        # pour ne pas creer de saut s'il se trouve juste au bord
        bornes = dict(r, r_min=min(r["r_min"], self.rayon),
                      r_max=max(r["r_max"], self.rayon),
                      base_amplitude=max(r["base_amplitude"], abs(self.angle)))
        av, lat, rayon, angle = rabattre(self.av + d_av, self.lat + d_lat, bornes)
        return av, lat, rayon, angle, self.z + d_z


def rabattre(av: float, lat: float, r: dict):
    """Ramene une consigne cartesienne dans le secteur atteignable.

    L'espace du bras est un secteur d'anneau, pas un pave : une consigne
    cartesienne peut tomber dehors. Laisser la cinematique inverse echouer
    figerait le bras dans les coins, sans explication visible. On projette
    donc sur le point atteignable le plus proche et la pince glisse le long
    du bord, ce qui se comprend tout de suite en le faisant.
    """
    rayon = math.hypot(av, lat)
    if rayon < 1e-6:
        return r["r_min"], 0.0, r["r_min"], 0.0
    angle = _borne(math.degrees(math.atan2(lat, av)),
                   -r["base_amplitude"], r["base_amplitude"])
    rayon = _borne(rayon, r["r_min"], r["r_max"])
    a = math.radians(angle)
    return rayon * math.cos(a), rayon * math.sin(a), rayon, angle


# ----------------------------------------------------------------- moteur

class Resolveur:
    """Cinematique inverse avec continuite : parmi les solutions possibles,
    on garde celle qui ressemble le plus a la precedente. Sans ca, le bras
    saute d'une configuration a l'autre d'une image sur l'autre."""

    def __init__(self, bras, filtre, tolerance: float, pas: float = 5.0):
        self.b = bras
        self.filtre = filtre
        self.tol = tolerance
        self.pas = pas
        self.precedent: Optional[Sequence[float]] = None
        self.ecart_precedent = 0.0
        # combien d'orientations de pince il faut essayer, et combien de
        # branches la cinematique rend : si c'est la que passe le temps,
        # autant le savoir avant d'optimiser au hasard
        self.essais = 0
        self.branches = 0
        # Memoire de la derniere consigne. Les ancres imposent une zone morte
        # avant la cinematique : main immobile, (x, y, z) est rigoureusement
        # identique d'une image a l'autre, au bit pres, et on recalculait
        # pourtant la meme pose et les memes collisions. C'est precisement
        # quand on vise soigneusement qu'on payait pour rien.
        self._cle = None
        self._res = (None, 0.0)
        self.reprises = 0

    def _offsets(self):
        o = [0.0]
        k = self.pas
        while k <= self.tol + 1e-9:
            o.extend((-k, k))
            k += self.pas
        # on prefere la verticale, avec un biais pour l'inclinaison retenue la
        # fois precedente : sans ce biais la pince oscille entre deux solutions
        o.sort(key=lambda d: abs(d) + 0.9 * abs(d - self.ecart_precedent))
        return o

    def __call__(self, x, y, z):
        from bras_ik import PINCE_BAS
        if (x, y, z) == self._cle:
            self.reprises += 1
            return self._res
        for d in self._offsets():
            self.essais += 1
            sols = self.b.ik_toutes(x, y, z, orientation=PINCE_BAS + d,
                                    filtre=self.filtre)
            self.branches += len(sols)
            if not sols:
                continue
            if self.precedent is not None:
                sols.sort(key=lambda s: max(abs(a - b) for a, b in
                                            zip(s.servos, self.precedent)))
            self.precedent = sols[0].servos
            self.ecart_precedent = d
            self._cle, self._res = (x, y, z), (sols[0], d)
            return self._res
        self._cle, self._res = (x, y, z), (None, 0.0)
        return self._res


def _annoter(main, img, reperes, large=0):
    """Squelette sur une COPIE de l'image. Rend l'image dessinee.

    Separe de l'encodage JPEG parce que les deux sorties n'ont pas les memes
    besoins : le navigateur veut un JPEG reduit, l'ecran HDMI veut l'image
    en pleine definition et aucun encodage.
    """
    if img is None:
        return None
    h0, w0 = img.shape[:2]
    if large > 0 and w0 > large:
        img = main.cv2.resize(img, (large, max(1, round(h0 * large / w0))),
                              interpolation=main.cv2.INTER_AREA)
    else:
        img = img.copy()
    if reperes is not None:
        h, w = img.shape[:2]
        pts = [(int(p.x * w), int(p.y * h)) for p in reperes]
        ep = max(2, round(w / 320.0))
        for a, b in main.mp.solutions.hands.HAND_CONNECTIONS:
            main.cv2.line(img, pts[a], pts[b], (0, 220, 0), ep)
        for p in pts:
            main.cv2.circle(img, p, ep + 1, (0, 0, 230), -1)
        main.cv2.circle(img, pts[9], 3 * ep, (255, 255, 255), ep)  # point pilote
    return img


def _poser_infos(cv2, img, infos):
    """Quelques lignes de texte en haut a gauche, sur un bandeau sombre.

    Le bandeau n'est pas une coquetterie : du texte clair pose directement
    sur un retour camera devient illisible des que la main passe dessous.
    """
    if not infos:
        return
    lignes = ["%s : %s" % (k, v) for k, v in infos.items()]
    ech = max(0.45, img.shape[1] / 1280.0)
    h = int(26 * ech)
    bandeau = img[0:h * len(lignes) + h // 2, 0:img.shape[1]]
    cv2.addWeighted(bandeau, 0.35, bandeau * 0, 0.65, 0, bandeau)
    for i, t in enumerate(lignes):
        cv2.putText(img, t, (int(10 * ech), int(h * (i + 0.8))),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55 * ech, (255, 255, 255),
                    max(1, int(ech)), cv2.LINE_AA)


def _dessiner(main, img, reperes):
    """Squelette sur une copie de l'image, puis encodage JPEG.

    Rend (jpeg, image dessinee). L'image et les reperes sont passes en
    argument plutot que lus sur `main` : le fil de vue travaille sur ceux
    d'une image donnee pendant que la boucle avance sur la suivante, et
    `lire` remplace ces objets au lieu de les modifier sur place, donc en
    tenir une reference suffit.
    """
    # Reduite avant d'etre dessinee et encodee. Le panneau fait 330 px de
    # large : envoyer du 640x480 coute un encodage plus lourd ici, et surtout
    # un decodage plus lourd dans le navigateur, qui se paie en image de rendu
    # volee au bras - la saccade se voyait synchronisee avec le retour camera.
    img = _annoter(main, img, reperes, int(REGLAGES["vue_largeur"]))
    if img is None:
        return None, None
    ok, buf = main.cv2.imencode(".jpg", img,
                                [main.cv2.IMWRITE_JPEG_QUALITY, 65])
    return (buf.tobytes() if ok else None), img


def _vue_annotee(main):
    """Image camera annotee, encodee en JPEG. Chemin non critique."""
    return _dessiner(main, main.image, main.reperes)[0]


def _taille_ecran(defaut=(1920, 1080)):
    """Definition de l'ecran X, demandee a xrandr.

    La toile est composee a cette taille : en plein ecran la fenetre fait
    celle de l'ecran, et composer plus petit laisse une bordure blanche
    autour d'une image minuscule.

    Deux sources ont ete essayees avant celle-ci, et aucune ne convient.

    /sys/class/graphics/fb0/virtual_size annonce 1920x1080 alors que
    l'ecran est tourne et que X est en 1080x1920 : le framebuffer ignore la
    rotation.

    cv2.getWindowImageRect rend le rectangle de L'IMAGE AFFICHEE et non
    celui de la fenetre. S'en servir pour choisir la taille de l'image est
    circulaire : la toile se redonnait sa propre taille et restait verrouillee
    sur celle du depart, minuscule, au milieu d'une fenetre plein ecran
    blanche.

    xrandr, lui, repond ce que X affiche vraiment, rotation comprise. La
    taille est lue une fois au demarrage : tourner l'ecran en cours de route
    demande donc de relancer le programme.
    """
    try:
        r = subprocess.run(["xrandr"], capture_output=True, text=True,
                           timeout=5, env=dict(os.environ))
        m = re.search(r"current\s+(\d+)\s*x\s*(\d+)", r.stdout)
        if m:
            w, h = int(m.group(1)), int(m.group(2))
            if w > 16 and h > 16:
                return w, h
    except Exception:
        pass
    try:
        with open("/sys/class/graphics/fb0/virtual_size", encoding="utf-8") as f:
            w, h = (int(v) for v in f.read().strip().split(","))
            if w > 0 and h > 0:
                return w, h
    except Exception:
        pass
    return defaut


def affichage_possible(bavard=True):
    """Peut-on ouvrir une fenetre ? Verifie dans un SOUS-PROCESSUS.

    Ce detour n'est pas de la prudence gratuite. Quand l'affichage echoue,
    OpenCV passe par Qt, et Qt ne leve pas d'exception : il ecrit son motif
    sur la sortie d'erreur puis appelle abort(). Teste en direct, un echec
    tuerait donc tout le programme de pilotage - lance par SSH sans serveur
    graphique joignable, le bras s'arreterait net parce qu'on a voulu lui
    montrer une image. Dans un sous-processus, l'echec coute un code de
    retour et rien d'autre.

    DISPLAY est pose avant l'essai : lance depuis une session SSH il est
    vide alors que le serveur X tourne, et c'est exactement le cas mesure
    sur la carte - refuse avec l'environnement tel quel, accepte avec
    DISPLAY=:0.
    """
    if not os.environ.get("DISPLAY"):
        os.environ["DISPLAY"] = ":0"
    r = subprocess.run(
        [sys.executable, "-c",
         "import cv2; cv2.namedWindow('essai', cv2.WINDOW_NORMAL);"
         " cv2.destroyWindow('essai')"],
        capture_output=True, text=True, env=dict(os.environ))
    if r.returncode == 0:
        return True
    if bavard:
        motif = [l.strip() for l in (r.stderr or "").splitlines() if l.strip()]
        print("  affichage HDMI indisponible : %s"
              % (motif[-1] if motif else "code %d" % r.returncode))
    return False


class Ecran(threading.Thread):
    """Retour camera sur la sortie HDMI, dans un fil a lui.

    Pourquoi un fil dedie. OpenCV passe par Qt, et Qt veut qu'une fenetre
    soit creee et servie par UN SEUL fil. Or l'affichage est alimente de
    deux endroits : la boucle principale pendant la calibration, qui a lieu
    avant que le fil de vue n'existe, puis le fil de vue ensuite. Si chacun
    appelait imshow a son tour, la fenetre changerait de proprietaire en
    cours de route. Ici les deux ne font que DEPOSER une image, et seul ce
    fil-ci appelle imshow et waitKey.

    Il ne garde que la derniere image. Si l'affichage prend du retard, c'est
    l'image perimee qu'on laisse tomber et non la fraiche - la lecon du fil
    de capture, ou la file V4L2 servait systematiquement du perime.
    """

    def __init__(self, main, titre="bras robot", plein_ecran=True,
                 geometrie=None, echelle=1.0):
        super().__init__(daemon=True)
        self.main = main
        self.titre = titre
        # Une geometrie explicite exclut le plein ecran : elle sert quand le
        # simulateur occupe l'autre moitie de la dalle.
        self.geometrie = geometrie
        self.plein_ecran = plein_ecran and not geometrie
        # affichage_possible() a deja pose DISPLAY ; xrandr en a besoin aussi
        base = ((geometrie[2], geometrie[3]) if geometrie
                else _taille_ecran())
        # Composer plus petit et laisser Qt agrandir : une composition
        # coute 41 a 75 ms sur cette carte, dominee par l'effacement, le
        # redimensionnement et le blit d'une image 1080x1920 -- pas par le
        # calcul. Les trois varient comme la surface, donc une demi-echelle
        # les divise par quatre. Le retour etant alimente par la boucle de
        # detection, ces millisecondes sont prises sur le pilotage.
        e = max(0.25, min(1.0, float(echelle)))
        self.echelle = e
        self.taille = (max(320, int(base[0] * e)), max(240, int(base[1] * e)))
        # Taille a laquelle l'image est renvoyee a Qt, quand on compose plus
        # petit. None en pleine taille : rien a agrandir.
        self.affichage = base if e < 0.999 else None
        self.travail = None
        self.verrou = threading.Lock()
        self.arret = False
        self.ouverte = False
        self.ms = 0.0
        self.ms_compo = 0.0      # composition de la toile
        self.ms_affi = 0.0       # imshow + waitKey
        self.abandons = 0
        self.toile = None
        self.t_donnees = 0.0
        self.cles_donnees = None

    def poser(self, img, infos=None):
        if img is None:
            return
        with self.verrou:
            if self.travail is not None:
                self.abandons += 1
            self.travail = (img, infos or {})

    def run(self):
        cv2 = self.main.cv2
        while not self.arret:
            with self.verrou:
                travail, self.travail = self.travail, None
            if travail is None:
                time.sleep(0.004)
                continue
            img, infos = travail
            t0 = time.time()
            try:
                if not self.ouverte:
                    cv2.namedWindow(self.titre, cv2.WINDOW_NORMAL)
                    if self.plein_ecran:
                        cv2.setWindowProperty(self.titre,
                                              cv2.WND_PROP_FULLSCREEN,
                                              cv2.WINDOW_FULLSCREEN)
                        cv2.waitKey(1)      # laisse le gestionnaire agir
                    elif self.geometrie:
                        x, y, l, h = self.geometrie
                        cv2.resizeWindow(self.titre, l, h)
                        cv2.moveWindow(self.titre, x, y)
                        cv2.waitKey(1)
                    self.ouverte = True
                # Les deux moities sont chronometrees a part : elles ne se
                # corrigent pas avec les memes leviers. La composition se
                # reduit en composant plus petit ou en tracant moins ;
                # imshow, lui, depend de la taille envoyee a Qt et de rien
                # d'autre. Un chiffre global ne dirait pas lequel attaquer.
                t1 = time.time()
                toile = self._composer(img, infos)
                if self.affichage:
                    # Qt n'etire pas l'image a la taille de la fenetre : une
                    # composition reduite resterait minuscule au milieu de
                    # l'ecran. On l'agrandit donc soi-meme, et le cout tombe
                    # du cote de l'affichage, ou il appartient.
                    toile = cv2.resize(toile, self.affichage,
                                       interpolation=cv2.INTER_LINEAR)
                t2 = time.time()
                cv2.imshow(self.titre, toile)
                cv2.waitKey(1)                 # sans quoi rien ne se rafraichit
                self.ms_compo = 1000.0 * (t2 - t1)
                self.ms_affi = 1000.0 * (time.time() - t2)
            except Exception as e:
                print("  ecran : %s" % e)      # l'ecran ne doit rien casser
                self.arret = True
            self.ms = 1000.0 * (time.time() - t0)
        # La fenetre est detruite par le fil QUI L'A CREEE. Le faire depuis
        # le fil appelant ramenerait le probleme d'affinite que cette classe
        # existe pour eviter.
        try:
            if self.ouverte:
                cv2.destroyWindow(self.titre)
                cv2.waitKey(1)
        except Exception:
            pass

    def _composer(self, img, infos):
        """Une toile plein ecran : la camera en haut, les donnees en bas.

        Plutot qu'un bandeau pose SUR l'image. Sur un ecran de
        demonstration le texte doit se lire de loin, et un bandeau assez
        gros pour cela mange justement la partie de l'image ou la main se
        trouve. Separer les deux rend les deux lisibles.

        La camera est ajustee a la demi-hauteur et centree : elle est en 4/3
        et l'ecran en 16/9, donc l'ajuster en largeur la ferait deborder bien
        au-dela de la moitie haute. Les cotes restent noirs, et c'est le prix
        de ne pas rogner l'image.
        """
        cv2 = self.main.cv2
        import numpy as np
        e = max(0.2, min(1.0, float(REGLAGES["echelle_ecran"])))
        W, H = (int(self.taille[0] * e), int(self.taille[1] * e))
        haut = H // 2
        # Toile reutilisee d'une image a l'autre. En allouer une neuve
        # revient a effacer six megaoctets par image pour rien : les bandes
        # noires des cotes ne changent jamais, et la zone camera est
        # entierement reecrite. Seule la moitie basse a besoin d'etre
        # effacee. Mesure : 12,2 ms contre 9,2 sur la carte.
        toile = self.toile
        neuve = toile is None or toile.shape[0] != H or toile.shape[1] != W
        if neuve:
            toile = self.toile = np.zeros((H, W, 3), np.uint8)

        h0, w0 = img.shape[:2]
        e = min(W / float(w0), haut / float(h0))
        w, h = max(1, int(w0 * e)), max(1, int(h0 * e))
        x0, y0 = (W - w) // 2, (haut - h) // 2
        toile[y0:y0 + h, x0:x0 + w] = cv2.resize(
            img, (w, h), interpolation=cv2.INTER_LINEAR)
        # Le panneau n'est refait qu'a sa propre cadence. Un changement de
        # cles le refait aussi sans attendre : la calibration remplace ses
        # consignes, et une consigne en retard d'un tiers de seconde serait
        # une consigne fausse.
        cles = tuple(infos.keys())
        maintenant = time.time()
        if not (neuve or cles != self.cles_donnees
                or maintenant - self.t_donnees
                >= REGLAGES["periode_donnees_s"]):
            return toile
        self.t_donnees, self.cles_donnees = maintenant, cles
        toile[haut:] = 0
        cv2.line(toile, (0, haut), (W, haut), (70, 70, 70), 2)

        items = list(infos.items())
        if not items:
            return toile
        ech = W / 1920.0
        # Le nombre de colonnes suit la LARGEUR, et non le nombre de
        # valeurs. L'ecran est en portrait : trois colonnes y feraient
        # 360 px chacune, et "paume ouverte face camera" s'y reduirait a
        # presque rien. On vise des colonnes d'environ 480 px - deux en
        # portrait, quatre en paysage - et on n'en fait jamais plus qu'il
        # n'y a de valeurs.
        cols = max(1, min(len(items), int(W // 480)))
        lignes = (len(items) + cols - 1) // cols
        larg = W // cols
        # hauteur de cellule deduite de la place disponible, pour que le
        # texte grossisse quand il y a peu de valeurs a montrer
        dispo = H - haut
        cell = min(260, (dispo - int(80 * ech)) // max(1, lignes))
        # bloc centre verticalement : avec peu de valeurs - la calibration
        # n'en montre que quatre - tout se tasserait sinon en haut du cadre
        y0t = haut + (dispo - cell * lignes) // 2
        police = cv2.FONT_HERSHEY_SIMPLEX
        utile = larg - int(56 * ech)
        for i, (k, v) in enumerate(items):
            cx = (i // lignes) * larg + int(28 * ech)
            cy = y0t + (i % lignes) * cell
            cv2.putText(toile, str(k), (cx, cy + int(cell * 0.30)),
                        police, 0.0068 * cell, (150, 150, 150),
                        max(1, int(0.016 * cell)), cv2.LINE_AA)
            # La consigne de calibration est une phrase, pas un nombre :
            # a taille fixe elle deborde sur la colonne voisine. On reduit
            # jusqu'a ce qu'elle tienne dans la sienne.
            # L'echelle suit la HAUTEUR DE CELLULE et non la largeur de
            # l'ecran. Echelonne sur la largeur, le texte retrecissait en
            # portrait alors que l'ecran garde la meme taille physique : il
            # y a moins de colonnes, donc plus de place par valeur, et le
            # texte devrait grossir et non maigrir. La largeur de colonne
            # reste une borne, appliquee juste apres.
            txt, e_v = str(v), 0.0136 * cell
            (tw, _), _ = cv2.getTextSize(txt, police, e_v, 2)
            rangs = [txt]
            if tw > utile > 0:
                mots = txt.split()
                # Couper en deux plutot que reduire, quand la hauteur le
                # permet. La consigne de calibration est la ligne la plus
                # importante de cet ecran, et reduite pour tenir dans sa
                # colonne elle devenait plus petite que le compte a rebours
                # d'a cote. On ne coupe qu'au-dessus de 180 px de cellule :
                # en dessous, deux rangs mordraient sur la valeur suivante.
                coupe = None
                if len(mots) > 1 and cell >= 180:
                    for k in range(1, len(mots)):
                        a1, a2 = " ".join(mots[:k]), " ".join(mots[k:])
                        m = max(cv2.getTextSize(a1, police, e_v, 2)[0][0],
                                cv2.getTextSize(a2, police, e_v, 2)[0][0])
                        if coupe is None or m < coupe[0]:
                            coupe = (m, [a1, a2])
                # On compare les tailles OBTENUES, au lieu d'exiger que les
                # deux rangs tiennent a taille pleine - ce qui n'arrive
                # jamais pour une phrase, et faisait retomber chaque fois
                # sur la reduction. Deux rangs ne valent que s'ils laissent
                # un texte nettement plus grand, et jamais plus grand que la
                # taille nominale.
                e1 = e_v * utile / float(tw)
                e2 = (min(e_v, e_v * utile / float(coupe[0]))
                      if coupe else 0.0)
                if coupe is not None and e2 >= 1.3 * e1:
                    rangs, e_v = coupe[1], e2 * 0.92
                else:
                    e_v = e1
            ep = max(2, int(2.1 * e_v))
            if len(rangs) == 1:
                cv2.putText(toile, rangs[0], (cx, cy + int(cell * 0.82)),
                            police, e_v, (255, 255, 255), ep, cv2.LINE_AA)
            else:
                for j, rg in enumerate(rangs):
                    cv2.putText(toile, rg,
                                (cx, cy + int(cell * (0.64 + 0.26 * j))),
                                police, e_v, (255, 255, 255), ep, cv2.LINE_AA)
        return toile

    def fermer(self):
        self.arret = True
        self.join(timeout=1.5)


class FilVue(threading.Thread):
    """Annote, encode et publie l'image hors du chemin critique.

    Copier une image 640x480 puis l'encoder en JPEG coute une trentaine de
    millisecondes sur ce processeur, et c'etait paye une image sur deux en
    pleine boucle de pilotage - 38 ms de "reste" mesures sur 130 ms de tour.

    Un seul travail est garde en attente : si la boucle en propose un
    nouveau avant la fin du precedent, l'ancien est abandonne. Mieux vaut un
    retour camera qui saute une image qu'une commande de bras qui retarde.
    """

    def __init__(self, visu, main, verifier=None, ecran=None):
        super().__init__(daemon=True)
        self.visu, self.main = visu, main
        self.verrou = threading.Lock()
        self.travail = None
        self.arret = False
        self.abandons = 0
        self.ms = 0.0
        # Surveillance des collisions sur la pose REELLEMENT envoyee.
        #
        # Le resolveur verifie la pose cible, et un balayage de 210 trajets
        # tires au hasard plus 60 replis n'a trouve aucune collision sur le
        # chemin. Pourtant une interpenetration a ete vue a l'ecran. Plutot
        # que de continuer a supposer, on controle ce qui part vraiment.
        #
        # Le controle coute une dizaine de millisecondes : beaucoup trop pour
        # la boucle de pilotage, rien du tout ici, ou il est deja paye par
        # l'encodage. On n'echantillonne qu'une pose sur deux ou trois, ce
        # qui suffit largement pour attraper une faute qui dure une seconde.
        self.verifier = verifier
        self.ecran = ecran

    def poser(self, image, reperes, mesures, fichier=None, pose=None,
              ouverture=0.0, cible=None):
        with self.verrou:
            if self.travail is not None:
                self.abandons += 1
            self.travail = (image, reperes, mesures, fichier, pose, ouverture,
                            cible)

    def run(self):
        while not self.arret:
            with self.verrou:
                travail, self.travail = self.travail, None
            if travail is None:
                time.sleep(0.004)
                continue
            t0 = time.time()
            img, reperes, mesures, fichier, pose, ouv, cible = travail
            try:
                # L'ecran veut l'image en pleine definition, le navigateur un
                # JPEG reduit : deux annotations, et non une reduite qu'on
                # agrandirait pour l'ecran.
                if self.ecran is not None:
                    self.ecran.poser(_annoter(self.main, img, reperes), mesures)
                dessin = None
                if self.visu is not None:
                    jpeg, dessin = _dessiner(self.main, img, reperes)
                    if jpeg is not None:
                        self.visu.publier_image(jpeg, mesures)
                if fichier:
                    if dessin is None:
                        dessin = _annoter(self.main, img, reperes,
                                          int(REGLAGES["vue_largeur"]))
                    if dessin is not None:
                        self.main.cv2.imwrite(fichier, dessin)
            except Exception as e:                 # la vue ne doit rien casser
                print("  fil de vue : %s" % e)
            self.ms = 1000.0 * (time.time() - t0)

    def fermer(self):
        self.arret = True
        self.join(timeout=1.0)


class Boite:
    """Enregistreur de vol : les dernieres images, vidées sur incident.

    Cinq hypotheses ont echoue sur les collisions `mors_a / table` parce
    que le journal ne gardait que la pose fautive, sans son passe. Or la
    faute se construit : la consigne traverse la zone morte, la rampe
    puis la moyenne glissante, et chacun de ces etages retarde un axe
    autrement. On garde donc les quatre poses de chaque image, et on les
    ecrit quand le controle se plaint - l'etage qui creuse se lit alors
    directement dans la colonne des hauteurs.
    """

    def __init__(self, profondeur: int = 24):
        self.profondeur = profondeur
        self.images = []

    def noter(self, t, dt, vise, envoyes, sortie, cible):
        self.images.append((t, dt, list(cible), list(vise),
                            list(envoyes), list(sortie)))
        del self.images[:-self.profondeur]

    def instantane(self):
        return list(self.images)

    def ecrire(self, filtre, ouverture):
        """Ecrit les dernieres images dans le journal, avec la hauteur de la
        pince a chaque etage de la chaine : l'etage qui creuse se lit dans
        la colonne ou la hauteur quitte celle de la cible."""
        images = self.images[-16:]
        if not images:
            return
        lignes = ["%s  aucune pose sure trouvee\n"
                  "     dt     z cible  z zone morte  z rampe  z sortie   heurt\n"
                  % time.strftime("%H:%M:%S")]
        for _, dt, cible, vise, envoyes, sortie in images:
            z = []
            for p in (cible, vise, envoyes, sortie):
                try:
                    z.append("%8.1f" % self.bras.fk(p)["z"])
                except Exception:
                    z.append("       -")
            try:
                h = filtre(list(sortie), ouverture) or ""
            except Exception:
                h = ""
            lignes.append("   %5.0f ms %s %s %s %s   %s\n"
                          % (dt * 1000.0, z[0], z[1], z[2], z[3], h))
        try:
            with open(os.path.expanduser("~/bras_collisions.log"), "a",
                      encoding="utf-8") as f:
                f.write("".join(lignes))
        except Exception:
            pass


def _rampe(cible, courant, vitesse, dt, vmax, amax, bornes=None):
    """Rampe trapezoidale, la meme que celle du STM32.

    Copie de la loi du sketch (bridgetest/sketch/sketch.ino), pour que le
    simulateur montre ce que le bras fera et non ce qu'il ferait sans
    inertie. Sans elle, le simulateur affichait un bras passant de l'arret a
    sa vitesse de pointe en une image.

    La vitesse est en degres PAR SECONDE, et non par image. Par image, elle
    change de sens des que l'intervalle change : apres un trou de detection
    l'intervalle triple, la vitesse memorisee devient enorme rapportee au
    nouveau pas, et la limite d'acceleration l'empeche de redescendre assez
    vite - l'axe part en roue libre. Mesure avant correction : jusqu'a 160
    degres de depassement des butees quand des trous surviennent, contre 4
    en marche reguliere. Le bras se repliait alors a travers le boitier.

    Les butees sont appliquees en dernier, avec remise a zero de la vitesse
    de l'axe concerne : sans elle, l'axe resterait colle a la butee en
    poussant dessus.

    La vitesse est bornee deux fois : par le plafond de l'axe, et par ce qui
    permet encore de s'arreter sur la cible. La forme continue sqrt(2.a.d)
    depasse en pas discret - 1,2 degre sur un mouvement d'epaule de 90 - d'ou
    les termes en a/2, qui corrigent le demi-pas parcouru pendant la periode.
    """
    sortie, v_sortie = [], []
    for i, (c, x, v, vm, am) in enumerate(zip(cible, courant, vitesse,
                                              vmax, amax)):
        e = c - x
        vise = _borne(e / dt, -vm, vm)          # vitesse pour tout rattraper
        if am > 0.0:
            dv = am * dt                        # variation possible en un pas
            frein = math.sqrt(2.0 * am * abs(e) + 0.25 * dv * dv) - 0.5 * dv
            vise = _borne(vise, -frein, frein)
            v = v + _borne(vise - v, -dv, dv)
            if v * e > 0.0 and abs(v * dt) > abs(e):
                v = e / dt                      # ne jamais franchir la cible
        else:
            v = vise
        x += v * dt
        if bornes is not None:                  # butees materielles
            lo, hi = bornes[i]
            if x < lo:
                x, v = lo, 0.0
            elif x > hi:
                x, v = hi, 0.0
        sortie.append(x)
        v_sortie.append(v)
    return sortie, v_sortie


def _limiter(cible: Sequence[float], courant: Optional[Sequence[float]],
             vmax: float, zone_morte: float = 0.0, rattrapage: float = 0.0):
    """Limite la vitesse, et ignore les ecarts sous la zone morte.

    Sans zone morte, chaque axe corrige en permanence un dixieme de degre :
    un servo y repond par un fremissement audible et visible, pour un
    deplacement que personne ne voit.

    La zone morte est DOUCE : au-dessus du seuil on retranche le seuil, au
    lieu de rattraper tout l'ecart d'un coup. La version dure gelait l'axe
    jusqu'a ce que l'ecart atteigne le seuil, puis sautait le seuil entier -
    du gel suivi d'un bond, c'est-a-dire exactement une saccade. Mesure sur
    une consigne derivant a 8 deg/s avec un seuil de 1,5 : 4,3 poses par
    seconde et jusqu'a 400 ms de gel pour la version dure, 14,2 poses par
    seconde et 229 ms pour la douce, avec un pas maximal presque deux fois
    plus petit. Le navigateur, lui, ne recevait que 1,4 pose par seconde.

    Le rejet du bruit est le meme dans les deux cas : sous le seuil, rien ne
    bouge. La douce y ajoute la continuite - juste au-dessus du seuil, le pas
    est infime au lieu de valoir le seuil entier. C'est la meme convention que
    l'Ancre, qui etait deja douce : les deux cohabitaient, et seule celle-ci
    sautait.
    """
    if courant is None:
        return list(cible)
    sortie = []
    for t, c in zip(cible, courant):
        d = t - c
        if abs(d) < zone_morte:
            # Rattrapage : on comble lentement l'ecart au lieu de ne rien
            # faire. Sans lui, un geste lent fait moins que le seuil par
            # image, l'axe reste donc fige jusqu'a ce que l'ecart l'atteigne,
            # puis avance d'un bloc. Mesure dans le navigateur : 12 poses
            # differentes par seconde pour 20,6 publiees, soit un tour sur
            # deux fige - une saccade de 100 ms a vitesse lente. Le bruit de
            # detection, lui, est de moyenne nulle : il se compense et ne
            # produit pas de derive.
            sortie.append(c + rattrapage * d)
        else:
            sortie.append(c + _borne(d - math.copysign(zone_morte, d),
                                     -vmax, vmax))
    return sortie


ORIENTATIONS = [("aucune", None), ("verticale", 0),
                ("horizontale", 1), ("180 degres", -1)]


def diagnostic(main: "Main", port: int) -> int:
    """Teste les quatre orientations, puis sert la vue annotee au navigateur.

    Sans voir l'image, regler l'eclairage, le cadrage ou l'orientation revient
    a tatonner. Cette page montre exactement ce que MediaPipe recoit.
    """
    import json
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    arret_urgence = [False]
    prochain_arret = [0.0]

    def surveiller_arret():
        """Bouton d'urgence : etat publie a la page, reamorcage sur demande.

        Sans cela le programme continuerait d'envoyer des poses dans le
        vide apres un appui, sans que rien ne le signale, et il faudrait
        passer par test_servo.py pour reamorcer.
        """
        if not moteurs or time.time() < prochain_arret[0]:
            return arret_urgence[0]
        prochain_arret[0] = time.time() + 0.5
        try:
            neuf = moteurs.en_arret()
        except Exception:
            return arret_urgence[0]
        if neuf != arret_urgence[0]:
            arret_urgence[0] = neuf
            visu.signaler_arret(neuf)
            print("ARRET D'URGENCE" if neuf else "rearme")
        if visu.rearmement_demande():
            # Plusieurs essais : 100 ms de relachement stable sont exiges,
            # donc le premier appel peut echouer bouton relache.
            for _ in range(8):
                if moteurs.rearmer():
                    print("rearme depuis la page")
                    moteurs.vitesse(args.vitesse)
                    arret_urgence[0] = False
                    visu.signaler_arret(False)
                    prochain_arret[0] = time.time() + 0.5
                    break
                time.sleep(0.25)
            else:
                print("rearmement refuse : le bouton est-il enfonce ?")
        return arret_urgence[0]

    regler_exposition(main)

    voulu = main.flip   # la boucle va l'ecraser : on le garde
    print("\ntest des quatre orientations, 20 images chacune")
    scores = []
    for nom, f in ORIENTATIONS:
        main.flip = f
        vus = 0
        for _ in range(20):
            if main.lire():
                vus += 1
        scores.append((vus, nom, f))
        print(f"   {nom:12s} : main vue {vus:2d}/20")
    scores.sort(reverse=True)
    garde = [x for x in scores if x[2] == voulu]
    meilleur = garde[0] if garde else scores[0]
    main.flip = meilleur[2]
    print(f"\norientation utilisee : {meilleur[1]} ({meilleur[0]}/20)")
    print("   fixee par REGLAGES['flip'] ; les quatre se valent souvent pour la")
    print("   detection, mais elles changent le sens des commandes. --flip pour essayer.")
    if meilleur[0] < 8:
        print("   detection faible dans TOUTES les orientations : regarde l'image,")
        print("   le probleme est l'eclairage, la nettete ou le cadrage.")

    etat = {"jpeg": None, "mesures": {}, "verrou": threading.Lock()}

    PAGE = b"""<!doctype html><meta charset=utf-8>
<title>vue camera</title>
<style>body{margin:0;background:#14181a;color:#e7ecee;
font:14px ui-monospace,Menlo,monospace;display:flex;flex-direction:column;
align-items:center;gap:12px;padding:16px}
img{max-width:100%;border:1px solid #333c41;border-radius:4px}
table{border-collapse:collapse}td{padding:3px 14px;border-bottom:1px solid #262c30}
td:last-child{text-align:right;color:#4fcfc6}</style>
<h2 style="margin:0;font-weight:600">ce que voit MediaPipe</h2>
<img id=v><table id=m></table>
<script>
function t(){document.getElementById('v').src='image.jpg?'+Date.now();
fetch('mesures').then(r=>r.json()).then(d=>{
document.getElementById('m').innerHTML=Object.entries(d)
.map(([k,v])=>'<tr><td>'+k+'</td><td>'+v+'</td></tr>').join('')});}
setInterval(t,200);t();
</script>"""

    class H(BaseHTTPRequestHandler):
        def _envoyer(self, corps, mime):
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(corps)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(corps)

        def do_GET(self):
            chemin = self.path.split("?")[0]
            if chemin in ("/", "/index.html"):
                self._envoyer(PAGE, "text/html; charset=utf-8")
            elif chemin == "/image.jpg":
                with etat["verrou"]:
                    j = etat["jpeg"]
                self._envoyer(j or b"", "image/jpeg")
            elif chemin == "/mesures":
                with etat["verrou"]:
                    d = dict(etat["mesures"])
                self._envoyer(json.dumps(d).encode(), "application/json")
            else:
                self.send_error(404)

        def log_message(self, *a):
            pass

    srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    import socket
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sk.connect(("10.255.255.255", 1)); ip = sk.getsockname()[0]
    except Exception:
        ip = "127.0.0.1"
    finally:
        sk.close()
    print(f"\nvue camera : http://{ip}:{port}/   (Ctrl+C pour arreter)\n")

    vus = tot = 0
    tmin = tmax = None
    try:
        while True:
            m = main.lire()
            tot += 1
            if m:
                vus += 1
                tmin = m["taille"] if tmin is None else min(tmin, m["taille"])
                tmax = m["taille"] if tmax is None else max(tmax, m["taille"])
            if main.image is not None:
                img = main.image.copy()
                if main.reperes is not None:
                    h, w = img.shape[:2]
                    pts = [(int(p.x * w), int(p.y * h)) for p in main.reperes]
                    for a, b in main.mp.solutions.hands.HAND_CONNECTIONS:
                        main.cv2.line(img, pts[a], pts[b], (0, 255, 0), 2)
                    for p in pts:
                        main.cv2.circle(img, p, 4, (0, 0, 255), -1)
                ok, buf = main.cv2.imencode(".jpg", img,
                                            [main.cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    with etat["verrou"]:
                        etat["jpeg"] = buf.tobytes()
            d = {"orientation": meilleur[1],
                 "main detectee": f"{100*vus/max(tot,1):.0f} %"}
            if main.image is not None:
                d["luminosite"] = f"{main.image.mean():.0f} / 255"
            if m:
                d["x"] = f"{m['x']:.3f}"
                d["y"] = f"{m['y']:.3f}"
                d["taille"] = f"{m['taille']:.1f} px"
                # `lire` rend desormais `pince`, deja normalisee par la taille
                d["pince"] = f"{m['pince']:.2f}"
                d["distance"] = f"{1000*m['distance']:.0f} mm" if m.get(
                    "distance") else "non mesuree"
            if tmin is not None:
                d["taille vue"] = f"{tmin:.0f} a {tmax:.0f} px"
                d["amplitude"] = f"x{tmax/max(tmin,1e-6):.2f}"
            with etat["verrou"]:
                etat["mesures"] = d
    except KeyboardInterrupt:
        print("\narret")
        srv.shutdown()
    finally:
        main.fermer()
    return 0


def principal(args) -> int:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    r = dict(REGLAGES)
    main = Main(device=args.device, flip=REGLAGES["flip"],
                filee=not args.capture_directe, focus=args.focus)

    if args.mesure:
        return diagnostic(main, args.port)

    from bras_ik import Bras
    try:
        from bras_collision import Collisions
        collisions = Collisions()
        filtre = collisions.verifier
        # La boucle controle la pose qu'elle envoie avec un controle
        # restreint au plateau et au boitier : c'est tout ce que le lissage
        # peut faire apparaitre, et il coute onze fois moins. Deux objets
        # distincts, pour que son cache ne defasse pas celui du resolveur.
        filtre_sol = Collisions().verifier_sol
    except Exception as e:
        print(f"bras_collision indisponible ({e}) : trajectoires non verifiees")
        filtre = filtre_sol = None

    b = Bras()
    resoudre = Resolveur(b, filtre, r["tolerance_pince"])

    # L'ecran HDMI est le retour par defaut ; le simulateur et son serveur
    # ne sont plus servis que sur demande. La faisabilite de l'affichage est
    # eprouvee dans un sous-processus - voir affichage_possible() - parce
    # qu'un echec de Qt tuerait le programme au lieu de le priver d'image.
    ecran = None
    geometrie = None
    if args.geometrie:
        m = re.match(r"^(\d+)x(\d+)\+(\d+)\+(\d+)$", args.geometrie.strip())
        if not m:
            print("--geometrie attend LxH+X+Y, par exemple 1080x960+0+0")
            return 2
        l, h, x, y = (int(v) for v in m.groups())
        geometrie = (x, y, l, h)

    if not args.sans_ecran and affichage_possible():
        ecran = Ecran(main, plein_ecran=not args.fenetre, geometrie=geometrie,
                      echelle=args.echelle_ecran)
        if ecran.echelle < 0.999:
            print("Retour HDMI compose en %dx%d puis agrandi (echelle %.2f)"
                  % (ecran.taille[0], ecran.taille[1], ecran.echelle))
        ecran.start()
        # La calibration peut lever SystemExit - "main non detectee" - bien
        # avant le `finally` qui ferme tout. Le fil d'ecran tournait alors
        # pendant la destruction de l'interpreteur, et le programme se
        # terminait sur "FATAL: exception not rethrown / Aborted" au lieu de
        # son message. atexit couvre CHAQUE sortie, y compris celle-la.
        atexit.register(ecran.fermer)
        print("retour camera sur HDMI")
    elif args.sans_ecran:
        print("retour HDMI desactive (--sans-ecran)")

    visu = None
    if args.serveur:
        from bras_viewer import Visualiseur
        visu = Visualiseur(port=args.port)
        visu.demarrer()
    if ecran is None and visu is None:
        print("aucun retour visuel : ni HDMI, ni serveur (--serveur)")

    moteurs = None
    if args.servos:
        from bras_servo import BrasServo
        moteurs = BrasServo()
        print("servos :", moteurs.ping())
        # Meme bridage que le pilotage aux curseurs : la rampe du MCU est
        # le seul frein commun aux deux modes, et on ne veut pas d'un
        # premier geste a pleine vitesse.
        # Le firmware garde son etat d'un lancement a l'autre : un arret
        # non leve laisserait le bras inerte, bandeau rouge a l'appui,
        # sans que le bouton soit enfonce.
        if moteurs.en_arret():
            print("firmware en ARRET au demarrage, rearmement...")
            for _ in range(8):
                if moteurs.rearmer():
                    print("  rearme.")
                    break
                time.sleep(0.25)
            else:
                print("REARMEMENT REFUSE : bouton enfonce, ou D7 coupe ?")
                return 1
        print("vitesse bridee a %.0f %%"
              % (100 * moteurs.vitesse(args.vitesse)))
    else:
        print("servos non pilotes (ajouter --servos)")

    arret_urgence = [False]
    prochain_arret = [0.0]

    def surveiller_arret():
        """Bouton d'urgence : etat publie a la page, reamorcage sur demande.

        Sans cela le programme continuerait d'envoyer des poses dans le
        vide apres un appui, sans que rien ne le signale, et il faudrait
        passer par test_servo.py pour reamorcer.
        """
        if not moteurs or time.time() < prochain_arret[0]:
            return arret_urgence[0]
        prochain_arret[0] = time.time() + 0.5
        try:
            neuf = moteurs.en_arret()
        except Exception:
            return arret_urgence[0]
        if neuf != arret_urgence[0]:
            arret_urgence[0] = neuf
            visu.signaler_arret(neuf)
            print("ARRET D'URGENCE" if neuf else "rearme")
        if visu.rearmement_demande():
            # Plusieurs essais : 100 ms de relachement stable sont exiges,
            # donc le premier appel peut echouer bouton relache.
            for _ in range(8):
                if moteurs.rearmer():
                    print("rearme depuis la page")
                    moteurs.vitesse(args.vitesse)
                    arret_urgence[0] = False
                    visu.signaler_arret(False)
                    prochain_arret[0] = time.time() + 0.5
                    break
                time.sleep(0.25)
            else:
                print("rearmement refuse : le bouton est-il enfonce ?")
        return arret_urgence[0]

    regler_exposition(main)
    cal = calibrer(main, visu, ecran=ecran)

    print()
    # Relevee au-dela des bornes courantes : les molettes font varier r_min et
    # r_max en cours de route, et une table calee sur les valeurs de depart
    # figerait la course verticale des qu'on les deplace.
    table = table_hauteur(lambda R, z: resoudre(b.base[0] - R, b.base[1], z),
                          min(r["r_min"], 80.0), max(r["r_max"], 340.0),
                          plancher=b.sol_z)

    def lisseur(seuil):
        return Lisseur(seuil, r["ancre_rattrapage"],
                       r["ancre_coupure"], r["ancre_beta"])

    if main.objectif is not None:
        print("objectif : modele %s, erreur %.2f px, redressement %s"
              % (main.objectif["modele"], main.objectif["erreur"],
                 "actif" if r["redressement"] else "inactif"))
    else:
        print("objectif : non calibre (lance calibrer_objectif.py)")
    print(charger_molettes(r))
    # Les forcages passent APRES les molettes : la ligne de commande doit
    # pouvoir corriger un fichier vieux de plusieurs semaines.
    for forcage in (getattr(args, "reglage", None) or []):
        cle, _, val = forcage.partition("=")
        cle = cle.strip()
        if cle not in r:
            raise SystemExit("reglage inconnu : %s" % cle)
        try:
            r[cle] = float(val)
        except ValueError:
            raise SystemExit("valeur illisible pour %s : %s" % (cle, val))
        print("  reglage force : %s = %g" % (cle, r[cle]))

    f_base = lisseur(r["ancre_base_deg"])
    f_r = lisseur(r["ancre_r_mm"])
    f_z = lisseur(r["ancre_z_mm"])
    # le mode cartesien filtre des millimetres d'avance et de deport, pas un
    # angle et un rayon : il lui faut ses propres filtres, sinon basculer
    # d'un mode a l'autre melangerait des degres a des millimetres
    f_av = lisseur(r["ancre_r_mm"])
    f_lat = lisseur(r["ancre_lat_mm"])
    # la pince, elle, va bien avec un passe-bas : son signal est franc
    f_p = UnEuro(1.2, 0.05)

    # Les molettes de la page ne s'affichaient pas : elle les construit a
    # partir des valeurs publiees par /etat, et personne ne les publiait. On
    # les pose donc au demarrage, puis on relit ce que la page a deplace.
    boite = Boite()         # enregistreur de vol, vide sur collision
    boite.bras = b
    # Le controle de collision ne tourne plus ici : il vivait dans ce fil
    # pour trouver la cause des heurts, elle est trouvee, et la boucle
    # corrige desormais la pose avant de l'envoyer. Le garder ferait appeler
    # le meme objet Collisions par deux fils a la fois - son cache est
    # construit pose par pose, et deux poses concurrentes le defont l'une
    # apres l'autre. Mesure : la sortie passait de 0,3 a 11,6 ms alors que
    # le bloc de correction seul en coute 1,6, et la cadence tombait de
    # 16,3 a 10,7 images par seconde.
    fil_vue = FilVue(visu, main, None, ecran=ecran) if (visu or ecran) else None
    if fil_vue is not None:
        fil_vue.start()

    molettes = {k: float(r[k]) for k in MOLETTES}
    seuils = {"ancre_base_deg": f_base, "ancre_r_mm": f_r, "ancre_z_mm": f_z,
              "ancre_lat_mm": f_lat}
    if visu:
        visu.poser_reglages(molettes)

    def relire_molettes():
        """Applique ce que la page a deplace. Rien a reconstruire : `commandes`
        et `_limiter` lisent `r` a chaque image, et le seuil d'une ancre est un
        simple attribut - le modifier preserve son etat, donc aucun saut."""
        for cle, val in visu.reglages().items():
            if cle not in molettes or abs(val - molettes[cle]) < 1e-9:
                continue
            molettes[cle] = r[cle] = val
            if cle in seuils:
                seuils[cle].ancre.seuil = val
            if cle == "ancre_rattrapage":
                for f in seuils.values():
                    f.ancre.rattrapage = val
            if cle == "ancre_coupure":
                for f in seuils.values():
                    f.filtre = UnEuro(val, r["ancre_beta"]) if val > 0 else None
            if cle == "cartesien":
                # on change d'unites : les ancres du mode qu'on prend gardent
                # la position de la main d'il y a plusieurs secondes, ce qui
                # produirait un sursaut. On les repart a neuf.
                for f in (f_base, f_r, f_av, f_lat):
                    f.ancre.y = None
                print("  mode : %s" % ("cartesien" if val else "polaire"))
                garder_molettes(molettes)
                continue
            print("  molette : %s = %g" % (cle, val))
            garder_molettes(molettes)

    envoyes = None
    bornes_axes = [(ax["min"], ax["max"]) for ax in b.axes[:5]]
    gestes = Gestes()
    zone = None             # controle fin : origine et reduction
    zone_z = (0.0, 1.0)     # course verticale au point d'entree
    etape = None            # repli : None a preparer, pose = montee, False
    tenue = None            # pose servo maintenue, None = pilotage
    pince_vue = []          # dernieres positions lues pendant une fermeture
    dernier_envoi = 0.0
    n_moy = 1
    vitesses = [0.0] * 5    # etat de la rampe, en degres par seconde
    sortie = None           # derniere pose publiee
    sure = None             # derniere pose publiee sans collision
    rattrapes = 0           # poses corrigees juste avant l'envoi
    recents = []            # images moyennees par le lissage
    dt_lisse = 0.10         # intervalle entre images, lisse
    derniere_main = 0.0
    dernier_controle = 0.0
    dernier_expo = 0.0
    n = n_main = n_ik = 0
    # cumuls de chronometrage, remis a zero a chaque bilan
    cum = {"n": 0, "age": 0.0, "cap": 0.0, "det": 0.0, "tour": 0.0,
           "cmd": 0.0, "ik": 0.0, "out": 0.0, "nik": 0}
    # Les trous : images consecutives sans commande, pendant lesquelles le
    # bras reste fige. Le taux global ne suffit pas - des ratés isoles sont
    # masques par le lissage, trois ou quatre d'affilee se voient. C'est la
    # longueur des trous qui decide, pas leur nombre.
    trou = 0
    trous = {"n": 0, "cumul": 0, "max": 0, "longs": 0,
             "sans_main": 0, "ik": 0}
    t_tour = t_commande = time.time()
    distances = []
    t0 = time.time()
    prochain_apercu = 0.0
    prochaine_vue = 0.0
    prochaine_molette = 0.0

    def envoyer(pose, ouverture_mm=None):
        nonlocal dernier_envoi
        if moteurs:
            moteurs.envoyer(pose)
            if ouverture_mm is not None:
                moteurs.pince_mm(ouverture_mm)
            dernier_envoi = time.time()

    def pose_a_tenir(ouverture_mm):
        """La pose ou le bras peut s'arreter maintenant.

        Et non la derniere consigne : bride a 25 %, le bras reel est en
        retard sur elle et continuerait d'avancer apres le poing. On part
        donc de la position lue dans le firmware, a laquelle on ajoute au
        plus la distance de freinage v2/2a, vers la consigne. Sans elle le
        bras depasserait le point puis reviendrait en arriere.
        """
        consigne = list(sortie) if sortie is not None else None
        try:
            reelle = [float(v) for v in moteurs.lire_tout()[:5]]
            if len(reelle) < 5 or min(reelle) < 0.0:
                raise ValueError("position illisible")
        except Exception as e:
            if moteurs:
                print("  position du bras non lue (%s) : consigne tenue" % e)
            return consigne or list(r["pose_repliee"])
        if consigne is None:
            return reelle
        k = _borne(args.vitesse, 0.05, 1.0)
        pose = []
        for c, x, v, a in zip(consigne, reelle, r["vitesses_max_deg_s"],
                              r["accelerations_deg_s2"]):
            frein = k * v * v / (2.0 * a)
            pose.append(x + _borne(c - x, -frein, frein))
        if filtre is not None and filtre(pose, ouverture_mm) is not None:
            return reelle
        return pose

    def pince_arrivee(t):
        """Vrai quand les mors n'avancent plus."""
        ecoule = t - gestes.fermeture
        if moteurs:
            try:
                pince_vue.append(float(moteurs.lire(5)))
                # 0,2 s : le temps que l'ordre parte et que les mors demarrent
                return (ecoule >= r["pince_fermeture_max_s"]
                        or (ecoule >= 0.2 and len(pince_vue) >= 3
                            and max(pince_vue[-3:]) - min(pince_vue[-3:]) < 0.5))
            except Exception:
                pass
        return ecoule >= r["pince_fermeture_s"]

    def position_bras():
        """Position lue dans le firmware, ou la consigne sans servos."""
        if moteurs:
            return [float(v) for v in moteurs.lire_tout()[:5]]
        return list(envoyes) if envoyes is not None else None

    def point_haut():
        """Pose a rejoindre avant de replier. False si le repli est direct,
        None si aucune n'est atteignable."""
        depart = position_bras()
        if depart is None:
            return False
        p = b.fk(depart)
        if p["z"] >= r["repli_z_direct"]:
            return False
        monte = Resolveur(b, filtre, r["tolerance_pince"])
        monte.precedent = depart
        for f in (1.0, 0.9, 0.8, 0.7, 0.6):
            sol, _ = monte(b.base[0] + f * (p["x"] - b.base[0]),
                           b.base[1] + f * (p["y"] - b.base[1]),
                           r["repli_z_haut"])
            if sol is not None:
                return list(sol.servos)
        return None

    def replier(t):
        """Un pas vers la pose de repos, avec ou sans main dans le champ."""
        nonlocal envoyes, vitesses, sortie, recents, t_commande, tenue, etape
        try:
            if etape is None:
                etape = point_haut()
                if etape is None:
                    print("  repos refuse : pas de degagement vers le haut")
                    gestes.repos, gestes.tient = False, True
                    return
            elif etape and max(abs(p - q) for p, q in
                               zip(position_bras(), etape)) < 5.0:
                etape = False
        except Exception as e:
            # sans savoir ou est le bras, on ne lance pas le repli
            print("  position du bras non lue (%s), repos en attente" % e)
            return
        vise = list(etape or r["pose_repliee"])
        dt_cmd = _borne(t - t_commande, r["pas_mini_s"], r["pas_maxi_s"])
        t_commande = t
        if envoyes is None:
            envoyes, vitesses = list(vise), [0.0] * len(vise)
        else:
            g = r["vitesse_max_deg_s"]
            vmax = [min(g, v) for v in r["vitesses_max_deg_s"]]
            amax = (list(r["accelerations_deg_s2"]) if r["acceleration"]
                    else [0.0] * len(vmax))
            envoyes, vitesses = _rampe(vise, envoyes, vitesses, dt_cmd,
                                       vmax, amax, bornes_axes)
        sortie, recents, tenue = list(envoyes), [], None
        if visu:
            visu.publier(sortie, ouverture=r["pince_repos_mm"],
                         source="veille")
        # La pince aussi prend sa pose de repos : a mi-course, elle ne pince
        # rien et ne force pas sur ses butees.
        envoyer(sortie, r["pince_repos_mm"])

    print("\nen route. Ctrl+C pour arreter.\n")
    try:
        while True:
            n += 1
            m = main.lire()
            t = time.time()
            cum["n"] += 1
            cum["age"] += main.age_image
            cum["cap"] += main.ms_capture
            cum["det"] += main.ms_detection
            cum["tour"] += t - t_tour
            t_tour = t

            # avant le test de presence : on doit pouvoir regler meme la main
            # hors du cadre, sinon la molette ne repond plus des qu'on lache
            if visu and t > prochaine_molette:
                prochaine_molette = t + 0.3
                relire_molettes()
                if surveiller_arret():
                    continue        # rails coupes : rien a envoyer
                if visu.arret_demande():
                    print("\narret demande depuis la page")
                    break

            # Tenir la pose meme sans rien de neuf a envoyer, sinon le watchdog
            # relache les servos et le bras retombe.
            if (sortie is not None
                    and time.time() - dernier_envoi > r["rafraichir_s"]):
                envoyer(sortie)

            if m is None:
                if gestes.repos:
                    replier(t)
                # Pas de main dans l'image : c'est le seul moment ou la
                # luminosite mesure vraiment la piece et non la paume.
                if (main.image is not None
                        and t - dernier_controle > r["periode_luminosite_s"]):
                    dernier_controle = t
                    main.lum = float(main.image.mean())
                    # Un recalage enchaine jusqu'a six essais a 0,25 s plus
                    # dix images jetees : environ 3,5 secondes de bras fige.
                    # Huit recalages ont ete releves sur une seule session.
                    # Desactive par defaut : la camera est en manuel, le
                    # reglage initial tient. --expo-en-route pour le remettre.
                    if (abs(main.lum - r["cible_luminosite"]) > r["derive_luminosite"]
                            and t - dernier_expo > r["expo_periode_mini_s"]):
                        dernier_expo = t
                        lo, hi = main.expo_bornes
                        if r["pose_max"] > 0:
                            hi = max(lo, min(hi, int(r["pose_max"])))
                        if pas_exposition(main, r["cible_luminosite"], lo, hi):
                            main.reglages_expo += 1
                            print("  luminosite %.0f -> exposition %d"
                                  % (main.lum, main.expo_courante))
                if t - derniere_main > r["tolerance_perte_s"] and visu and envoyes:
                    visu.publier(envoyes, source="main perdue")
                trou += 1
                trous["sans_main"] += 1
                continue

            n_main += 1
            derniere_main = t
            t_cmd = time.time()

            message = gestes.lire(m.get("etendue"), t, r,
                                  m.get("index"), m.get("autres"))
            if message:
                print("  " + message)
            if gestes.repos:
                # Repliee et sourde : on ne suit plus la main, mais on
                # continue de la lire, il faut bien voir le geste de reveil.
                replier(t)
                f_p.x = r["pince_repos_mm"]   # reprise sans a-coup de pince
                if fil_vue is not None and t > prochaine_vue:
                    prochaine_vue = t + r["periode_vue_s"]
                    fil_vue.poser(main.image, main.reperes,
                                  {"bras": "repos",
                                   "doigts": (round(m["etendue"], 2)
                                              if m.get("etendue") else "-")},
                                  None, sortie, r["pince_repos_mm"], sortie)
                continue
            etape = None

            if gestes.fin:
                # Memes commandes que le pilotage normal, puis reduites.
                av, lat, co, dmm = commandes_cartesien(m, cal, r, gestes.pince)
                distances.append(dmm)
                av, lat, co = f_av(av, t), f_lat(lat, t), f_p(co, t)
                if gestes.fin_neuf or zone is None:
                    p = b.fk(sortie if sortie is not None else r["pose_repliee"])
                    av0, lat0 = b.base[0] - p["x"], b.base[1] - p["y"]
                    bas, haut = bornes_hauteur(table, math.hypot(av0, lat0))
                else:
                    bas, haut = zone_z
                sens = (haut, bas) if r["z_sens"] > 0 else (bas, haut)
                cz = f_z(_interp(m["y_corr"], r["y_min"], r["y_max"], *sens), t)
                if gestes.fin_neuf or zone is None:
                    zone_z = (bas, haut)
                    zone = ZoneFine(av0, lat0, p["z"], (av, lat, cz), haut - bas)
                    gestes.fin_neuf = False
                av, lat, cr, angle, cz = zone(av, lat, cz, r)
                cb = 90.0 + angle
                bas, haut = bornes_hauteur(table, cr)
                cz = _borne(cz, min(bas, zone.z), max(haut, zone.z))
            elif r["cartesien"]:
                av, lat, co, dmm = commandes_cartesien(m, cal, r,
                                                        gestes.pince)
                distances.append(dmm)
                av, lat, co = f_av(av, t), f_lat(lat, t), f_p(co, t)
                av, lat, cr, angle = rabattre(av, lat, r)
                cb = 90.0 + angle
                # la verticale reste celle du mode polaire : course disponible
                # au rayon atteint, puis la meme ancre en millimetres
                bas, haut = bornes_hauteur(table, cr)
                if r["z_sens"] > 0:
                    cz = _interp(m["y_corr"], r["y_min"], r["y_max"], haut, bas)
                else:
                    cz = _interp(m["y_corr"], r["y_min"], r["y_max"], bas, haut)
                cz = _borne(f_z(cz, t), bas, haut)
            else:
                cb, cr, cz, co, dmm = commandes(m, cal, r, table,
                                                gestes.pince)
                distances.append(dmm)
                cb, cr, cz, co = (f_base(cb, t), f_r(cr, t),
                                  f_z(cz, t), f_p(co, t))
                # le bras travaille du cote oppose a la pose repliee
                a = math.radians(cb - 90.0)
                av, lat = cr * math.cos(a), cr * math.sin(a)

            x = b.base[0] - av
            y = b.base[1] - lat

            if gestes.fermeture is None:
                pince_vue.clear()
            elif pince_arrivee(t):
                gestes.pince_fermee()
                pince_vue.clear()
                print("  pince fermee : bras rendu au pilotage")

            # Bras maintenu. On tient une pose SERVO, sans repasser par la
            # cinematique : c'est la seule facon de garantir qu'il ne bouge
            # pas. Les etats du lissage sont ramenes sur elle, pour repartir
            # de la sans a-coup.
            if gestes.fige:
                if tenue is None:
                    tenue = pose_a_tenir(co)
                sortie = list(tenue)
                envoyes, vitesses = list(tenue), [0.0] * len(tenue)
                recents, sure = [], list(tenue)
                t_commande, trou, ecart = t, 0, 0.0
                cible_vue = list(tenue)
                n_ik += 1
                t_out = time.time()
                cum["cmd"] += t_out - t_cmd
                cum["nik"] += 1
            else:
                tenue = None
                t_ik = time.time()
                sol, ecart = resoudre(x, y, cz)
                t_out = time.time()
                cum["cmd"] += t_ik - t_cmd
                cum["ik"] += t_out - t_ik
                cum["nik"] += 1
                if sol is None:
                    trou += 1
                    trous["ik"] += 1
                    continue
                n_ik += 1
                if trou:
                    trous["n"] += 1
                    trous["cumul"] += trou
                    trous["max"] = max(trous["max"], trou)
                    if trou >= 3:
                        trous["longs"] += 1
                    trou = 0
                dt_cmd = _borne(t - t_commande, r["pas_mini_s"], r["pas_maxi_s"])
                t_commande = t
                # zone morte et rattrapage d'abord, sur une vitesse volontairement
                # large : c'est la rampe qui limite ensuite, par axe
                vise = _limiter(sol.servos, envoyes, 1e6,
                                r["zone_morte_deg"], r["rattrapage"])
                if envoyes is None:
                    envoyes, vitesses = list(vise), [0.0] * len(vise)
                else:
                    g = r["vitesse_max_deg_s"]
                    vmax = [min(g, v) for v in r["vitesses_max_deg_s"]]
                    amax = (list(r["accelerations_deg_s2"]) if r["acceleration"]
                            else [0.0] * len(vmax))
                    envoyes, vitesses = _rampe(vise, envoyes, vitesses, dt_cmd,
                                               vmax, amax, bornes_axes)
                # Moyenne glissante sur un NOMBRE d'images, ce nombre etant
                # deduit de la cadence pour que le retard reste le meme quand
                # elle change.
                #
                # Ce qui se voit comme une saccade n'est pas le bruit residuel
                # mais le PAS d'une image a l'autre, et les deux ne vont pas
                # ensemble. Une moyenne sur trois images etale chaque variation
                # de la consigne sur trois images : le pas vaut un tiers de
                # l'ecart. Un filtre du premier ordre de meme attenuation de
                # bruit deplace la sortie de la MOITIE de l'ecart d'un coup -
                # 0,142 degre de pas contre 0,118, mesure sur consigne immobile
                # a 17 img/s. Le bruit residuel, lui, est identique : c'est en ne
                # regardant que lui qu'on se trompe de filtre.
                #
                # La cadence est lissee avant d'en deduire le nombre d'images.
                # Calcule sur l'intervalle brut, ce nombre basculerait entre deux
                # et trois a chaque gigue, et la bascule se verrait a son tour.
                dt_lisse += 0.05 * (dt_cmd - dt_lisse)
                n_moy = _borne(round(2.0 * r["lissage_ms"] / 1000.0 / dt_lisse) + 1,
                               1, 32)
                recents.append(list(envoyes))
                del recents[:-int(n_moy)]
                sortie = [sum(p[i] for p in recents) / len(recents)
                          for i in range(len(envoyes))]
                # Dernier mot au controle de collision, sur la pose REELLEMENT
                # envoyee. La cinematique ne validait que sa propre solution, et
                # trois etages de lissage passaient apres elle : zone morte,
                # rampe, moyenne glissante. Chacun deplace la pose de l'ordre de
                # son reglage - un demi-degre de seuil vaut deux a trois
                # millimetres de hauteur - alors qu'au ras du plateau il ne
                # reste qu'un millimetre de marge. D'ou des heurts `mors_a /
                # table` dont la cible etait saine dans les neuf cas du relevé.
                #
                # Aucun arrangement dans l'espace des angles ne corrige cela,
                # puisque le lissage travaille en aval du controle. On controle
                # donc ce qu'on envoie, et on retombe sur la cible - fraiche et
                # deja validee - quand le lissage l'a fait plonger. L'etat
                # interne, lui, n'est pas touche : la continuite du lissage est
                # preservee et la correction ne s'auto-entretient pas.
                # On ne saute pas d'emblee sur la cible : on cherche le point
                # sur, le plus proche possible de la pose lissee, en remontant le
                # segment qui mene a la cible. Mesure sur les onze heurts du
                # relevé : d'un bond le plus grand saut vaut 11,5 degres, en
                # quatre pas il tombe a 4,7 pour 3,3 controles - et ces controles
                # ne s'executent que sur les images fautives, rares.
                if filtre_sol is not None and filtre_sol(sortie, co) is not None:
                    rattrapes += 1
                    trouve = None
                    for k in range(1, 3):
                        f = k / 2.0
                        p = [a + f * (z - a) for a, z in zip(sortie, sol.servos)]
                        if filtre_sol(p, co) is None:
                            trouve = p
                            break
                    if trouve is not None:
                        sortie = trouve
                    else:
                        # Meme la cible est refusee : le cas ne s'est jamais
                        # presente, on le journalise plutot que de le deviner
                        # plus tard.
                        sortie = list(sure) if sure is not None else list(sol.servos)
                        boite.ecrire(filtre_sol, co)
                    sure = list(sortie)
                else:
                    sure = list(sortie)
                boite.noter(t, dt_cmd, vise, envoyes, sortie, sol.servos)
                cible_vue = list(sol.servos)

            if fil_vue is not None and t > prochaine_vue:
                prochaine_vue = t + r["periode_vue_s"]
                fichier = None
                if args.apercu and t > prochain_apercu:
                    prochain_apercu = t + 1.0
                    fichier = os.path.expanduser("~/bras_main.jpg")
                fil_vue.poser(main.image, main.reperes,
                                   {"x": round(m["x"], 3), "y": round(m["y"], 3),
                                    "x corrige": round(m.get("x_corr", m["x"]), 3),
                                    "y corrige": round(m.get("y_corr", m["y"]), 3),
                                    "doigts": (round(m["etendue"], 2)
                                               if m.get("etendue") else "-"),
                                    "index / autres": (
                                        "%.2f / %.2f" % (m["index"], m["autres"])
                                        if m.get("index") else "-"),
                                    "distance_mm": round(1000 * m["distance"]),
                                    "R_mm": round(cr), "Z_mm": round(cz),
                                    "base_deg": round(cb, 1),
                                    "pince_mm": round(co),
                                    "bras": ("INDEX OK, ouvre" if gestes.index_vu
                                             else "FIGE" if gestes.fige
                                             else "FIN" if gestes.fin
                                             else "pilote"),
                                    "cos": round(main.cos_t or 0, 2),
                                    "images_s": round(n / max(t - t0, 1e-3), 1),
                                    "main_pct": round(100 * n_main / max(n, 1))},
                              fichier, sortie, co, cible_vue)
            if visu:
                visu.publier(sortie, ouverture=co,
                             source=(f"main  R {cr:.0f}  Z {cz:.0f}  "
                                     f"pince {co:.0f}" +
                                     (f"  inclinee {ecart:+.0f}" if ecart else "")))
            envoyer(sortie, co)
            cum["out"] += time.time() - t_out

            if n % 30 == 0:
                dt = t - t0
                rec = distances[-300:]
                # "lum 0" ne veut pas dire image noire : la luminosite
                # n'est mesuree qu'en l'ABSENCE de main dans le champ, seul
                # moment ou la moyenne mesure la piece et non la paume. Main
                # vue sans interruption, elle n'a donc jamais ete mesuree -
                # et le zero se lisait comme une panne.
                txt_lum = ("%.0f" % main.lum) if main.lum > 0.0 else "--"
                print(f"  {n/dt:4.1f} img/s  main {100*n_main/n:3.0f}%  "
                      f"IK {100*n_ik/max(n_main,1):3.0f}%  |  "
                      f"R {cr:5.0f}  Z {cz:5.0f}  pince {co:4.0f}  "
                      f"|  main a {min(rec):.0f}-{max(rec):.0f} mm "
                      f"(calibre {1000*cal['d_proche']:.0f}-"
                      f"{1000*cal['d_loin']:.0f})"
                      f"  sauts {main.porte.rejets}"
                      f"  bord {main.hors_cadre}"
                      f"  lum {txt_lum}"
                      f"  cos {main.cos_t or 0:.2f}"
                      f"  expo {main.reglages_expo}"
                      f"{'  FIGE' if gestes.fige else ''}"
                      f"{'  FIN' if gestes.fin else ''}"
                      )
                k = max(cum["n"], 1)
                tour = 1000.0 * cum["tour"] / k
                cap, det = cum["cap"] / k, cum["det"] / k
                perdues = main.fil.perdues if main.fil else 0
                print(f"       tour {tour:5.1f} ms  =  capture {cap:4.1f}"
                      f"  + detection {det:5.1f}  + reste {tour-cap-det:5.1f}"
                      f"   |  age image {1000*cum['age']/k:4.0f} ms"
                      f"   images jetees {perdues}")
                moy = trous["cumul"] / max(trous["n"], 1)
                print(f"       trous {trous['n']:3d}  longueur moy {moy:3.1f}"
                      f"  max {trous['max']:2d} img"
                      f"  ({trous['max'] * tour:4.0f} ms de bras fige)"
                      f"   |  sans main {trous['sans_main']:3d}"
                      f"  IK {trous['ik']:3d}"
                      f"   dont {trous['longs']:2d} de 3 img ou plus")
                trous = {"n": 0, "cumul": 0, "max": 0, "longs": 0,
                         "sans_main": 0, "ik": 0}
                if fil_vue is not None:
                    print(f"       vue {fil_vue.ms:5.1f} ms hors boucle"
                          f"   vues abandonnees {fil_vue.abandons}"
                          + (f"   ecran {ecran.ms:5.1f} ms"
                             f" = compo {ecran.ms_compo:5.1f}"
                             f" + affichage {ecran.ms_affi:5.1f}"
                             f"  abandonnees {ecran.abandons}"
                             if ecran is not None else "")
                          + (f"   rattrapes {rattrapes}" if rattrapes else ""))
                ki = max(cum["nik"], 1)
                print(f"       dont  commandes {1000*cum['cmd']/ki:5.1f}"
                      f"  + cinematique {1000*cum['ik']/ki:5.1f}"
                      f"  + sortie {1000*cum['out']/ki:5.1f} ms"
                      f"   |  lissage {int(n_moy)} img"
                      f"   orientations essayees {resoudre.essais/ki:.1f}"
                      f"   branches {resoudre.branches/ki:.1f}"
                      f"   reprises {100*resoudre.reprises/ki:3.0f} %")
                resoudre.essais = resoudre.branches = resoudre.reprises = 0
                cum = {"n": 0, "age": 0.0, "cap": 0.0,
                       "det": 0.0, "tour": 0.0, "cmd": 0.0,
                       "ik": 0.0, "out": 0.0, "nik": 0}
    except KeyboardInterrupt:
        print("\narret")
    finally:
        if fil_vue is not None:
            fil_vue.fermer()
        if ecran is not None:
            ecran.fermer()        # apres le fil de vue, qui l'alimente
        main.fermer()
        if moteurs:
            moteurs.fermer()
        if visu:
            visu.arreter()
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--servos", action="store_true", help="piloter reellement le bras")
    p.add_argument("--vitesse", type=float, default=0.25, metavar="F",
                   help="bride la rampe du firmware, 0,05 a 1,0 "
                        "(defaut 0,25 : on ne se fait pas surprendre)")
    p.add_argument("--serveur", action="store_true",
                   help="servir aussi le simulateur et son navigateur ; "
                        "sans ce drapeau, seul le retour HDMI est affiche")
    p.add_argument("--sans-ecran", action="store_true",
                   help="ne pas afficher sur HDMI (lancement par SSH)")
    p.add_argument("--reglage", action="append", metavar="CLE=VALEUR",
                   help="force un reglage apres les molettes ; repetable. "
                        "Les molettes vivent sur la page web, eteinte par "
                        "defaut : ceci permet d'en changer un sans serveur")
    p.add_argument("--fenetre", action="store_true",
                   help="retour HDMI dans une fenetre plutot qu'en plein ecran")
    p.add_argument("--echelle-ecran", type=float, default=1.0, metavar="F",
                   help="compose le retour HDMI a F fois la taille de "
                        "l'ecran et laisse Qt agrandir (0.5 divise par "
                        "quatre le cout de composition, 41 a 75 ms mesures "
                        "en pleine taille). Entre 0.25 et 1.0")
    p.add_argument("--geometrie", default=None, metavar="LxH+X+Y",
                   help="place et dimensionne la fenetre HDMI, par exemple "
                        "1080x960+0+0 ; exclut le plein ecran. Sert quand le "
                        "simulateur occupe l'autre moitie de la dalle")
    p.add_argument("--apercu", action="store_true",
                   help="ecrire ~/bras_main.jpg annote chaque seconde")
    p.add_argument("--mesure", action="store_true",
                   help="afficher les mesures brutes de la camera, sans rien piloter")
    p.add_argument("--focus", type=int, default=FOCUS,
                   help="focus_absolute de la camera, 200 a 860 sur l'IMX319"
                        " (defaut %d)" % FOCUS)
    p.add_argument("--device", type=int, default=-1,
                   help="numero /dev/videoN ; -1 pour chercher automatiquement")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--flip", choices=("aucune", "verticale", "horizontale", "180"),
                   default=None, help="orientation de l'image")
    p.add_argument("--deprojection", action="store_true",
                   help="demarrer avec la correction de perspective active "
                        "(reglable ensuite depuis la page)")
    p.add_argument("--defauts", action="store_true",
                   help="ignorer les reglages sauvegardes et repartir des "
                        "valeurs du code")
    p.add_argument("--fils", type=int, default=None,
                   help="fils de calcul laisses a MediaPipe (0 = defaut)")
    p.add_argument("--capture-directe", action="store_true",
                   help="lire la camera dans la boucle, sans fil separe : "
                        "le comportement d'avant, pour comparer")
    p.add_argument("--cartesien", action="store_true",
                   help="demarrer en pilotage cartesien plutot que polaire "
                        "(reglable ensuite depuis la page)")
    a = p.parse_args()
    if a.flip is not None:
        REGLAGES["flip"] = {"aucune": None, "verticale": 0,
                            "horizontale": 1, "180": -1}[a.flip]
    if a.deprojection:
        REGLAGES["deprojection"] = 1.0
    if a.cartesien:
        REGLAGES["cartesien"] = 1.0
    if a.fils is not None:
        REGLAGES["fils_detection"] = a.fils
    if a.defauts:
        globals()["IGNORER_MOLETTES"] = True
    raise SystemExit(principal(a))
