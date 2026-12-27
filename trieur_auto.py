#!/usr/bin/env python3
"""Reglage automatique du trieur : pose, gain et seuils, en service.

Ne touche a rien lui-meme : `Auto.pas()` regarde une image et rend ce qu'il
faudrait changer. C'est la boucle de trieur_direct qui applique.

LA CIBLE VIENT D'UNE MESURE. Le 27/12, sous un bon eclairage, Quentin a juge
la detection sans defaut avec un plateau a B 111-115, V 166-174, R 127-136,
soit une luminance de 148 a 156, et des seuils lum 14, coul 12. Sous un
eclairage trop faible (luminance 99, pose et gain au maximum) des borniers
etaient pris pour des LED.

ON REGARDE LE PLATEAU, PAS L'IMAGE. Les pieces, les cartes et la main sont
exclues : poser une carte blanche ne doit pas assombrir l'image.

ON BOUGE PEU. Rien ne change tant que le plateau reste a 12 % de la cible,
ni tant que l'ecart n'est pas confirme par trois images de suite.
"""

import cv2
import numpy as np

import trieur_segmentation as seg

CIBLE = 150.0
BANDE = 0.12            # ecart tolere avant de corriger
CONFIRMER = 3           # images de suite hors bande
BRULES_MAXI = 3.0       # % de pixels satures
CIBLE_MINI = 115.0      # on n'assombrit pas plus bas pour un reflet
RELEVER_S = 10.0        # delai avant de retenter la cible normale

# Bornes des seuils. Le bas est ce que Quentin a retenu sous une bonne
# lumiere ; le haut laisse une marge au-dessus de ceux de la collecte (26, 27).
SEUILS_L = (14, 40)
SEUILS_AB = (12, 40)
MARGE_BRUIT = 1.3
PERIODE_SEUILS = 2.0


class Auto:
    def __init__(self, bornes_pose, bornes_gain):
        self.bornes_pose = bornes_pose
        self.bornes_gain = bornes_gain
        self.raz()

    def raz(self):
        self.hors = 0               # images de suite hors bande, signees
        self.pose_utile = self.bornes_pose[1]
        self.essai = None           # (pose avant, niveau avant) a verifier
        self.cible = CIBLE
        self.relever = 0.0
        self.niveau = None
        self.manque_lumiere = False
        self.trop_de_lumiere = False
        self.bruit = []
        self.prochain_seuil = 0.0
        self.fond_perime = 0        # images de suite ou le plateau est masque

    # ------------------------------------------------------------- mesure

    @staticmethod
    def _plateau(forme, boites, pas, marge):
        """Masque des pixels du plateau, a l'echelle 1/pas."""
        libre = np.ones((-(-forme[0] // pas), -(-forme[1] // pas)), bool)
        for x, y, l, h in boites:
            libre[max(0, (y - marge) // pas):(y + h + marge) // pas + 1,
                  max(0, (x - marge) // pas):(x + l + marge) // pas + 1] = False
        return libre

    def mesurer(self, img, boites):
        """(luminance du plateau, % brules).

        Si le plateau est presque entierement couvert, ou pris pour une
        piece parce que le fond ne correspond plus, on mesure l'image
        entiere : c'est moins juste, mais cela evite de rester bloque.
        """
        petite = img[::8, ::8]
        libre = self._plateau(img.shape, boites, 8, 16)
        if libre.mean() < 0.25:
            self.fond_perime += 1
            libre[:] = True
        else:
            self.fond_perime = 0
        gris = cv2.cvtColor(petite, cv2.COLOR_BGR2GRAY)
        return (float(np.median(gris[libre])),
                float(100.0 * np.mean(petite.max(axis=2) >= 254)))

    # ----------------------------------------------------------- decision

    def pas(self, img, fond, boites, pose, gain, t):
        """Rend un dictionnaire des changements voulus, vide si rien."""
        niveau, brules = self.mesurer(img, boites)
        self.niveau = niveau
        voulu = self._exposition(niveau, brules, pose, gain, t)
        if not voulu and self.hors == 0 and t >= self.prochain_seuil:
            self.prochain_seuil = t + PERIODE_SEUILS
            voulu = self._seuils(img, fond, boites)
        return voulu

    def avant_fond(self, img, pose, gain, t):
        """Un pas de reglage sur un plateau vide, sans attendre confirmation.

        Le fond doit etre photographie a la bonne exposition : pris trop
        clair, il sature, et plus rien ne lui correspond une fois l'image
        corrigee.
        """
        niveau, brules = self.mesurer(img, [])
        self.niveau = niveau
        self.hors = CONFIRMER * (1 if niveau > self.cible else -1)
        return self._exposition(niveau, brules, pose, gain, t)

    def _exposition(self, niveau, brules, pose, gain, t):
        p_lo, g_lo = self.bornes_pose[0], self.bornes_gain[0]
        g_hi = self.bornes_gain[1]

        # La butee annoncee n'est pas la pose utile : au-dela d'un certain
        # point la camera ne repond plus. On le constate, et on revient.
        if self.essai:
            avant, n_avant = self.essai
            self.essai = None
            if pose > avant and niveau < n_avant * 1.03:
                self.pose_utile = avant
                self.hors = -CONFIRMER
                return {"pose": avant}

        if brules > BRULES_MAXI and niveau > CIBLE_MINI:
            self.cible = max(CIBLE_MINI, min(self.cible, niveau * 0.9))
            self.relever = t + RELEVER_S
            sens = 1
        else:
            if self.cible < CIBLE and brules < 0.3 and t > self.relever:
                self.cible = CIBLE
            sens = (1 if niveau > self.cible * (1 + BANDE)
                    else -1 if niveau < self.cible * (1 - BANDE) else 0)

        if sens == 0:
            self.hors = 0
            self.manque_lumiere = self.trop_de_lumiere = False
            return {}
        self.hors = self.hors + sens if self.hors * sens > 0 else sens
        if abs(self.hors) < CONFIRMER:
            return {}

        rapport = self.cible / max(niveau, 1.0)
        loin = abs(rapport - 1.0) > 0.25
        cran = 16 if abs(rapport - 1.0) > 0.6 or rapport < 0.75 \
            else 8 if loin else 3
        if sens > 0:                                    # trop clair
            self.manque_lumiere = False
            if niveau > 235 and (gain > g_lo or pose > p_lo):
                # Une image saturee ne dit pas de combien elle l'est.
                self.hors = 0
                return ({"gain": g_lo} if gain > g_lo
                        else {"pose": int(max(p_lo, round(pose * 0.4)))})
            if gain > g_lo:                             # le bruit d'abord
                self.hors = 0
                return {"gain": int(max(g_lo, gain - cran))}
            if pose > p_lo:
                self.hors = 0
                f = max(0.5, min(0.95, rapport ** 1.6))
                return {"pose": int(max(p_lo, round(pose * f)))}
            self.trop_de_lumiere = True
            return {}
        self.trop_de_lumiere = False                    # trop sombre
        if pose < self.pose_utile:
            self.hors = 0
            f = min(1.7, max(1.08, rapport ** 1.6))
            nouvelle = int(min(self.pose_utile, round(pose * f)))
            if nouvelle >= pose * 1.2:
                self.essai = (pose, niveau)
            return {"pose": nouvelle}
        if gain < g_hi:
            self.hors = 0
            return {"gain": int(min(g_hi, gain + cran))}
        self.manque_lumiere = True
        return {}

    def _seuils(self, img, fond, boites):
        """Seuils juste au-dessus du bruit du plateau, entre deux bornes.

        Le bruit ne dit rien des ombres : c'est pour cela que les bornes
        sont etroites, et tirees de reglages qui ont fait leurs preuves.
        """
        if fond is None:
            return {}
        dL, dab = seg.ecarts(img, fond)
        libre = self._plateau(img.shape, boites, 2, 40)[:dL.shape[0],
                                                        :dL.shape[1]]
        if libre.mean() < 0.25:
            return {}
        self.bruit = self.bruit[-2:] + [
            (float(np.percentile(dL[libre][::7], 99.5)),
             float(np.percentile(dab[libre][::7], 99.5)))]
        if len(self.bruit) < 3:
            return {}
        bl, bc = np.median(np.array(self.bruit), axis=0) * MARGE_BRUIT
        lum = int(round(max(SEUILS_L[0], min(SEUILS_L[1], bl))))
        coul = int(round(max(SEUILS_AB[0], min(SEUILS_AB[1], bc))))
        if abs(lum - seg.SEUIL_L) < 3 and abs(coul - seg.SEUIL_AB) < 3:
            return {}
        return {"lum": lum, "coul": coul}

    def alerte(self):
        """Ce que le reglage ne peut pas corriger seul, ou None."""
        if self.fond_perime >= CONFIRMER:
            return "DEGAGE LE PLATEAU ET APPUIE SUR FOND"
        if self.manque_lumiere:
            return "AJOUTE DE LA LUMIERE"
        if self.trop_de_lumiere:
            return "TROP DE LUMIERE"
        return None
