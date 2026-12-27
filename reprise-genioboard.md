# Fichier de reprise — portage sur Grinn GenioBoard

À coller en début de nouvelle conversation. Établi le 9 décembre 2026,
**mis à jour le 18 décembre 2026 : le portage est fait et validé, avec les
deux caméras.**

**État au 18/12 : la démo tourne sur la GenioBoard.** Caméra USB en entrée
(l'ancienne Arducam ou la nouvelle InnoMaker, au choix),
simulateur en plein écran sur le HDMI (écran 1080×1920 en portrait), lancée
d'un double-clic sur l'icône **Bras robot** du bureau, sans clavier ni
terminal. Sans servos, sans STM32. Chiffres au §5.

Branche **`genio`**, dernier commit de cette mise au point : voir `git log`. Les
travaux sur le bras continuent en parallèle sur l'UNO Q (`main`) et ne
doivent pas atteindre `genio` ; rien d'ici ne remonte dans `main`. Voir §2,
c'est une contrainte et non une préférence.

---

## 1. Le projet, en bref

Démonstrateur commercial pour Würth Elektronik : un bras robotique 5 axes
piloté à la main par MediaPipe. Montrer aux commerciaux que l'IA embarquée
tourne sur de petits processeurs.

Il tourne sur une **Arduino UNO Q** — Qualcomm QRB2210, quatre Cortex-A53,
Debian aarch64 — avec un STM32U585 qui pilote les servos.

La GenioBoard est l'étape d'après : **la même application, le même code, la
même caméra, sur un processeur bien plus puissant.** Le chiffre comparé vaut
mieux qu'un argumentaire.

### Consignes permanentes de Quentin

- **On avance étape par étape, une seule chose à la fois.**
- Quand il dit « **stop** », arrêter immédiatement sans rien répondre.
- **Ne rien supposer de ce qu'on ne voit pas.** Tu ne vois ni la carte, ni la
  caméra, ni l'écran. Demander, ou instrumenter.
- **Pas de patchs à coller : on passe par Git.** Tu commites et pousses, il
  fait `git pull`.
- **Tout passe par le PC Windows**, en SSH : ne pas lui faire taper de
  commandes sur la carte. Seules exceptions acceptées : l'icône du bureau et
  un clic dans la fenêtre d'options.
- Quentin est ingénieur en électronique, systèmes embarqués. Aller droit aux
  arbitrages.

---

## 2. La branche `genio`, et pourquoi elle reste à part

Partie du commit **`4f98c90`** (9/12/2026), l'état du simulateur validé sur
l'UNO Q. Depuis, seulement ce que le portage a exigé, chaque fois à la
demande de Quentin :

| commit | quoi |
|---|---|
| `27b2033` | disposition **portrait** de la page (règle CSS ; le paysage est inchangé au pixel près) |
| `48c8593` | `--portrait` / `--paysage` pour choisir la disposition (sans drapeau : suit l'écran) |
| `06d1d27` | icône de bureau, fenêtre d'options, simulateur plein écran (`genio_lanceur.py`, `genio_vue.py`, `installer_bureau_genio.sh`) |
| `2b8cdf2` | journal du simulateur (`~/bras_genio_vue.log`) |
| `28ac333` | `--attendre-page` : la calibration attend que le simulateur soit à l'écran |
| `08da102` | polices IBM Plex livrées avec la page : plus aucune ressource hors de la carte |
| `d98271d` | bouton **Quitter** sur le simulateur |
| `97bb40d` | écran « Démarrage… » au lieu d'un écran blanc pendant ~15 s |
| `1df6b57` | **profils de caméra** `--camera ancienne\|nouvelle`, et choix dans le lanceur |
| `a380332` | le lanceur reconnaît la caméra à son branchement USB, pas à son nom |

Les changements dans `bras_main.py` et `bras_viewer.py` n'agissent **que si
on passe le nouveau drapeau** : sans lui, le comportement est celui de
`4f98c90`.

### Les trois règles

**Jamais de `rebase` ni de `merge` entre `main` et `genio`, dans aucun
sens.** C'est la règle principale et elle est contre-intuitive : d'habitude
on rapatrie les correctifs. Ici non. Un correctif utile à l'autre carte se
discute avec Quentin et se reporte à la main, un par un.

**Jamais de poussée sur `main` depuis cette session.** Plusieurs sessions
travaillent sur ce dépôt : celle-ci, le bras/UNO Q, la carte de puissance.
Vérifier `git branch --show-current` avant chaque poussée.

**Ce qui est fait sur `genio` reste sur `genio`.** Aucune remontée vers `main`
sans que Quentin l'ait demandée explicitement.

### Attacher le dépôt en écriture

Une session neuve n'a aucun dépôt attaché. En lecture, le dépôt public passe
par le proxy Git sans identifiants : on clone mais on ne pousse pas.

```
add_repo(owner="Nilao18", repo="Controle_IA_bras_robot", access="push")
```

**En mode « Auto », le filtre de permissions refuse cet appel** (deux refus
le 9/12). Il faut que Quentin passe la session en mode **Manuel** (sélecteur
à côté du bouton d'envoi), puis approuve la demande. Ensuite : cloner,
`register_repo_root`, puis :

```
git fetch --depth=20 origin genio:refs/remotes/origin/genio
git checkout -b genio origin/genio
```

**Ne pas vérifier le dépôt avant** d'appeler `add_repo` (pas de `curl`, pas de
`gh repo view`) : un dépôt privé renvoie 404 sans identifiants, et cette
fausse erreur fait renoncer à tort.

Le `.gitignore` **ignore tout par défaut** et ne réautorise que les fichiers
nommés un par un : un nouveau fichier doit y être ajouté, sinon `git add`
refuse.

### Les réglages sauvegardés

`~/bras_molettes.json` vit dans le dossier personnel de chaque carte : les
deux machines ne se marcheront pas dessus. Mais **ce fichier écrase les
défauts du code au démarrage**. Le programme nomme les écarts
(`ecarts au code : ...`) — les lire, ce piège a déjà coûté deux fois. Le
lanceur propose de l'ignorer (case « Ignorer les réglages sauvegardés »).

---

## 3. La carte

Fiche technique : *Grinn GenioBoard – Edge AI SBC*, rév. 1.18, octobre 2026.

| | |
|---|---|
| Module | **GenioSOM-700**, marquage `GGC0.700.4G.16G.E` (relevé le 9/12) |
| Processeur | MediaTek Genio 700 (MT8188) : **2× A78 à 2,2 GHz (cœurs 6, 7) + 6× A55 à 2,0 GHz (cœurs 0-5)**. La fiche de départ disait 4 + 2 : faux |
| GPU | **Mali-G57**, pilote ARM `kbase` (r48p0) — voir §4 |
| NPU | APU MediaTek (`apusys.dtbo` chargé) — **pas utilisé** par MediaPipe en Python |
| Mémoire | 4 Go RAM, 16 Go eMMC |
| OS | **Ubuntu 24.04.5** de Grinn, image `ubuntu-grinn-genio-700-sbc-default-1.0.0` (5/10/2026), noyau `6.8.0-9003-mtk`, Python 3.12.3, GNOME sous Wayland |
| Vidéo | HDMI (`card0-HDMI-A-1`) et DisplayPort, tous deux actifs dans l'image |
| Caméra | l'ancienne **Arducam B0490 (IMX462)** ou la nouvelle **InnoMaker U20CAM-8MP-AF (IMX319, USB `364d:6204`)**, en service sur l'UNO Q depuis le 16/12. **Son numéro change d'un démarrage à l'autre** (`/dev/video5`, `/dev/video0`, de nouveau `/dev/video5` le 18/12) : le lanceur la trouve seul, par son branchement USB |
| Réseau | Ethernet seul (`end0`, PHY Micrel KSZ9031), **pas de Wi-Fi** |
| Accès | **`ssh ubuntu@ubuntu.local`** depuis le PC (clé, sans mot de passe) |

### Flasher, depuis Windows

Tout dans `C:\genio` : image Grinn décompressée (`tar -xf` de Windows lit le
`.tar.zst`), Platform-Tools, pilote Google, et un venv Python **3.12**
(`py -3.12 -m venv C:\genio\venv`, puis `pip install genio-tools`). Python 3.14
est déconseillé par MediaTek pour genio-tools.

- **`fastboot` 34.0.4 obligatoire** (`platform-tools_r34.0.4-windows.zip`).
  Avec la 37.0.3, chaque écriture bloque sur `Fetching super (offset=0,
  size=100000)` : `fastboot` réclame une partition `super` que le programme
  de téléchargement MediaTek ne connaît pas. Les effacements, eux, passent :
  le piège est sournois.
- **Pilote** : `pnputil /add-driver android_winusb.inf /install`, **en
  administrateur**. Au premier flashage, le programme de téléchargement
  apparaît comme un périphérique « **Yocto** » (`VID_0E8D&PID_201C`) sans
  pilote : lui attribuer à la main **Android Bootloader Interface**. Windows
  s'en souvient ensuite.
- Câbles : alimentation sur **POWER** (PD), USB-C du PC sur **DEBUG**. Ne pas
  toucher aux boutons : `genio-flash` passe la carte en téléchargement seul
  par la puce FTDI. Un RESET pendant l'attente renvoie la carte sur l'ancien
  système et l'outil attend pour rien.
- `cd C:\genio\ubuntu` puis `C:\genio\venv\Scripts\genio-flash.exe` : environ
  8 minutes, 26 morceaux de 256 Mo à ~35 Mo/s. Les avertissements `skip
  copying ... avb footer` sont sans conséquence.
- Ne pas cliquer dans la console pendant le flashage (édition rapide : un
  clic met le programme en pause).

### Après le premier démarrage

Utilisateur `ubuntu`. Déjà fait sur la carte : clavier AZERTY, écran en
portrait, connexion SSH par clé, `git`, `python3-venv`, `v4l-utils`,
`mesa-utils`, l'environnement `~/hand_env`, le dépôt dans
`~/Controle_IA_bras_robot`, et l'installateur du bureau. **Ne pas lancer
`do-release-upgrade`** : l'image repose sur un noyau et des chargeurs propres
à la carte.

### Avertissements de la fiche, à ne pas découvrir à la dure

- **Alimentation USB-C PD obligatoire.** Du 5 V par un câble USB-A vers USB-C,
  sans négociation PD, donne une alimentation insuffisante : instabilité et
  périphériques qui ne marchent qu'à moitié. 60 W recommandé, ~6 W typique.
  Une alimentation PD de 100 W est utilisée.
- **Un court-circuit sur le 3,3 V ou le 5 V verrouille les convertisseurs** :
  ils ne redémarrent pas seuls, il faut débrancher et rebrancher l'USB-C.
- Au-dessus de 30 °C ambiants, 3,3 V et 5 V combinés doivent rester sous 20 W.
- Certaines zones chauffent fort sous charge : laisser refroidir avant de
  manipuler.

### Ce qu'il n'y a PAS, et pourquoi ça ne gêne pas ici

Pas de microcontrôleur. Sur l'UNO Q, le STM32 porte les sept PWM servo, la
rampe à 50 Hz, le chien de garde, l'arrêt d'urgence et les butées. La
GenioBoard n'a que deux PWM matériels sur son connecteur 40 broches (broche
33 = PWM1, broche 32 = PWM2, plus deux en fonction alternée sur 36 et 37).

**Sans servos, la question ne se pose pas** : le programme tourne sans eux,
c'est son mode par défaut (`servos non pilotes (ajouter --servos)`). Si elle
revient un jour, la réponse est un PCA9685 sur l'I2C — 16 canaux de PWM
matériel — avec toute la logique de sécurité remontée dans Linux, ce qui est
précisément ce dont le STM32 protégeait.

---

## 4. Ce qui a été fait, et pourquoi c'est fait ainsi

### Lancer la démo

Sur la carte : double-clic sur **Bras robot**, puis **Lancer**. La fenêtre
d'options est réglée par défaut sur la configuration validée : portrait,
caméra USB trouvée seule, modèle de caméra reconnu seul, 3 fils MediaPipe,
rendu sur le GPU Mali, simulateur sur les petits cœurs, plein écran. Pendant
le démarrage (~15 s), un écran « Démarrage… » avec un compteur. **Quitter**
(en haut à droite) ou **Échap** arrête tout et ramène les options. Journaux :
`~/bras_genio.log` (programme) et `~/bras_genio_vue.log` (simulateur).

### Les deux caméras

`bras_main.py --camera` choisit le profil ; dans le lanceur, la liste
« Modèle de caméra », réglée sur **Automatique** par défaut (`364d:6204` →
nouvelle, sinon ancienne).

- **ancienne** (défaut de `bras_main.py`) : le comportement validé le 9/12,
  inchangé.
- **nouvelle** : les corrections écrites sur `main` pour l'IMX319, **reportées
  à la main** dans des fonctions à part (`regler_exposition_nouvelle`,
  `pas_exposition_nouvelle`, `plafond_pose`, `Main.reglages_camera`) — commits
  `main` 64595e3, 1b13d82, dae27bf. Réglages appliqués *après* l'ouverture
  (l'ouverture les efface), attente de chauffe, focus fixé à 200 (`--focus`),
  plafond de pose mesuré, relais du gain. Le lanceur y ajoute
  `--reglage pose_max=600`, réglage retenu contre le flou de bougé.

Relevé du 18/12 sur la GenioBoard, pièce sombre : caméra prête en 0,7 s,
**pose utile plafonnée à 1000** (comme sur l'UNO Q), gain en butée à 64,
luminosité 95 pour une cible de 112. Normal dans une pièce sombre : le gain
redescend sous un éclairage de salon. Si la main est perdue souvent, ajouter
de la lumière avant de toucher aux réglages.

L'image de la nouvelle caméra sort **tournée de 90°** selon la doc de `main`,
à corriger par le montage mécanique : sinon les axes du bras sont intervertis.

Installer ou réinstaller le bureau, depuis SSH :

```
cd ~/Controle_IA_bras_robot && git pull && ./installer_bureau_genio.sh
```

Sans `sudo` (il le demande lui-même pour `apt` et la connexion automatique).
Relançable sans risque ; `--retirer` enlève l'icône.

### Le navigateur : la question ouverte du départ, tranchée par la mesure

La fiche de départ espérait que Chromium dessinerait sur le GPU Mali pendant
que MediaPipe calcule sur le CPU. **C'était faux sur cette image**, et c'est
la mesure qui l'a montré :

1. **Firefox est un snap** (Chromium est absent). Un snap n'utilise pas les
   bibliothèques graphiques du système mais les siennes (Mesa), qui ne savent
   pas piloter le Mali par le pilote `kbase` d'ARM. `about:support` :
   `WebRender (Software)`, WebGL sur **llvmpipe**. Firefox prenait ~4,7
   cœurs, la détection passait de 12 à 36-42 ms : **inpilotable**.
2. Le snap tiers `mediatek-genio-g700-gpu-drivers-core24` branché sur
   `firefox:gpu-2404` : pire, Firefox bloque toute accélération
   (`GLXTEST_FAILED`) et le WebGL disparaît. Abandonné, rebranché sur
   `mesa-2404`.
3. **La bibliothèque Mali de MediaTek est installée à l'écart**, dans
   `/usr/lib/aarch64-linux-gnu/mt8188/lib` (`libEGL`, `libGLESv2`, `libgbm`),
   et le système ne connaît que Mesa (`50_mesa.json`). Avec
   `LD_LIBRARY_PATH` vers ce dossier, `eglinfo -B` répond **Mali-G57,
   OpenGL ES 3.2**, y compris pour Wayland.
4. `cog` (WPE) n'est pas dans Ubuntu 24.04. **WebKitGTK** (Epiphany, puis
   notre `genio_vue.py`) charge ces bibliothèques, à condition de
   **désactiver le bac à sable de WebKit**
   (`WEBKIT_DISABLE_SANDBOX_THIS_IS_DANGEROUS=1`) : sinon le processus de page
   ne voit ni `/dev/mali0` ni `/sys/module/mali_kbase` et plante en boucle
   (`EGL_NOT_INITIALIZED`). Acceptable ici : la page est locale.
5. **`taskset -c 0-5`** sur le navigateur : sans lui, le processus de page
   prend les A78 et MediaPipe se retrouve sur les A55 (détection 20-22 ms) ;
   avec lui, 15-16 ms.

`genio_vue.py` fait tout cela par programme, en plein écran d'emblée.

### La calibration attend la page

Par le lanceur, `bras_main.py` met ~15 s à démarrer (MediaPipe, caméra) avant
que le serveur réponde. La calibration commençait avant que le simulateur
s'affiche : consignes invisibles, `main non detectee`, arrêt. Le lanceur passe
donc `--attendre-page 90` : la calibration attend la première demande
`etat?apres=N` de la page, qu'elle n'émet qu'une fois sa scène construite.

---

## 5. Les chiffres

Main devant la caméra, programme **relancé** avant chaque mesure de cadence
(voir le piège 8 au §7). Démo complète = simulateur affiché sur la carte
(WebKit sur le Mali, simulateur sur les A55), 3 fils MediaPipe.

### Avec la nouvelle caméra (InnoMaker IMX319), 18/12 — chiffres à annoncer

| | UNO Q (A53) | **GenioBoard, démo complète** |
|---|---|---|
| cadence | 16,9 img/s | **59,6 img/s** (plafond de la caméra) |
| tour | — | **15,6-16,4 ms** |
| détection MediaPipe | 43 ms | **12,3-12,7 ms** |
| cinématique + collisions | — | **2,3-2,6 ms** |
| âge de l'image | 19 ms | **29 ms** |
| simulateur | sur un PC à part | **sur la carte** |

UNO Q : relevé de la session UNO Q, `claude/camera-innomaker-reglages.md`
(16/12). GenioBoard : un lancement, pièce sombre (gain en butée), deux
bilans — **à confirmer par un second lancement** avant de l'imprimer.

**La GenioBoard fait tourner la démo complète, simulateur affiché sur la
carte elle-même, à 3,5 fois la cadence de l'UNO Q**, détection 3,4 fois plus
rapide. La cadence est désormais plafonnée par la caméra (60 img/s), plus par
le calcul.

À surveiller : un autre lancement du 18/12 (2 fils) a donné un âge d'image de
**63-73 ms**, non expliqué — peut-être un recalage d'exposition en cours. Une
mesure de plus tranchera.

### Avec l'ancienne caméra (Arducam IMX462), 9/12

| | UNO Q (A53) | Genio, sans navigateur | Genio, Firefox (CPU) | Genio, WebKit sur Mali + `taskset` |
|---|---|---|---|---|
| cadence | 15 img/s | 59,5 img/s | inpilotable | 46,7 img/s |
| tour | 76 ms | 15-17 ms | 48-54 ms | 20-21 ms |
| détection MediaPipe | 58-61 ms | 12-13 ms | 36-42 ms | 15-16 ms |
| cinématique + collisions | 11-13 ms | 2,4 ms | 8-9 ms | 3,5-4 ms |
| simulateur | sur un PC à part | — | sur la carte | sur la carte |

### Fils MediaPipe : réaccordés le 18/12, on garde 3

Banc `fils_detection.py` (une seule image, MediaPipe seul, nouvelle caméra) :

| fils | sur les 8 cœurs | sur les deux A78 (`taskset -c 6,7`) |
|---|---|---|
| défaut (1) | 30,5 ms | 16,1 ms |
| 1 | 28,5 ms | 16,4 ms |
| 2 | 20,0 ms | **9,9 ms** |
| 3 | 19,3 ms | 50,9 ms |
| 4 | 16,6 ms | 59,1 ms |
| 6 | 15,5 ms | — |
| 8 | 14,8 ms | — |

- **Plus de fils que de cœurs : catastrophe** (3 fils sur 2 cœurs : 50,9 ms).
  Les fils de calcul s'attendent activement et se volent le processeur.
- Sans consigne, le système place volontiers MediaPipe sur un A55 (30,5 ms
  en libre contre 16,1 ms sur un A78).
- **Mais en démo réelle, 2 et 3 fils se valent** : détection 11,6-14,1 ms
  avec 2 fils, 12,3-12,7 ms avec 3. L'avantage du banc ne se retrouve pas.
  Cantonner tout `bras_main.py` aux A78 (`taskset -a -p -c 6,7`) n'apporte
  rien de net non plus.
- **Décision : 3 fils**, le réglage déjà validé. Rien ne justifie d'y toucher.

Le NPU n'est **pas** utilisé par MediaPipe en Python. Le faire demanderait
NeuroPilot (non préinstallé) et une conversion des modèles : un chantier, pas
un réglage. À ne pas promettre. Et il ne servirait pas l'affichage.

---

## 6. Le dépôt

`https://github.com/Nilao18/Controle_IA_bras_robot.git`, branche `genio`.

| fichier | rôle |
|---|---|
| `bras_main.py` | programme principal : capture, détection, mapping, lissage, envoi |
| `bras_ik.py` | cinématique directe (`fk`) et inverse (`ik_toutes`) |
| `bras_collision.py` | modèle de collisions, `verifier` et `verifier_sol` |
| `bras_viewer.py` | serveur HTTP du simulateur (long-poll `/etat?apres=N`) |
| `viewer/index.html` | la page du simulateur (paysage ou portrait) |
| `genio_lanceur.py` | **fenêtre d'options et bouton Lancer** (Python du système, GTK 4) |
| `genio_vue.py` | **le simulateur en plein écran** (WebKit 6.0, GPU Mali) |
| `installer_bureau_genio.sh` | **icône, écran jamais éteint, connexion automatique** |
| `sonder_carte.py` | relevé d'une carte neuve |
| `sonder_affichage.py` | relevé des capacités d'affichage |
| `fils_detection.py` | banc de mesure des fils MediaPipe |
| `calibrer_objectif.py` | calibration optique au damier |
| `bridgetest/sketch/sketch.ino` | firmware STM32 — **sans objet ici** |

Deux interpréteurs : `bras_main.py` tourne dans `~/hand_env` (mediapipe
0.10.18, numpy 1.26.4, **opencv-contrib-python 4.11.0.86** — sans version
fixée, `pip` prend un OpenCV qui exige numpy 2 et casse MediaPipe) ; le
lanceur et le simulateur tournent avec `/usr/bin/python3`, qui a GTK 4 et
WebKit 6.0.

### Drapeaux de `bras_main.py`

| drapeau | effet |
|---|---|
| `--serveur` | sert le simulateur |
| `--sans-ecran` | pas de fenêtre OpenCV (c'est ce qu'on veut ici) |
| `--portrait` / `--paysage` | disposition de la page ; sans drapeau, elle suit l'écran |
| `--attendre-page S` | la calibration attend, au plus S s, que la page soit affichée |
| `--camera ancienne\|nouvelle` | profil de caméra (§4) ; `ancienne` par défaut |
| `--focus N` | mise au point fixe de la nouvelle caméra (200 par défaut) |
| `--fenetre` | fenêtre plutôt que plein écran (retour OpenCV) |
| `--reglage CLE=VALEUR` | force un réglage après les molettes, répétable |
| `--fils N` | fils laissés à MediaPipe |
| `--defauts` | ignorer les réglages sauvegardés |
| `--servos` | piloter les servos — **ne pas utiliser ici** |
| `--device N` | numéro de `/dev/videoN` |

---

## 6 bis. Le trieur de composants (27/12)

Copié depuis `main` (`7f4a0f6`) à la demande de Quentin, fichier par fichier,
sans fusion. Aucun fichier de la démo du bras n'est modifié.
**Pas encore essayé sur la carte.**

- `trieur_*.py`, `series_wurth.csv`, `cartes_wurth.txt` : identiques à `main`.
- `genio_trieur.py` : fenêtre avec choix de la caméra et de l'affichage.
- `installer_trieur_genio.sh` : Tesseract, `~/trieur_env` (à part, pour ne
  rien changer à `hand_env`), icône **Trieur de composants**. `--retirer`
  enlève tout.
- À copier depuis l'UNO Q, hors dépôt : `~/trieur.onnx`,
  `~/config_trieur.json`, `~/dataset_trieur/_seuils.json`.
- Journal : `~/trieur_genio.log`.
- La cadence restera plafonnée à environ 4,2 images/s : c'est la caméra en
  2048 × 1536, pas le calcul.

---

## 7. Méthode — elle a été payée cher

**Tout diagnostic raisonné de ce projet s'est révélé faux.** Cinq pour une
saccade, huit pour des collisions, trois pour une taille d'écran — et sur la
GenioBoard encore : le GPU « désactivé » (il était chargé), Chromium « sur le
GPU » (il n'y avait que Firefox, et en logiciel). Seule l'instrumentation a
tranché, et chaque fois elle a désigné autre chose que le raisonnement.

Pièges déjà rencontrés, à ne pas refaire :

1. **Chronométrer avec le cache chaud.** 300 appels sur la *même* pose
   donnaient 1 ms pour un bloc qui en coûtait 10 sur la carte.
2. **Un compteur sous-échantillonné n'est pas un compteur.** Une surveillance
   qui tournait une image sur six annonçait 29 incidents pour 175 réels.
3. **Un réglage en nombre d'images change de sens quand la cadence bouge.**
   Tout exprimer en secondes ou en millimètres.
4. **Comparer les réglages effectifs avant d'accuser le dernier correctif.**
   Un réglage sauvegardé vieux de plusieurs semaines écrasait un défaut neuf.
5. **La machine de développement est ~8× plus rapide que la carte.** Ne jamais
   transposer un chronométrage sans le dire.
6. **Rendre et regarder.** Deux défauts de mise en page n'ont été vus qu'en
   produisant l'image et en l'ouvrant, jamais en relisant le code. La
   disposition portrait et le lanceur ont été rendus ainsi (navigateur sans
   tête, écran virtuel 1080×1920) avant d'aller sur la carte.
7. **Un raisonnement circulaire se déguise en mesure.** `getWindowImageRect`
   rend la taille de l'image affichée, pas de la fenêtre : s'en servir pour
   choisir la taille de l'image verrouillait tout sur la valeur de départ.
8. **`img/s` du bilan est une moyenne depuis le lancement** (`n/dt`, `t0` au
   démarrage), pas la cadence du moment. Il est resté à 33,6 alors que le tour
   passait de 35 à 21 ms. Pour comparer deux configurations : relancer le
   programme, ou lire le **tour**, qui, lui, est récent.
9. **Un lien réseau actif n'est pas un lien qui marche.** Un câble abîmé
   faisait négocier **10 Mbit/s** ; à cette vitesse la carte **n'émet plus
   rien** (TX figé, RX normal) : pas de DHCP, pas d'adresse. `ethtool end0`
   (`Link partner advertised`) et deux `ip -s link` à 30 s d'écart l'ont
   montré. Sur un salon : un bon câble, ou pas de réseau.
10. **Un outil plus récent n'est pas meilleur.** `fastboot` 37 bloque là où
    34.0.4 passe (§3).

---

## 8. Docs du projet, selon le sujet

| doc | quand |
|---|---|
| `but et description du projet` | cadre général |
| `claude/genioboard-portage.md` | **le portage GenioBoard : pièges, choix, chiffres** |
| `claude/bureau-et-demarrage.md` | bureau, icônes, démarrage (UNO Q et GenioBoard) |
| `claude/retour-hdmi.md` | affichage, Qt, taille d'écran, molettes (UNO Q) |
| `claude/chaine-de-pilotage-latence-et-fluidite.md` | cadence, latence, saccade |
| `claude/calibration-optique.md` | distorsion, déprojection, damier |
| `claude/collisions-ordre-des-operations.md` | collisions, lissage |
| `claude/bras-geometrie-et-convention-servo.md` | repères, butées, convention |
| `claude/servos-et-alimentation.md` | servos, tension, courant |
| `claude/carte-puissance-architecture.md` | la carte de puissance UNO Q |

### Pistes ouvertes, aucune engagée

- Confirmer les chiffres de la nouvelle caméra (§5) par un second lancement,
  et l'âge d'image de 63-73 ms vu une fois.
- La piste NPU (NeuroPilot) : chantier, à ne pas promettre.

Faits depuis le 11/12 : écran de démarrage, polices locales (affichage sans
Internet vérifié sur la carte), bouton Quitter, profils de caméra, **carte
figée** (ci-dessous), fils MediaPipe réaccordés (§5 : on garde 3).

### Mises à jour : la carte est figée (18/12)

`unattended-upgrade` était actif et s'est lancé seul six fois le 9/12 en
pleine séance, puis le 10/12 (`/var/log/apt/history.log`). Une mise à jour
peut toucher la bibliothèque Mali ou WebKit, dont dépend le simulateur sur le
GPU. Décision de Quentin : figer. `installer_bureau_genio.sh` coupe
`20auto-upgrades`, `apt-daily`, `apt-daily-upgrade`, `unattended-upgrades`,
masque la fenêtre « Logiciels à mettre à jour » et met les snaps en attente.
Appliqué sur la carte le 18/12. Pour mettre à jour un jour : le faire exprès
(`--reactiver-maj` remet les réglages d'Ubuntu), puis revérifier que le
simulateur tourne toujours sur le Mali : fluidité à l'écran, et tour du
bilan autour de 20 ms (§5).
