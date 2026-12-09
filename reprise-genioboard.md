# Fichier de reprise — portage sur Grinn GenioBoard

À coller en début de nouvelle conversation. Établi le 9 décembre 2026.

**Mission unique de cette session : faire tourner le simulateur du bras sur
la Grinn GenioBoard, caméra USB en entrée, simulateur en plein écran sur le
HDMI. Sans servos, sans STM32.**

**L'état du code est GELÉ** au 9 décembre 2026, branche `genio`, commit
`4f98c90`. Les travaux sur le bras continuent en parallèle sur l'UNO Q et ne
doivent pas l'atteindre ; rien d'ici ne remonte dans `main`. Voir §2, c'est
une contrainte et non une préférence.

La seule adaptation prévue : afficher le simulateur sur le HDMI plutôt que
dans un navigateur sur une autre machine. **Tout le reste, on n'y touche
pas.**

---

## 1. Le projet, en bref

Démonstrateur commercial pour Würth Elektronik : un bras robotique 5 axes
piloté à la main par MediaPipe. Montrer aux commerciaux que l'IA embarquée
tourne sur de petits processeurs.

Aujourd'hui il tourne sur une **Arduino UNO Q** — Qualcomm QRB2210, quatre
Cortex-A53, Debian aarch64 — avec un STM32U585 qui pilote les servos.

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
- Quentin est ingénieur en électronique, systèmes embarqués. Aller droit aux
  arbitrages.

---

## 2. L'état gelé, et pourquoi rien ne doit le bouger

**Ce qui part sur la GenioBoard est l'état du simulateur validé le
9 décembre 2026, et il ne bouge plus.** Les travaux sur le bras se
poursuivent en parallèle sur l'UNO Q — butées, câblage, démo B — et ils n'ont
pas à atteindre cette version. L'inverse non plus.

| | |
|---|---|
| Dépôt | `https://github.com/Nilao18/Controle_IA_bras_robot.git` |
| Branche | **`genio`**, déjà créée et poussée |
| Commit de départ | **`4f98c90`** — « sonder_carte.py : ce qu'il faut a une carte neuve » |

L'empreinte du commit est le vrai point fixe : elle ne peut pas bouger. Une
étiquette avait été créée en plus, mais sa poussée est refusée en 403 par les
identifiants de session ; Quentin peut la poser depuis sa machine s'il la
veut visible sur GitHub :

```
git tag -a simu-genio-2026-12-09 4f98c90 -m "etat du simu pour GenioBoard"
git push origin simu-genio-2026-12-09
```

### Les trois règles

**Jamais de `rebase` ni de `merge` depuis `main` vers `genio`.** C'est la
règle principale et elle est contre-intuitive : d'habitude on rapatrie les
correctifs. Ici non — l'état est gelé exprès. Un correctif de `main` qui
paraîtrait utile se discute avec Quentin et se reporte à la main, un par un.

**Jamais de poussée sur `main` depuis cette session.** Trois sessions
travaillent sur ce dépôt : celle-ci, le bras/UNO Q, la carte de puissance.
Vérifier `git branch --show-current` avant chaque poussée.

**Ce qui est fait sur `genio` reste sur `genio`.** Aucune remontée vers `main`
sans que Quentin l'ait demandée explicitement.

### Attacher le dépôt en écriture, dès le début

Une session neuve n'a aucun dépôt attaché. En lecture, un dépôt public passe
par le proxy Git sans identifiants : on clone mais on ne pousse pas.

```
add_repo(owner="Nilao18", repo="Controle_IA_bras_robot", access="push")
```

puis cloner, puis `register_repo_root`, puis :

```
git checkout genio
```

**Ne pas vérifier le dépôt avant** d'appeler `add_repo` (pas de `curl`, pas de
`gh repo view`) : un dépôt privé renvoie 404 sans identifiants, et cette
fausse erreur fait renoncer à tort.

### Les réglages sauvegardés

`~/bras_molettes.json` vit dans le dossier personnel de chaque carte : les
deux machines ne se marcheront pas dessus. Mais **ce fichier écrase les
défauts du code au démarrage**. Le programme nomme désormais les écarts
(`ecarts au code : ...`) — les lire, ce piège a déjà coûté deux fois.

## 3. La carte

Fiche technique : *Grinn GenioBoard – Edge AI SBC*, rév. 1.18, octobre 2026.

| | |
|---|---|
| SoM | GenioSOM-510 (2× A78 + 4× A55) ou **GenioSOM-700 (4× A78 + 2× A55)** — à confirmer, c'est écrit sur le module |
| Mémoire | 4 Go RAM, 16 Go eMMC |
| OS | build Yocto maison ou **Ubuntu** — prendre Ubuntu, les roues `pip` aarch64 s'y installent sans histoire |
| Démarrage | **eMMC uniquement**, flashé par USB-C avec `genio-flash` (AIoT Tools) |
| Vidéo | HDMI pleine taille jusqu'à 4K60, DisplayPort 1.4 |
| USB | 2× USB-A 3.0, 2× USB-A 2.0, USB-C debug + alimentation |
| Caméra | 2× MIPI CSI 4 voies — **mais on utilise la caméra USB existante** |
| GPIO | 40 broches compatibles HAT, 3,3 V |
| Extension | M.2 M-key PCIe Gen2 x1 pour accélérateur ; option DEEPX DX-M1, 25 TOPS |
| Console | `/dev/ttyACMx` 115200 (boot ROM) et `/dev/ttyUSBx` **921600** (Linux/U-Boot) |

### Flasher

Maintenir **DOWNLOAD**, appuyer-relâcher **RESET**, garder DOWNLOAD jusqu'au
message d'effacement de `mmc0`.

### Avertissements de la fiche, à ne pas découvrir à la dure

- **Alimentation USB-C PD obligatoire.** Du 5 V par un câble USB-A vers USB-C,
  sans négociation PD, donne une alimentation insuffisante : instabilité et
  périphériques qui ne marchent qu'à moitié. 60 W recommandé, ~6 W typique.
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

**Sans servos, la question ne se pose pas** : le programme tourne déjà sans
eux, c'est son mode par défaut (`servos non pilotes (ajouter --servos)`).
Si elle revient un jour, la réponse est un PCA9685 sur l'I2C — 16 canaux de
PWM matériel — avec toute la logique de sécurité remontée dans Linux, ce qui
est précisément ce dont le STM32 protégeait.

---

## 4. Ce qu'il y a à faire : installer, pas écrire

Le simulateur est déjà une page web servie par `bras_viewer.py`. Donc :

```
python3 bras_main.py --serveur --sans-ecran
chromium --kiosk http://localhost:8080
```

`--serveur` sert le simulateur ; `--sans-ecran` empêche la fenêtre OpenCV du
retour caméra de disputer l'écran au navigateur. **Zéro ligne de code à
écrire** pour la première mise en route.

### Le navigateur coûte-t-il trop cher ? — à mesurer, pas à débattre

C'est la question ouverte de ce portage, et Quentin l'a posée d'emblée. Sur
l'UNO Q le navigateur tournait sur son PC : son coût n'a jamais pesé sur la
carte. Ici il tournerait sur la carte, à côté de MediaPipe.

Deux raisons de penser que c'est moins grave que l'intuition le dit :
Chromium compose sur le **GPU Mali** tandis que MediaPipe infère sur le
**CPU** — ils ne se disputent pas la même ressource, contrairement à notre
fenêtre OpenCV qui est entièrement CPU. Et le JPEG que la page décode à
chaque image ne fait que 400 px de large (`vue_largeur`), pas 640.

**La mesure qui tranche**, deux minutes :

```
python3 bras_main.py --serveur --sans-ecran      # noter img/s, navigateur ferme
# puis ouvrir chromium --kiosk http://localhost:8080 et renoter img/s
```

Si `img/s` ne bouge pas ou perd une image ou deux, le débat est clos.

**L'échelle de repli, dans l'ordre du moins cher au plus cher** — ne descendre
d'un cran que si la mesure l'exige :

1. **Alléger ce que la page reçoit** : `--reglage periode_vue_s=0.08` publie
   deux fois moins souvent, `--reglage vue_largeur=320` envoie un JPEG plus
   petit. Les deux sont des réglages, aucune ligne de code.
2. **Un navigateur plus léger que Chromium** : un kiosque WebKit — `cog`,
   `wpe`, ou `epiphany-browser` — pour la même page, sans l'appareil de
   Chromium autour.
3. **Redessiner le simulateur en natif** dans la fenêtre OpenCV, qui existe
   déjà et coûte 20 à 35 ms. Mais il faut reporter tout le rendu du bras,
   aujourd'hui en HTML et JavaScript (`viewer/index.html`), vers Python : des
   jours de travail et un second rendu à maintenir ensuite. **Dernier
   recours**, et seulement si les deux premiers crans ont échoué.

### Dans l'ordre

1. **Flasher Ubuntu** (voir §3).
2. **Relever** ce qu'il y a : `python3 sonder_carte.py`, déjà dans le dépôt.
   Il donne l'architecture, la version de Python, les paquets manquants, les
   grappes de cœurs et leur fréquence, le serveur graphique, le navigateur —
   et il **lit une image** sur chaque `/dev/video` au lieu de se contenter de
   leur existence. Sur l'UNO Q, six nœuds vidéo étaient offerts pour deux
   caméras : les codecs matériels s'ouvrent et ne filment rien.
3. **Installer** :
   ```
   python3 -m venv ~/hand_env && source ~/hand_env/bin/activate
   pip install mediapipe==0.10.18 numpy==1.26.4 opencv-contrib-python
   ```
   Versions éprouvées sur l'UNO Q. Si `pip` refuse, c'est la version de
   Python d'Ubuntu qui n'est pas couverte par les roues MediaPipe — le
   message ressemble alors à une panne de réseau et n'en est pas une.
4. **Lancer**, calibrer, mesurer.

---

## 5. Ce qu'il faut mesurer, et pourquoi

Le bilan périodique du terminal décompose chaque tour. Sur l'UNO Q, l'état de
référence au 5 décembre 2026 :

| | UNO Q (Cortex-A53) |
|---|---|
| cadence | 15 img/s |
| tour | 76 ms |
| détection MediaPipe | **58-61 ms** |
| cinématique + collisions | 11-13 ms |
| fils MediaPipe | 3 (`--fils`) |
| latence main → bras | 134 ms |

**La détection fait les trois quarts du budget**, et le modèle est déjà le
plus léger (`model_complexity=0`). C'est donc elle qu'il faut chronométrer sur
la GenioBoard. `fils_detection.py`, dans le dépôt, mesure le coût d'une
détection selon le nombre de fils, sur une seule image gardée — sans quoi on
comparerait des poses de main différentes plutôt que des réglages.

**`--fils` est à réaccorder**, pas à reprendre. L'équilibre change : le Genio
700 a quatre A78 et deux A55, l'UNO Q quatre A53 identiques. Trois fils
avaient été retenus pour laisser un cœur à la capture et à la vue.

Le NPU n'est **pas** utilisé par MediaPipe en Python. Le faire demanderait
NeuroPilot et une conversion des modèles : un chantier, pas un réglage. À ne
pas promettre.

---

## 6. Le dépôt

`https://github.com/Nilao18/Controle_IA_bras_robot.git`

| fichier | rôle |
|---|---|
| `bras_main.py` | programme principal : capture, détection, mapping, lissage, envoi |
| `bras_ik.py` | cinématique directe (`fk`) et inverse (`ik_toutes`) |
| `bras_collision.py` | modèle de collisions, `verifier` et `verifier_sol` |
| `bras_viewer.py` | serveur HTTP du simulateur (long-poll `/etat?apres=N`) |
| `viewer/index.html` | la page du simulateur |
| `sonder_carte.py` | **relevé d'une carte neuve — commencer par là** |
| `sonder_affichage.py` | relevé des capacités d'affichage |
| `fils_detection.py` | banc de mesure des fils MediaPipe |
| `calibrer_objectif.py` | calibration optique au damier |
| `bridgetest/sketch/sketch.ino` | firmware STM32 — **sans objet ici** |

### Drapeaux

| drapeau | effet |
|---|---|
| `--serveur` | sert le simulateur et son navigateur |
| `--sans-ecran` | pas de fenêtre OpenCV (c'est ce qu'on veut ici) |
| `--fenetre` | fenêtre plutôt que plein écran |
| `--reglage CLE=VALEUR` | force un réglage après les molettes, répétable |
| `--fils N` | fils laissés à MediaPipe |
| `--defauts` | ignorer les réglages sauvegardés |
| `--servos` | piloter les servos — **ne pas utiliser ici** |
| `--device N` | numéro de `/dev/videoN` |

---

## 7. Méthode — elle a été payée cher

**Tout diagnostic raisonné de ce projet s'est révélé faux.** Cinq pour une
saccade, huit pour des collisions, trois pour une taille d'écran. Seule
l'instrumentation a tranché, et chaque fois elle a désigné autre chose que le
raisonnement.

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
   produisant l'image et en l'ouvrant, jamais en relisant le code.
7. **Un raisonnement circulaire se déguise en mesure.** `getWindowImageRect`
   rend la taille de l'image affichée, pas de la fenêtre : s'en servir pour
   choisir la taille de l'image verrouillait tout sur la valeur de départ.

---

## 8. Docs du projet, selon le sujet

| doc | quand |
|---|---|
| `but et description du projet` | cadre général |
| `claude/retour-hdmi.md` | affichage, Qt, taille d'écran, molettes |
| `claude/chaine-de-pilotage-latence-et-fluidite.md` | cadence, latence, saccade |
| `claude/calibration-optique.md` | distorsion, déprojection, damier |
| `claude/collisions-ordre-des-operations.md` | collisions, lissage |
| `claude/bras-geometrie-et-convention-servo.md` | repères, butées, convention |
| `claude/servos-et-alimentation.md` | servos, tension, courant |
| `claude/carte-puissance-architecture.md` | la carte de puissance UNO Q |
| `claude/bureau-et-demarrage.md` | bureau, icônes, démarrage automatique |

Le `claude/retour-hdmi.md` est le plus utile ici : il contient tout ce qu'on a
appris sur l'affichage, dont le fait qu'une icône de bureau n'hérite pas du
venv et doit nommer l'interpréteur par son chemin absolu.
