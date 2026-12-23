/*
 * Bras 5 axes + pince - interface servo du STM32
 *
 * Le Linux de la carte calcule les angles, le STM32 les applique. Le MCU
 * garde la main sur quatre choses que le Linux ne peut pas franchir :
 *   - les butees materielles, en dur ci-dessous ;
 *   - la vitesse maximale, par rampe ;
 *   - la coupure si le Linux cesse de parler (watchdog) ;
 *   - l'alimentation des rails servo elle-meme (EN_CMD).
 *
 * Methodes exposees sur le Bridge :
 *   set_angles(base, epaule, coude, inclinaison, rotation)  -> bool
 *   set_pince(angle)                                        -> bool
 *   rearmer()                                               -> bool
 *   en_arret()                                              -> bool
 *   prise()                                                 -> bool
 *   get_angle(index)                                        -> float
 *   relacher()                                              -> bool
 *   ping()                                                  -> String
 *
 * Les angles sont des angles servo en degres, 0 a 180. L'ordre est celui de
 * bras_params.json.
 *
 * LA PINCE EST AUSSI UN ANGLE SERVO, mais son sens a ete releve sur le bras
 * le 22 decembre 2026 et c'est L'INVERSE de ce qui etait suppose ici :
 *
 *     20 deg -> 43 mm, ouverture maximale sure
 *    170 deg ->  2 mm, fermeture maximale
 *
 * Sous 20 degres LES MORS SORTENT DE LEUR ENGRENAGE et la pince se demonte :
 * d'ou BUTEE_MIN[IDX_PINCE] = 20, et non 0. Plus l'angle monte, plus la
 * pince serre - c'est ce qui dicte le sens de la comparaison du capteur de
 * prise, voir la rampe.
 *
 * L'inclinaison du poignet porte DEUX servos, le premier s'etant revele trop
 * faible. Ce n'est pas un degre de liberte de plus : c'est le meme joint, et
 * le Linux continue donc d'envoyer cinq angles. Le second servo est derive
 * ici, en miroir - voir ecrire_jumeau().
 */

#include <stdint.h>
#include <Arduino_RouterBridge.h>

/* Arduino_HardwareServo, et NON la bibliotheque Servo generique.
 *
 * Servo genere les impulsions en logiciel, sur un compteur. Mesure au banc :
 * les servos vibrent a l'arret, et l'intensite suit la cadence du trafic RPC
 * - rien a 0 appel par seconde, nette a 20, forte a 80. Le transport vole du
 * temps au moment ou le creneau devrait se terminer, et la largeur bouge.
 *
 * La documentation de l'UNO Q recommande explicitement cette bibliotheque a
 * la place : les impulsions sortent des timers materiels du STM32, donc elles
 * sont autonomes, insensibles a la charge et ne consomment aucun temps
 * processeur. L'API est identique a celle de Servo, et ses bornes par defaut
 * - SERVO_MIN_US 500, SERVO_MAX_US 2500, periode 20 ms - sont exactement
 * celles que ce sketch utilisait deja.
 *
 * Elle s'installe par : arduino-cli lib install Arduino_HardwareServo
 */
#include <Arduino_HardwareServo.h>

/* Couche basse de la meme bibliotheque, pour choisir la FREQUENCE DE TRAME.
 *
 * HardwareServo fixe la periode a 20 000 us, soit 50 Hz. Or le servo ne lit
 * qu'une largeur par trame : a 80 deg/s il recoit 1,6 degre d'un coup, soit
 * 18 us, presque quatre fois sa zone morte. Il bouge, il attend, il bouge -
 * c'est l'escalier que l'on percoit, et aucune cadence de rampe n'y change
 * rien puisque la limite est la trame elle-meme. La rampe tourne deja a
 * 183 Hz, mesure faite.
 *
 * `_hwservo_pwm_set_pulse_us` prend la periode en parametre. On garde donc
 * attach() pour configurer la broche, et on ecrit soi-meme a la periode
 * voulue. periode_trame() la regle a chaud, pour comparer sans reflasher.
 *
 * PRUDENCE : le MG90S est analogique et concu pour 50 Hz. 100 Hz passe
 * couramment, au-dela c'est a verifier - a l'oreille, et en touchant le
 * servo pour voir s'il chauffe. En cas de doute, revenir a 20 000.
 */
#if __has_include(<HardwareServo_api.h>)
  #include <HardwareServo_api.h>
#else
  extern uint8_t _hwservo_get_pwm_index(pin_size_t pinNumber);
  extern int _hwservo_pwm_set_pulse_us(uint8_t index, uint32_t period_us,
                                       uint32_t pulse_us);
#endif

#define NB_AXES 6          // 5 axes + pince - DEGRES DE LIBERTE, pas servos
#define IDX_PINCE 5
#define IDX_INCL 3         // l'axe qui porte les deux servos

// broches PWM de l'UNO Q : D3 D5 D6 D9 D10 D11
static const int BROCHE[NB_AXES] = { 3, 5, 6, 9, 10, 11 };

/* Septieme servo : le second de l'inclinaison, J502 sur la carte.
 *
 * Il est sur D2, et D2 n'est pas une broche PWM de l'UNO Q - les six sont
 * celles ci-dessus. Aucune autre broche n'aurait fait mieux : la carte
 * expose exactement six PWM materiels et le montage en miroir demande sept
 * signaux distincts. Il n'existe donc pas de 7eme broche a viser, et c'est
 * au firmware de produire cette impulsion sans canal materiel.
 *
 * `Servo` s'en charge seule : MESURE FAITE, banc bridgetest/test_d2, le
 * 4 decembre 2026. D2 rend la largeur demandee, exactement comme D3 qui est
 * une vraie broche PWM.
 *
 *   consigne   D2        D3
 *   1000 us    1016 us   1015 us
 *   1500 us    1516 us   1526 us
 *   2000 us    2023 us   2027 us
 *
 * La bibliotheque bascule donc les broches depuis une interruption de timer,
 * et non par un canal attache a la broche : n'importe quel GPIO convient, et
 * il n'y a pas d'impulsion a ecrire a la main.
 *
 * Les deux ecarts du releve ne genent pas. Les +16 a +27 us sont constants et
 * non proportionnels, et identiques sur les deux broches : c'est la latence
 * de la scrutation du banc, pas le signal. La periode mesuree, 20,29 ms au
 * lieu de 20, est la trame de la bibliotheque a 1,4 % pres - les servos
 * acceptent largement de 40 a 60 Hz.
 *
 * Ce qui compte pour le miroir : les deux voies passent par la MEME
 * bibliotheque et la meme base de temps, donc tout ecart s'applique a
 * l'identique aux deux servos du joint. La somme des deux largeurs reste
 * constante et l'equilibre tient.
 */
static const int BROCHE_JUMEAU = 2;

/* EN_CMD : activation commune des six rails servo, sur D4.
 *
 * Jusqu'ici les rails restaient alimentes en permanence et seul le signal
 * disparaissait au relachement. Un servo sous tension sans signal est mou
 * mais consomme, et surtout le bras restait sous puissance quand le Linux se
 * taisait. La carte ajoute cette commande : un seul fil coupe les six rails.
 *
 * Au repos la carte s'en charge seule. R801, 10 kohm, tire la ligne a la
 * masse : tant que le STM32 n'a pas configure sa broche - demarrage, reset,
 * televersement - la ligne est en haute impedance et les rails restent
 * coupes. On n'a donc rien a faire pour que l'etat sur soit l'etat par
 * defaut, ce qui est le bon sens d'un tel signal.
 *
 * L'ORDRE compte, dans les deux sens :
 *
 *   a l'activation on attache d'abord les servos, puis on alimente. Les
 *   impulsions existent donc des le premier instant ou le servo est
 *   alimente, et il ne part pas rejoindre une position par defaut. Les
 *   signaux traversent les isolateurs, dont le cote isole est alimente par
 *   l'UNO Q et non par les rails : ils sont la avant la puissance.
 *
 *   a la coupure on coupe d'abord, puis on detache. L'inverse laisserait un
 *   instant les servos alimentes sans consigne.
 */
static const int BROCHE_EN_CMD = 4;

/* Bouton d'arret, sur D7. Contact NORMALEMENT FERME vers la masse, tire au
 * 3,3 V par R804 : D7 a 1 signifie arret, qu'on ait appuye ou que le fil
 * soit coupe. Le repli est donc du bon cote, et c'est pour cela que le
 * contact est NF et non NO.
 *
 * La broche est declaree en simple entree et non en entree tiree : R804 fait
 * ce travail, et un tirage interne en parallele ne ferait que brouiller le
 * raisonnement sur les valeurs.
 *
 * Le reamorcage est DELIBERE : relacher le bouton ne suffit pas, il faut un
 * appel a rearmer() depuis le Linux. Sans cela le bras repartirait de
 * lui-meme des que le contact se referme, ce qui surprendrait la main qui
 * vient de l'arreter. Le relachement doit en outre etre stable, faute de
 * quoi un rebond du contact autoriserait le reamorcage.
 *
 * CE QU'UN ARRET NE PEUT PAS EVITER. Les rails coupes, les servos sont mous
 * et le bras tombe sous son poids. Or il n'y a aucun retour de position : au
 * reamorcage, le MCU croit toujours le bras ou il l'avait laisse, et la rampe
 * part donc d'une position fausse. Le rattrapage est inevitable sans capteur.
 * Voir REPRISE_LENTE_MS, qui en limite la violence.
 */
static const int BROCHE_ARRET = 7;
static const unsigned long RELACHE_STABLE_MS = 100;

/* Reprise lente apres toute remise sous tension des servos.
 *
 * Le probleme n'est pas propre au bouton : le watchdog relache aussi, et le
 * bras tombe aussi. Dans les deux cas le MCU reprend avec un `courant` qui
 * ne dit plus ou est le bras, et le premier ordre recu demande un grand
 * deplacement depuis une position fausse. La rampe, qui lisse pourtant bien
 * les mouvements ordinaires, ne protege de rien ici : elle calcule son
 * freinage depuis ce meme `courant` errone.
 *
 * On bride donc vitesse et acceleration pendant un court instant apres
 * chaque attachement - reamorcage, watchdog, premier demarrage. Le
 * rattrapage a lieu quand meme, mais lentement, et une main posee sur le
 * bras a le temps de l'accompagner.
 *
 * Le bridage est pose dans attacher(), et non dans rearmer(), parce qu'il
 * doit couvrir les trois cas et pas seulement le bouton.
 */
static const unsigned long REPRISE_LENTE_MS = 1500;
static const float REPRISE_FACTEUR = 0.25f;

/* Capteur de prise, sur D8. Micro-interrupteur NORMALEMENT FERME lu a
 * travers un optocoupleur, rappel de 10 kohm vers le 3,3 V :
 *
 *   D8 a 0 : contact ferme, aucun objet saisi ;
 *   D8 a 1 : objet en contact, OU fil coupe - dans les deux cas la pince
 *            arrete de serrer.
 *
 * La regle appliquee est litteralement celle-la : tant que le contact est
 * la, la pince peut S'OUVRIR mais pas se fermer davantage - donc son angle
 * peut descendre vers 20, jamais remonter vers 170. On ne figeait d'abord
 * qu'un plafond releve a l'instant du contact, ce qui avait un defaut : un
 * fil coupe des le demarrage aurait fige ce plafond sur la pose de repos et
 * la protection n'aurait rien protege du tout. En interdisant simplement de
 * resserrer, le cas du fil coupe se traite de lui-meme - la pince ne se
 * referme jamais.
 *
 * CONSEQUENCE A CONNAITRE : un capteur mort se traduit par une pince qui
 * refuse de saisir. C'est le bon cote du repli, mais sur un outil de
 * demonstration cela se verra comme une panne et non comme une securite.
 *
 * Le relachement est confirme sur quelques periodes : un micro-interrupteur
 * qui vibre ne doit pas autoriser la pince a resserrer par intermittence.
 */
static const int BROCHE_PRISE = 8;
/* Duree de relachement a confirmer, en MILLISECONDES et non en periodes :
 * la periode de boucle vient de passer de 20 a 5 ms, et un compte de
 * periodes aurait silencieusement divise ce delai par quatre. */
static const unsigned long PRISE_RELACHE_MS = 60;

/* Sens du jumeau. VRAI = monte face au premier, donc commande inversee :
 * 1500 - delta quand l'autre recoit 1500 + delta.
 *
 * A VERIFIER AVANT LA PREMIERE MISE SOUS TENSION, servos desaccouples du
 * bras. Deux servos qui se contredisent sur un axe commun poussent l'un
 * contre l'autre a plein couple : c'est la facon classique de les griller
 * tous les deux et d'arracher la denture.
 */
static const bool MIROIR_JUMEAU = true;

/* Neutre propre a chaque servo, en microsecondes, a regler servo par servo.
 * Deux servos sur un meme joint n'ont pas le meme zero mecanique ; sans ce
 * reglage ils se tirent dessus en permanence, meme avec le bon sens.
 * ordre : base, epaule, coude, inclinaison, rotation, pince
 */
static const int TRIM_US[NB_AXES] = { 0, 0, 0, 0, 0, 0 };
static const int TRIM_US_JUMEAU = 0;

/* Butees materielles. Le Linux ne peut pas les depasser, meme sur bogue.
 * ordre : base, epaule, coude, inclinaison, rotation, pince
 *
 * Les cinq axes du bras balayent 0-180 sans toucher : releve du 22/12/2026,
 * bras monte. Ce sont les COLLISIONS entre pieces qui limitent les poses, et
 * elles sont traitees cote Linux, pas ici.
 *
 * La pince, elle, a de vraies butees : 20 degres d'ouverture maximale - en
 * dessous les mors quittent leur engrenage - et 170 de fermeture.
 */
static const float BUTEE_MIN[NB_AXES] = { 0, 0, 0, 0, 0, 20 };
static const float BUTEE_MAX[NB_AXES] = { 180, 180, 180, 180, 180, 170 };

// calibration de la largeur d'impulsion, par servo
static const int US_MIN[NB_AXES] = { 500, 500, 500, 500, 500, 500 };
static const int US_MAX[NB_AXES] = { 2500, 2500, 2500, 2500, 2500, 2500 };

/* Pose de repos = pose pliee du simulateur. C'est la pose prise au demarrage
 * du MCU, et celle vers laquelle part tout servo branche des que les rails
 * montent : elle doit etre SURE bras monte.
 *
 * L'epaule vaut 180 et non 0. La convention servo de cet axe a ete relevee
 * inversee le 22/12/2026 (bras_params.json : ref 180, sens +1) : 0 est le
 * bras COMPLETEMENT TENDU, qui vient taper la table, et 180 le bras replie.
 * Le 0 d'origine venait de la CAO et n'avait jamais ete confronte au bras.
 *
 * La pince vaut 20, son ouverture maximale sure : une pince ouverte au
 * demarrage ne se referme sur rien.
 */
// Inclinaison a 0 : verifie sur le bras monte, le poignet ne touche
// rien dans cette pose. C'est a 180 qu'il vient contre le couvercle.
static const float REPOS[NB_AXES] = { 90, 180, 0, 0, 5, 95 };

/* Periode de la rampe, 5 ms et non 20.
 *
 * Elle ne commande PAS la trame servo : depuis le passage au PWM materiel,
 * la trame est generee par un timer, a 50 Hz, quoi que fasse la boucle.
 * PERIODE_MS ne regle que la fraicheur de la largeur d'impulsion que la
 * trame suivante ira lire.
 *
 * A 20 ms, et avec une periode reelle qui monte a 41 ms, chaque mise a jour
 * deplacait la consigne de 5 a 10 degres a pleine vitesse : le servo voyait
 * un escalier a grosses marches, et le suivait par secousses. A 5 ms les
 * marches sont quatre fois plus fines, et l'irregularite de la boucle pese
 * d'autant moins.
 *
 * Reste a verifier que loop() est bien appelee assez souvent pour tenir
 * 5 ms : c'est ce que compte `appels` dans cycles(). Si la cadence obtenue
 * reste a 20 ms, c'est que la boucle n'est pas appelee plus vite et il
 * faudra un timer Zephyr.
 */
static const unsigned long PERIODE_MS = 5;
/* Pas de temps le plus long qu'on ait mesure, 41,2 ms, arrondi au-dessus.
 * Sert a freiner sur le pire cas plutot que sur le pas courant. */
static const float DT_PIRE = 0.045f;
/* ATTENTION : `vitesse[]` est en DEGRES PAR SECONDE, et non en degres par
 * periode comme dans les versions anterieures. La rampe se sert du temps
 * reellement ecoule - voir le calcul de dt dans loop(). */
static const unsigned long WATCHDOG_MS = 1500; // silence toléré avant relâche

/* Vitesses et accelerations, par axe et en unites physiques.
 *
 * Avant : un seul PAS_MAX de 1,5 deg par periode, soit 75 deg/s pour tout le
 * monde, et aucune limite d'acceleration. Deux defauts.
 *
 * Un seul plafond condamnait tous les axes a la vitesse du plus charge. A
 * 6 V - la seule tension que les trois modeles admettent ensemble - les
 * servos donnent a vide : MG90S 600 deg/s, MS62 417, XD065 286. Les valeurs
 * ci-dessous sont a 40-45 % de ces vitesses, ce qui laisse la marge que la
 * charge prendra. A verifier bras cable : ce sont des fiches techniques, pas
 * des mesures.
 *
 * Surtout, sans limite d'acceleration le servo passait de l'arret a sa
 * vitesse de pointe en une periode de 20 ms. C'est l'a-coup, et non la
 * vitesse, qui fatigue un bras imprime : jeu dans les engrenages,
 * depassement en fin de course, oscillations que le servo corrige en
 * forcant. Avec une rampe, monter la vitesse de pointe coute peu ; sans
 * elle, la doubler double les a-coups.
 *
 * ordre : base, epaule, coude, inclinaison, rotation, pince
 */
/* Indice de l'axe de pince : il est traite a part pour la vitesse. */
#define AXE_PINCE 5
/* Pince portee de 300 a 480 deg/s : le MG90S donne 600 deg/s a vide, et la
 * pince ne porte que les mors - c'est l'axe le moins charge du bras. A 300,
 * et surtout une fois le facteur global applique, l'ouverture et la
 * fermeture se faisaient attendre. */
static const float V_MAX[NB_AXES]  = { 180, 120, 180, 250, 250, 480 };  // deg/s
static const float A_MAX[NB_AXES]  = { 1200, 800, 1200, 1700, 1700, 3600 }; // deg/s2

HardwareServo servo[NB_AXES];
HardwareServo servo_jumeau;

/* Canaux rendus par attach(), et les echecs eventuels.
 *
 * attach() renvoie le canal attribue, ou INVALID_SERVO s'il n'y en a plus de
 * libre. Sept voies sur des canaux materiels, ce n'est pas garanti d'avance :
 * un echec silencieux donnerait un servo mort sans la moindre explication.
 * On garde donc la trace, on la dit sur le Monitor, et ping() la rapporte au
 * Linux - c'est le seul endroit que l'on regarde a chaque demarrage.
 */
static uint8_t canal[NB_AXES];
static uint8_t canal_jumeau = INVALID_SERVO;
static int attaches_refusees = 0;

/* Indices PWM de la couche basse, et periode de trame commune.
 *
 * Bornee a 3000 us en bas : la periode doit rester superieure a la plus
 * large impulsion, 2500 us, avec de la marge. Et a 20 000 en haut, la
 * valeur nominale du servo.
 */
static uint8_t pwm_index[NB_AXES];
static uint8_t pwm_index_jumeau = INVALID_SERVO;
static uint32_t periode_trame_us = 20000;
static volatile float cible[NB_AXES];
static float courant[NB_AXES];
static float vitesse[NB_AXES];      // deg par periode, etat de la rampe
static bool attache = false;
static bool arrete = false;
static unsigned long depuis_relache = 0;   // 0 = bouton encore actif
static unsigned long reprise = 0;          // 0 = pas de reprise en cours
static bool en_prise = false;
static unsigned long depuis_contact = 0;   // debut du relachement, a confirmer
static unsigned long dernier_ordre = 0;
static unsigned long dernier_cycle = 0;

/* Mesure de la cadence reelle de la boucle.
 *
 * PERIODE_MS ne garantit rien : `dernier_cycle = t` cale le prochain cycle
 * sur l'instant courant, donc la periode vaut AU MOINS 20 ms, et davantage
 * des que loop() est appelee plus rarement ou que son corps traine. Or T est
 * code en dur a 0,020 s dans la rampe : si la vraie periode est plus longue,
 * tous les axes avancent moins vite que V_MAX ne le promet, et les trames
 * envoyees aux servos arrivent a intervalle irregulier - de quoi faire tiquer
 * un servo a l'arret, largeur d'impulsion constante ou non.
 *
 * On mesure donc deux choses distinctes : l'INTERVALLE entre deux cycles
 * executes, qui est la periode de trame vue par les servos, et la DUREE du
 * corps de la boucle. Un intervalle long avec un corps court dit que loop()
 * n'est pas appelee assez souvent ; les deux longs disent que c'est le corps.
 */
static unsigned long cycle_us = 0;
static unsigned long cycle_precedent = 0;   // pour le dt reel de la rampe
/* Appels a loop(), porte comprise. C'est ce chiffre qui dit si l'on peut
 * esperer une periode plus courte que celle obtenue : un cycle execute ne
 * peut pas arriver plus souvent que loop() n'est appelee. */
static unsigned long appels_loop = 0;
static unsigned long cyc_n = 0, cyc_min = 0, cyc_max = 0, cyc_somme = 0;
static unsigned long cor_n = 0, cor_min = 0, cor_max = 0, cor_somme = 0;

/* Reecrire ou non une largeur qui n'a pas change.
 *
 * Les servos vibrent a l'arret alors que `courant` est fige au centieme de
 * degre : la largeur demandee est donc constante, et la cause n'est pas la
 * valeur mais peut-etre le fait de la REECRIRE. Selon l'implementation de
 * Servo, writeMicroseconds peut relancer la periode PWM en cours : on
 * obtiendrait alors une impulsion tronquee ou rallongee toutes les 20 ms,
 * soit exactement un tremblement a 50 Hz.
 *
 * Par defaut on n'ecrit donc que sur changement. Si le servo continue de
 * tenir sans vibrer, c'etait la reecriture. S'il devient mou, c'est que
 * cette implementation a besoin d'etre rafraichie et il faudra plutot
 * rendre la periode exacte. S'il tient et vibre toujours, la cause est dans
 * le servo lui-meme - zone morte et jeu de pignons - et aucun code n'y
 * changera rien.
 *
 * ecriture_continue() rebascule a chaud, pour comparer les deux sans
 * reflasher.
 */
/* Facteur global de vitesse, 0,05 a 1,00.
 *
 * V_MAX et A_MAX sont les valeurs de service. Pour REGARDER un mouvement -
 * verifier que deux servos d'un meme joint vont bien dans le meme sens, ou
 * approcher une butee sans la percuter - il faut pouvoir tout ralentir sans
 * toucher a ces tables.
 *
 * Il agit sur la rampe, pas sur la cible : le mouvement reste donc un seul
 * trajet continu, simplement plus lent. C'est le seul moyen d'etre a la fois
 * lent ET fluide. Ralentir en avancant la consigne par petits pas depuis le
 * Linux ne marche pas : la rampe, six fois plus rapide, rattrape chaque
 * cible intermediaire et s'arrete entre deux envois - ce qui saccade.
 */
static float facteur_vitesse = 1.0f;

/* Broche de mesure d'impulsion. Libre : les sorties servo sont D2 D3 D5 D6
 * D9 D10 D11, EN_CMD est sur D4, l'arret sur D7 et la prise sur D8. On y
 * amene au cavalier la sortie servo a observer. */
static const int BROCHE_MESURE = 12;
static const unsigned long PATIENCE_US = 40000;   // 2 periodes de trame

static bool ecriture_continue = false;
static int dernier_us[NB_AXES];
static int dernier_us_jumeau = -1;

static float borne(int i, float v) {
  if (v < BUTEE_MIN[i]) return BUTEE_MIN[i];
  if (v > BUTEE_MAX[i]) return BUTEE_MAX[i];
  return v;
}

static void attacher() {
  if (arrete) return;               // un arret ne se contourne pas par un ordre
  if (attache) return;
  for (int i = 0; i < NB_AXES; i++) {
    canal[i] = servo[i].attach(BROCHE[i], US_MIN[i], US_MAX[i]);
    vitesse[i] = 0.0f;              // on repart a l'arret, pas sur une
                                    // vitesse datant d'avant le relachement
    dernier_us[i] = -1;             // rien d'ecrit encore sur cette broche
  }
  dernier_us_jumeau = -1;
  // Le dt de la rampe repart de zero : sans cela, le premier cycle apres un
  // detachement compterait tout le temps d'arret comme un pas de temps.
  cycle_precedent = 0;
  canal_jumeau = servo_jumeau.attach(BROCHE_JUMEAU,
                                     US_MIN[IDX_INCL], US_MAX[IDX_INCL]);

  // attach() a configure les broches ; on releve les index de la couche
  // basse pour ecrire ensuite a notre propre periode de trame.
  for (int i = 0; i < NB_AXES; i++)
    pwm_index[i] = _hwservo_get_pwm_index(BROCHE[i]);
  pwm_index_jumeau = _hwservo_get_pwm_index(BROCHE_JUMEAU);

  attaches_refusees = (canal_jumeau == INVALID_SERVO) ? 1 : 0;
  for (int i = 0; i < NB_AXES; i++)
    if (canal[i] == INVALID_SERVO) attaches_refusees++;
  if (attaches_refusees > 0)
    Monitor.println(String("ATTENTION : ") + String(attaches_refusees)
                    + String(" voie(s) PWM refusee(s) - voir ping()"));
  // les impulsions d'abord, la puissance ensuite - voir BROCHE_EN_CMD
  digitalWrite(BROCHE_EN_CMD, HIGH);
  reprise = millis();               // voir REPRISE_LENTE_MS
  attache = true;
}

static void detacher() {
  if (!attache) return;
  // la puissance d'abord, les impulsions ensuite - voir BROCHE_EN_CMD
  digitalWrite(BROCHE_EN_CMD, LOW);
  for (int i = 0; i < NB_AXES; i++) servo[i].detach();
  servo_jumeau.detach();
  attache = false;
}

/* Ecrit une impulsion a la periode de trame courante.
 * Ne fait rien si la broche n'a pas d'index PWM : l'echec est deja signale
 * par attaches_refusees et nomme par ping(). */
static inline void ecrire_impulsion(uint8_t index, int us) {
  if (index == INVALID_SERVO) return;
  _hwservo_pwm_set_pulse_us(index, periode_trame_us, (uint32_t)us);
}

// Largeur d'impulsion d'un angle servo, avec le neutre propre a l'axe.
static int largeur(int i, float angle) {
  const float f = angle / 180.0f;
  return US_MIN[i] + (int)(f * (US_MAX[i] - US_MIN[i]) + 0.5f) + TRIM_US[i];
}

/* Le second servo d'inclinaison, derive du PREMIER au moment de l'ecriture.
 *
 * Il n'a volontairement ni cible, ni etat de rampe : il lit `courant[IDX_INCL]`
 * tel qu'il vient d'etre calcule. Deux rampes independantes sur un meme joint
 * divergeraient d'une periode a l'autre - arrondis, butees atteintes a des
 * instants differents - et les deux servos se contrediraient. Un seul etat,
 * donc, et le miroir applique a la sortie.
 *
 * C'est aussi le seul endroit a changer si le banc test_d2 montre que `Servo`
 * ne sort rien sur D2 : l'impulsion s'ecrirait alors a la main.
 */
static void ecrire_jumeau(float angle_incl) {
  const float a = MIROIR_JUMEAU ? (180.0f - angle_incl) : angle_incl;
  const float f = a / 180.0f;
  const int us = US_MIN[IDX_INCL]
               + (int)(f * (US_MAX[IDX_INCL] - US_MIN[IDX_INCL]) + 0.5f)
               + TRIM_US_JUMEAU;
  if (ecriture_continue || us != dernier_us_jumeau) {
    ecrire_impulsion(pwm_index_jumeau, us);
    dernier_us_jumeau = us;
  }
}

// --- methodes exposees au Linux -------------------------------------------

bool set_angles(float base, float epaule, float coude,
                float inclinaison, float rotation) {
  const float v[5] = { base, epaule, coude, inclinaison, rotation };
  for (int i = 0; i < 5; i++) cible[i] = borne(i, v[i]);
  dernier_ordre = millis();
  attacher();
  return true;
}

/* angle servo, pas une ouverture en mm : 20 = ouverte, 170 = fermee. */
bool set_pince(float angle) {
  cible[IDX_PINCE] = borne(IDX_PINCE, angle);
  dernier_ordre = millis();
  attacher();
  return true;
}

float get_angle(int index) {
  if (index < 0 || index >= NB_AXES) return -1.0f;
  return courant[index];
}

bool relacher() {
  detacher();
  return true;
}

bool en_arret() { return arrete; }

bool prise() { return en_prise; }

/* Sort de l'arret. Rend faux - et ne fait rien - si le bouton est encore
 * actif ou vient juste d'etre relache.
 */
bool rearmer() {
  if (digitalRead(BROCHE_ARRET) == HIGH) return false;
  if (depuis_relache == 0 || millis() - depuis_relache < RELACHE_STABLE_MS)
    return false;
  // la cible revient sur la derniere position connue : au reamorcage le bras
  // se remet ou il etait, et ne part pas rejoindre un ordre d'avant l'arret
  for (int i = 0; i < NB_AXES; i++) cible[i] = courant[i];
  arrete = false;
  Monitor.println("rearme - la cible est revenue sur la derniere position connue");
  return true;
}

/* Cadence mesuree, pour savoir au lieu de supposer. Voir cycle_us. */
String cycles() {
  if (cyc_n == 0) return String("aucun cycle mesure");
  return String("cycles ") + String(cyc_n)
       + String("  intervalle min ") + String(cyc_min)
       + String(" moy ") + String(cyc_somme / cyc_n)
       + String(" max ") + String(cyc_max)
       + String(" us  corps min ") + String(cor_min)
       + String(" moy ") + String(cor_n ? cor_somme / cor_n : 0)
       + String(" max ") + String(cor_max)
       + String(" us  appels loop ") + String(appels_loop)
       + String(" soit ") + String(appels_loop / (cyc_n ? cyc_n : 1))
       + String(" par cycle  (PERIODE_MS=") + String(PERIODE_MS)
       + String(" ms)");
}

/* Rebascule la reecriture a chaud, pour comparer sans reflasher.
 * Voir ecriture_continue. */
bool regler_ecriture(bool continue_) {
  ecriture_continue = continue_;
  for (int i = 0; i < NB_AXES; i++) dernier_us[i] = -1;
  dernier_us_jumeau = -1;           // une ecriture au prochain cycle
  Monitor.println(continue_ ? "ecriture a chaque cycle"
                            : "ecriture seulement sur changement");
  return true;
}

/* Ce que la broche EMET, par opposition a ce que la rampe demande.
 *
 * Tout le reste de l'instrumentation mesure l'intention du firmware :
 * `courant[i]`, la largeur calculee, la cadence de la boucle. Entre cette
 * intention et le servo il reste la bibliotheque Servo et son portage
 * Zephyr, dont nous ne savons rien de premiere main. Si elle regenere
 * l'impulsion par logiciel, une interruption tombant au mauvais moment
 * allonge ou tronque le creneau de quelques dizaines de microsecondes -
 * plusieurs dixiemes de degre - a largeur demandee rigoureusement
 * constante. C'est la derniere explication possible d'une vibration a
 * l'arret, et la seule qui serait de notre cote.
 *
 * Methode de test_d2 : digitalRead et micros(), sans dependre d'un pulseIn
 * dont la presence n'est pas garantie ici. On renvoie min, moyenne et max de
 * la largeur ET de la periode, plus le cout d'un digitalRead - c'est la
 * resolution de l'instrument, et sans elle un ecart mesure ne voudrait rien
 * dire.
 *
 * Bloquant, quelques secondes : loop() ne tourne pas pendant ce temps, donc
 * rien n'est reecrit et l'on observe bien le train d'impulsions laisse a
 * lui-meme. Prevoir un timeout genereux cote Linux.
 */
String mesurer_scrutation(int nombre) {
  if (nombre < 5) nombre = 5;
  if (nombre > 400) nombre = 400;
  pinMode(BROCHE_MESURE, INPUT);

  // Resolution de l'instrument : duree d'un digitalRead, en ns.
  const unsigned long r0 = micros();
  for (int k = 0; k < 1000; k++) (void)digitalRead(BROCHE_MESURE);
  const unsigned long cout_ns = micros() - r0;   // us/1000 lectures = ns/lecture

  unsigned long l_min = 0xFFFFFFFFUL, l_max = 0, l_som = 0;
  unsigned long p_min = 0xFFFFFFFFUL, p_max = 0, p_som = 0;
  unsigned long precedent = 0;
  int n = 0, p_n = 0;
  const unsigned long debut = millis();

  while (n < nombre && millis() - debut < 8000) {
    unsigned long g = micros();
    while (digitalRead(BROCHE_MESURE) == HIGH)      // se placer a l'etat bas
      if (micros() - g > PATIENCE_US) break;
    g = micros();
    while (digitalRead(BROCHE_MESURE) == LOW)       // front montant
      if (micros() - g > PATIENCE_US) break;
    const unsigned long t0 = micros();
    while (digitalRead(BROCHE_MESURE) == HIGH)      // front descendant
      if (micros() - t0 > PATIENCE_US) break;
    const unsigned long l = micros() - t0;

    if (l < 200 || l > 3000) continue;              // pas une impulsion servo
    if (l < l_min) l_min = l;
    if (l > l_max) l_max = l;
    l_som += l;
    n++;

    if (precedent != 0) {
      const unsigned long p = t0 - precedent;
      if (p > 2000 && p < 100000) {                 // une trame plausible
        if (p < p_min) p_min = p;
        if (p > p_max) p_max = p;
        p_som += p;
        p_n++;
      }
    }
    precedent = t0;
  }

  if (n == 0)
    return String("scrutation : aucune impulsion vue sur D")
         + String(BROCHE_MESURE)
         + String(" - cavalier absent, ou servos detaches");

  String r = String("scrutation D") + String(BROCHE_MESURE)
           + String(" : ") + String(n) + String(" impulsions")
           + String("  largeur min ") + String(l_min)
           + String(" moy ") + String(l_som / (unsigned long)n)
           + String(" max ") + String(l_max)
           + String(" us  ecart ") + String(l_max - l_min) + String(" us");
  if (p_n > 0)
    r = r + String("  periode min ") + String(p_min)
          + String(" moy ") + String(p_som / (unsigned long)p_n)
          + String(" max ") + String(p_max) + String(" us");
  return r + String("  (un digitalRead = ") + String(cout_ns)
           + String(" ns, resolution de la mesure)");
}

/* La meme mesure, mais horodatee par interruption.
 *
 * La scrutation ci-dessus s'est revelee trop grossiere pour conclure : un
 * digitalRead coute 4,9 us sur cette carte, et la boucle en fait un de plus
 * un micros() et une comparaison a chaque tour, si bien qu'un front n'est vu
 * qu'a une dizaine de microsecondes pres - sur chaque front. Mesure faite :
 * 47 us de dispersion de largeur, mais aussi 36 us sur la PERIODE, dont la
 * valeur vraie est stable au quartz pres. Les deux chiffres etaient donc du
 * bruit d'instrument, et le verdict qu'ils suggeraient n'avait aucune valeur.
 *
 * Ici l'horodatage est pris a l'ENTREE de l'ISR, avant le digitalRead qui ne
 * sert qu'a savoir de quel front il s'agit. La latence d'interruption est de
 * l'ordre de la microseconde et surtout bien plus reguliere qu'un tour de
 * boucle.
 *
 * ET SURTOUT : la periode sert d'etalon. Elle est cadencee par un timer,
 * donc sa dispersion mesuree EST le plancher de bruit de l'instrument. On
 * compare la dispersion de largeur a celle-la, et non a un seuil choisi
 * d'avance. Si les deux se valent, on ne mesure que l'instrument ; si la
 * largeur disperse bien davantage, l'impulsion tremble pour de vrai.
 */
#define MESURE_MAX 300
static volatile unsigned long m_largeur[MESURE_MAX];
static volatile unsigned long m_periode[MESURE_MAX];
static volatile unsigned long m_montee = 0;
static volatile int m_n = 0, m_np = 0;
static volatile bool m_actif = false;

static void isr_mesure() {
  const unsigned long u = micros();        // avant tout le reste
  if (!m_actif) return;
  if (digitalRead(BROCHE_MESURE) == HIGH) {
    if (m_montee != 0 && m_np < MESURE_MAX) m_periode[m_np++] = u - m_montee;
    m_montee = u;
  } else if (m_montee != 0 && m_n < MESURE_MAX) {
    m_largeur[m_n++] = u - m_montee;
  }
}

static void bornes(volatile unsigned long *v, int n, unsigned long *mn,
                   unsigned long *mx, unsigned long *moy) {
  unsigned long a = 0xFFFFFFFFUL, b = 0, som = 0;
  int bons = 0;
  for (int k = 0; k < n; k++) {
    const unsigned long x = v[k];
    if (x < 200 || x > 100000) continue;   // front parasite
    if (x < a) a = x;
    if (x > b) b = x;
    som += x;
    bons++;
  }
  *mn = bons ? a : 0;
  *mx = b;
  *moy = bons ? som / (unsigned long)bons : 0;
}

String mesurer_impulsion(int nombre) {
  if (nombre < 5) nombre = 5;
  if (nombre > MESURE_MAX) nombre = MESURE_MAX;
  pinMode(BROCHE_MESURE, INPUT);

  m_n = 0; m_np = 0; m_montee = 0; m_actif = true;
  attachInterrupt(digitalPinToInterrupt(BROCHE_MESURE), isr_mesure, CHANGE);

  const unsigned long debut = millis();
  while (m_n < nombre && millis() - debut < 8000) { /* l'ISR travaille */ }

  detachInterrupt(digitalPinToInterrupt(BROCHE_MESURE));
  m_actif = false;
  const int n = m_n, np = m_np;

  if (n == 0)
    return String("interruption : aucun front sur D") + String(BROCHE_MESURE)
         + String(" - cavalier absent, servos detaches,")
         + String(" ou interruption non disponible sur cette broche");

  unsigned long l_mn, l_mx, l_moy, p_mn = 0, p_mx = 0, p_moy = 0;
  bornes(m_largeur, n, &l_mn, &l_mx, &l_moy);
  if (np > 0) bornes(m_periode, np, &p_mn, &p_mx, &p_moy);

  String r = String("interruption D") + String(BROCHE_MESURE)
           + String(" : ") + String(n) + String(" impulsions")
           + String("  largeur min ") + String(l_mn)
           + String(" moy ") + String(l_moy)
           + String(" max ") + String(l_mx)
           + String(" us  ecart ") + String(l_mx - l_mn) + String(" us");
  if (np > 0)
    r = r + String("  periode min ") + String(p_mn)
          + String(" moy ") + String(p_moy)
          + String(" max ") + String(p_mx)
          + String(" us  ecart ") + String(p_mx - p_mn) + String(" us");
  return r;
}

/* Regle la frequence de trame. Voir periode_trame_us. */
bool periode_trame(float microsecondes) {
  uint32_t p = (uint32_t)microsecondes;
  if (p < 3000) p = 3000;            // doit rester au-dessus de 2500 us
  if (p > 20000) p = 20000;          // la valeur nominale du servo
  periode_trame_us = p;
  for (int i = 0; i < NB_AXES; i++) dernier_us[i] = -1;
  dernier_us_jumeau = -1;            // forcer une reecriture a la nouvelle periode
  Monitor.println(String("trame ") + String(p) + String(" us, soit ")
                  + String(1000000UL / p) + String(" Hz"));
  return true;
}

/* Regle le facteur global de vitesse. Voir facteur_vitesse. */
bool regler_vitesse(float f) {
  if (f < 0.05f) f = 0.05f;         // en dessous, la rampe n'avance plus
  if (f > 1.00f) f = 1.00f;         // au-dessus, on sortirait des tables
  facteur_vitesse = f;
  Monitor.println(String("facteur de vitesse ") + String((int)(f * 100.0f))
                  + String(" %"));
  return true;
}

bool cycles_raz() {
  cyc_n = 0; cyc_min = 0; cyc_max = 0; cyc_somme = 0;
  appels_loop = 0;
  cor_n = 0; cor_min = 0; cor_max = 0; cor_somme = 0;
  cycle_us = 0;
  return true;
}

String ping() {
  String r = String("bras 5 axes + pince, ") + String(NB_AXES + 1)
           + String(" servos (inclinaison doublee), PWM materiel");
  if (!attache)
    return r + String(", detache");
  if (attaches_refusees == 0)
    return r + String(", pret");

  // Nommer les broches refusees, pas seulement leur nombre : c'est ce qui
  // permet de savoir s'il s'agit d'un manque de canaux ou d'une broche sans
  // timer.
  r = r + String(" - VOIES REFUSEES :");
  for (int i = 0; i < NB_AXES; i++)
    if (canal[i] == INVALID_SERVO) r = r + String(" D") + String(BROCHE[i]);
  if (canal_jumeau == INVALID_SERVO)
    r = r + String(" D") + String(BROCHE_JUMEAU) + String(" (jumeau)");
  return r;
}

// --------------------------------------------------------------------------

void setup() {
  Bridge.begin();
  Monitor.begin();

  // avant toute chose : rails coupes, et explicitement, sans compter sur
  // le seul tirage de R801
  pinMode(BROCHE_EN_CMD, OUTPUT);
  digitalWrite(BROCHE_EN_CMD, LOW);
  pinMode(BROCHE_ARRET, INPUT);     // R804 tire la ligne, voir BROCHE_ARRET
  pinMode(BROCHE_PRISE, INPUT);     // idem, voir BROCHE_PRISE

  for (int i = 0; i < NB_AXES; i++) {
    cible[i] = REPOS[i];
    courant[i] = REPOS[i];
    vitesse[i] = 0.0f;
  }

  Bridge.provide("set_angles", set_angles);
  Bridge.provide("set_pince", set_pince);
  Bridge.provide("get_angle", get_angle);
  Bridge.provide("relacher", relacher);
  Bridge.provide("rearmer", rearmer);
  Bridge.provide("en_arret", en_arret);
  Bridge.provide("prise", prise);
  Bridge.provide("ping", ping);
  Bridge.provide("cycles", cycles);
  Bridge.provide("ecriture_continue", regler_ecriture);
  Bridge.provide("facteur_vitesse", regler_vitesse);
  Bridge.provide("periode_trame", periode_trame);
  Bridge.provide("mesurer_impulsion", mesurer_impulsion);
  Bridge.provide("mesurer_scrutation", mesurer_scrutation);
  Bridge.provide("cycles_raz", cycles_raz);

  Monitor.println("sketch bras pret - rails coupes et servos detaches "
                  "tant qu'aucun ordre n'arrive");
}

void loop() {
  appels_loop++;
  const unsigned long t = millis();
  if (t - dernier_cycle < PERIODE_MS) return;
  dernier_cycle = t;

  const unsigned long u_entree = micros();
  if (cycle_us != 0) {
    const unsigned long dt = u_entree - cycle_us;
    if (cyc_n == 0 || dt < cyc_min) cyc_min = dt;
    if (dt > cyc_max) cyc_max = dt;
    cyc_somme += dt;
    cyc_n++;
  }
  cycle_us = u_entree;

  /* Le bouton d'arret est lu AVANT tout le reste, et meme quand les servos
   * sont detaches : son etat doit suivre le contact a tout instant, sans quoi
   * un arret survenu au repos ne serait jamais vu.
   */
  if (digitalRead(BROCHE_ARRET) == HIGH) {
    depuis_relache = 0;
    if (!arrete) {
      arrete = true;
      detacher();
      Monitor.println("ARRET : bouton enfonce ou fil coupe - rails coupes");
    }
  } else if (depuis_relache == 0) {
    depuis_relache = t;              // debut du relachement, a confirmer
  }
  if (arrete) return;

  // watchdog : plus d'ordre depuis un moment, on relache pour ne pas forcer
  if (attache && dernier_ordre != 0 && (t - dernier_ordre) > WATCHDOG_MS) {
    detacher();
    Monitor.println("watchdog : plus d'ordre recu, servos relaches");
    return;
  }
  if (!attache) return;

  /* Rampe trapezoidale, par axe.
   *
   * On ne borne pas seulement la vitesse : on la borne aussi a ce qui permet
   * encore de s'arreter sur la cible, v <= sqrt(2.a.distance). Sans ce
   * terme, l'axe arriverait a pleine vitesse et devrait s'arreter net - le
   * depassement et l'a-coup qu'on cherche justement a supprimer.
   */
  /* Capteur de prise. Le contact est pris au vol, le relachement seulement
   * apres quelques periodes sans contact - voir BROCHE_PRISE.
   */
  if (digitalRead(BROCHE_PRISE) == HIGH) {
    depuis_contact = 0;
    if (!en_prise) {
      en_prise = true;
      Monitor.println("prise : contact - la pince ne se resserre plus");
    }
  } else if (en_prise) {
    if (depuis_contact == 0) depuis_contact = t;
    else if (t - depuis_contact >= PRISE_RELACHE_MS) {
      en_prise = false;
      depuis_contact = 0;
    }
  }

  // Les deux bridages se CUMULENT : une reprise reste douce meme si le
  // facteur est deja bas, et un facteur bas reste respecte apres la reprise.
  float k = facteur_vitesse;
  if (reprise != 0) {
    if (t - reprise > REPRISE_LENTE_MS) reprise = 0;
    else k *= REPRISE_FACTEUR;
  }

  /* Pas de temps REEL, et non T suppose.
   *
   * La rampe est cadencee par loop(), dont la periode mesuree va de 19 184 a
   * 41 206 us pour une moyenne de 21 972 : `dernier_cycle = t` ne garantit
   * qu'un minimum de 20 ms. Avec T code en dur, un cycle de 41 ms avancait
   * quand meme d'un pas de 20 ms, si bien que la vitesse instantanee variait
   * du simple au double d'un pas a l'autre - ce qui se voyait comme un
   * manque de fluidite, et faisait aussi avancer tous les axes ~9 % moins
   * vite que V_MAX ne le promet.
   *
   * La vitesse est donc desormais stockee en DEGRES PAR SECONDE, et chaque
   * pas vaut vitesse * dt. Le mouvement est ainsi juste dans le temps, meme
   * si les instants de mise a jour sont irreguliers.
   *
   * Bornage indispensable : mesurer_impulsion() bloque la boucle jusqu'a
   * huit secondes, et un dt pareil ferait franchir toute la course en un
   * seul pas. On plafonne donc a 60 ms, et on plancherise a 5 ms pour ne pas
   * diviser par un temps quasi nul.
   */
  float dt = (float)(u_entree - cycle_precedent) / 1000000.0f;
  cycle_precedent = u_entree;
  // Plancher tres bas : il ne sert qu'au premier cycle et a un retour de
  // compteur. Le plancher ne doit SURTOUT pas valoir la periode visee - a
  // 5 ms de periode, un dt legitime de 4,9 ms serait alors remplace par un
  // pas quatre fois trop grand.
  if (!(dt > 0.0002f)) dt = (float)PERIODE_MS / 1000.0f;
  if (dt > 0.060f) dt = 0.060f;

  for (int i = 0; i < NB_AXES; i++) {
    // La pince echappe au bridage global et a la reprise lente. Ce bridage
    // existe pour que le BRAS ne parte pas brusquement : une pince qui se
    // ferme vite ne presente pas ce risque, et a 25 % elle devenait si lente
    // qu'on attendait la prise. Elle garde sa propre rampe.
    const float kk = (i == AXE_PINCE) ? 1.0f : k;
    const float vmax = V_MAX[i] * kk;           // deg/s
    const float amax = A_MAX[i] * kk;           // deg/s2
    /* Consigne effective. Sur la pince et en prise, on ne laisse pas
     * l'ouverture diminuer : la pince s'ouvre si on le demande, elle ne
     * serre pas davantage. `cible` n'est pas modifiee, pour qu'un
     * relachement rende aussitot la consigne reelle.
     *
     * SENS DE LA COMPARAISON : serrer, c'est faire MONTER l'angle (20 =
     * ouverte, 170 = fermee). On bloque donc c > courant, et non l'inverse.
     * La version d'origine testait c < courant, ce qui etait juste tant
     * qu'on croyait 0 = fermee : telle quelle, elle aurait laisse la pince
     * se resserrer sans fin sur l'objet saisi tout en lui interdisant de
     * s'ouvrir - exactement le contraire de la protection voulue.
     */
    float c = cible[i];
    if (i == IDX_PINCE && en_prise && c > courant[i]) c = courant[i];
    const float e = c - courant[i];

    float vise = e / dt;                        // tout rattraper, si possible
    if (vise >  vmax) vise =  vmax;
    if (vise < -vmax) vise = -vmax;
    if (amax > 0.0f) {
      /* Vitesse au-dela de laquelle on ne pourrait plus s'arreter sur la
       * cible. La forme continue sqrt(2.a.d) depasse en pas discret, parce
       * qu'on parcourt encore un pas entier a la vitesse courante : les
       * termes en amax.dt/2 corrigent ce demi-pas. Meme correction qu'avant,
       * exprimee cette fois en deg/s. */
      const float adt = amax * dt;
      /* Freiner en supposant le PIRE pas a venir, et non le pas courant.
       * La periode mesuree monte a 41 ms : sous-estimer la distance de
       * freinage ferait depasser la cible juste avant de s'y poser. */
      const float adtf = amax * (dt > DT_PIRE ? dt : DT_PIRE);
      const float frein = sqrtf(2.0f * amax * fabsf(e)
                                + 0.25f * adtf * adtf) - 0.5f * adtf;
      if (vise >  frein) vise =  frein;
      if (vise < -frein) vise = -frein;
      float dv = vise - vitesse[i];
      if (dv >  adt) dv =  adt;
      if (dv < -adt) dv = -adt;
      vitesse[i] += dv;
    } else {
      vitesse[i] = vise;
    }

    /* Arrivee EXACTE, et sans dependre du pas a venir.
     *
     * Quand la rampe se posait sur la cible, l'ecart devenait nul mais une
     * vitesse residuelle continuait d'integrer au cycle suivant : c'est de
     * la que venait le depassement, 0,5 degre mesure en simulation sur un
     * trajet de 180. On se pose donc sur la cible et on annule la vitesse
     * dans le meme pas.
     *
     * La condition de signe est indispensable : si la cible a saute EN
     * ARRIERE, il faut deceler normalement, pas sauter dessus. Verifie en
     * simulation - sur un saut de 180 vers 20 en pleine course,
     * l'acceleration ne depasse pas A_MAX.
     */
    const float pas = vitesse[i] * dt;
    if (e == 0.0f) {
      vitesse[i] = 0.0f;
    } else if (pas * e > 0.0f && fabsf(pas) >= fabsf(e)) {
      courant[i] += e;
      vitesse[i] = 0.0f;
    } else {
      courant[i] += pas;
    }

    /* Butees appliquees APRES la rampe, avec remise a zero de la vitesse.
     * Seule la cible etait bornee jusqu'ici : une rampe qui depasse pouvait
     * donc sortir de la course, et l'entete annonce pourtant des butees
     * "que le Linux ne peut pas franchir, meme sur bogue". Sans la remise a
     * zero, l'axe resterait colle a la butee en poussant dessus. */
    if (courant[i] < BUTEE_MIN[i]) { courant[i] = BUTEE_MIN[i]; vitesse[i] = 0.0f; }
    if (courant[i] > BUTEE_MAX[i]) { courant[i] = BUTEE_MAX[i]; vitesse[i] = 0.0f; }

    const int us = largeur(i, courant[i]);
    if (ecriture_continue || us != dernier_us[i]) {
      ecrire_impulsion(pwm_index[i], us);
      dernier_us[i] = us;
    }
    if (i == IDX_INCL) ecrire_jumeau(courant[i]);
  }

  // duree du corps, sortie normale seulement : les retours anticipes ne
  // tournent que bras arrete ou detache, ou l'on ne mesure rien.
  const unsigned long duree = micros() - u_entree;
  if (cor_n == 0 || duree < cor_min) cor_min = duree;
  if (duree > cor_max) cor_max = duree;
  cor_somme += duree;
  cor_n++;
}
