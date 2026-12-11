/* Echelle : empiler nos couches une par une, et ecouter a chaque palier.
 *
 * balayage_simple - Servo.h et deux write(), rien d'autre - ne vibre pas.
 * Le sketch du bras vibre. La cause est donc dans ce qui les separe, et
 * l'enumeration est courte. Ce sketch les ajoute dans l'ordre, sans jamais
 * rien retirer, et tient des positions a chaque palier pour qu'on entende
 * ou la vibration apparait.
 *
 * CE QUI A FAUSSE LA MESURE PRECEDENTE, et qu'il faut avoir en tete :
 * mesurer_impulsion() attendait les fronts dans une boucle d'attente active,
 * donc loop() ne tournait pas pendant la mesure. Ni les digitalRead, ni
 * l'arithmetique de rampe, ni le service du pont. L'impulsion a ete mesuree
 * propre dans un MCU au repos, et j'en ai conclu a tort qu'elle l'etait en
 * fonctionnement.
 *
 * CABLAGE, identique a balayage_simple
 *
 *     servo A  signal -> D9
 *     servo B  signal -> D2
 *     les deux +      -> 5,0 V de l'alimentation, via le fusible
 *     les deux -      -> alimentation ET une broche GND de l'UNO Q
 *
 * Aucun autre fil. Les D7 et D8 du palier 4 sont LUS mais rien n'est cable
 * dessus : ce palier reproduit le cout de la lecture, pas sa signification.
 *
 * LES QUATRE PALIERS
 *
 *   1. attach(broche) sans bornes, write(angle) : l'usage le plus simple.
 *      C'est balayage_simple, celui qui ne vibre pas.
 *   2. + nos bornes et notre conversion : attach(broche, 500, 2500) et
 *      writeMicroseconds(500 + angle / 180 * 2000).
 *   3. + le pont demarre : Bridge.begin() et Monitor.begin(), sans trafic.
 *   4. + notre charge par cycle : cadence de 20 ms, deux digitalRead,
 *      micros(), et l'arithmetique de rampe des six axes - sqrtf comprise.
 *      Ecriture seulement sur changement, comme le sketch du bras.
 *   5. + LES SEPT VOIES PWM attachees, comme le sketch du bras, au lieu de
 *      deux. Rien n'est branche sur les cinq autres : on attache pour la
 *      charge de generation, pas pour bouger.
 *   6. + LE TRAFIC RPC, la derniere difference. Ce palier tient 90 degres
 *      sans fin et ne boucle plus : c'est le Linux qui fait varier le
 *      trafic, avec marteau.py, pendant qu'on ecoute. On peut ainsi lancer
 *      et couper le marteau au meme instant, meme servo, meme temperature -
 *      ce qu'un palier minute ne permettrait pas.
 *
 * ATTENTION : le palier 6 ne rend pas la main. Pour revoir les paliers 1 a
 * 5 il faut remettre la carte sous tension - ce qui est aussi bien, le pont
 * et les sept voies restant de toute facon demarres apres le premier tour.
 *
 * COMMENT SAVOIR OU L'ON EST : avant chaque palier, les servos font N
 * petits va-et-vient rapides. Un pour le palier 1, deux pour le 2, et ainsi
 * de suite. Pas de message serie : aux paliers 1 et 2 le pont n'est meme pas
 * demarre.
 *
 * CE QU'IL FAUT ECOUTER : les maintiens de 45, 90 et 135 degres. Aux
 * extremites un servo pousse contre sa butee interne et grogne normalement,
 * donc on ne tient pas 0 ni 180 ici.
 *
 * UN CAS A NE PAS MANQUER : si le palier 1 vibre deja, alors que
 * balayage_simple ne vibrait pas, c'est la simple PRESENCE de la
 * bibliotheque du pont qui est en cause - son initialisation statique a lieu
 * avant setup(), donc avant tout ce que ce sketch controle. Ce serait une
 * reponse en soi.
 *
 * POUR REVENIR AU BRAS
 *
 *     cd ~/bridgetest && arduino-cli compile --fqbn arduino:zephyr:unoq \
 *                        --upload sketch/
 */

#include <Arduino_RouterBridge.h>

/* Arduino_HardwareServo au lieu de Servo : impulsions sorties par les timers
 * materiels du STM32, et non generees en logiciel. C'est le correctif que la
 * documentation de l'UNO Q recommande explicitement, et l'API est la meme.
 *
 * Consequence sur cette echelle : les bornes par defaut deviennent 500-2500
 * us, celles de la bibliotheque, et non les 544-2400 d'Arduino. Le palier 2
 * ne se distingue donc plus du palier 1 que par write() contre
 * writeMicroseconds(). Peu importe : ce qu'on veut savoir maintenant, c'est
 * si le palier 6 reste silencieux sous le marteau.
 */
#include <Arduino_HardwareServo.h>

static const int BROCHE_A = 9;
static const int BROCHE_B = 2;

/* Les cinq AUTRES voies du sketch du bras, attachees au palier 5.
 *
 * C'est la difference que j'avais laissee de cote : le sketch du bras
 * attache SEPT voies, cette echelle n'en attachait que deux. Si Servo
 * multiplexe les canaux sur un seul timer - ce que fait l'implementation
 * Arduino classique, en les generant les uns apres les autres - alors passer
 * de deux a sept multiplie la charge d'interruption, et l'impulsion de
 * chaque canal est decalee par celles qui la precedent.
 *
 * Rien n'est branche dessus : on attache pour la charge, pas pour bouger.
 */
static const int BROCHE_AUTRES[5] = { 3, 5, 6, 10, 11 };
static const int REPOS_AUTRES[5]  = { 90, 0, 0, 90, 0 };
HardwareServo servo_autres[5];
static const int BROCHE_ARRET = 7;      // lue au palier 4, rien n'y est cable
static const int BROCHE_PRISE = 8;      // idem

static const unsigned long MAINTIEN_MS = 5000;
static const unsigned long PERIODE_MS = 20;

HardwareServo servo_a;
HardwareServo servo_b;

static int palier = 0;                  // 1 a 6, voir l'entete

/* Palier 6 : du trafic RPC, et rien d'autre.
 *
 * Methode la plus creuse possible - elle ne fait rien, ne touche a aucune
 * consigne, ne nourrit aucun watchdog. Seul le transport travaille :
 * interruptions, tampons, reveils du pont. C'est exactement ce que le banc
 * ajoute et que les cinq premiers paliers n'avaient pas.
 */
static volatile unsigned long appels = 0;

bool rien(float ignore) {
  (void)ignore;
  appels++;
  return true;
}
static int dernier_us_a = -1, dernier_us_b = -1;

// ---------------------------------------------------------------------------
// Sorties

static int largeur(int angle) {          // la conversion du sketch du bras
  return 500 + (int)((float)angle / 180.0f * 2000.0f + 0.5f);
}

static void ecrire(int angle) {
  if (palier <= 1) {                     // l'API telle quelle
    servo_a.write(angle);
    servo_b.write(angle);
    return;
  }
  const int us = largeur(angle);         // notre conversion
  if (us != dernier_us_a) {              // et notre ecriture conditionnelle
    servo_a.writeMicroseconds(us);
    dernier_us_a = us;
  }
  if (us != dernier_us_b) {
    servo_b.writeMicroseconds(us);
    dernier_us_b = us;
  }
  if (palier >= 5)                       // les cinq autres voies, immobiles
    for (int k = 0; k < 5; k++)
      servo_autres[k].writeMicroseconds(largeur(REPOS_AUTRES[k]));
}

// ---------------------------------------------------------------------------
// Palier 4 : la charge par cycle du sketch du bras, a l'identique

static float d_courant[6] = { 90, 0, 0, 0, 90, 0 };
static float d_cible[6]   = { 90, 0, 0, 0, 90, 0 };
static float d_vitesse[6] = { 0, 0, 0, 0, 0, 0 };
static const float d_vmax[6] = { 180, 120, 180, 250, 250, 300 };
static const float d_amax[6] = { 1200, 800, 1200, 1700, 1700, 2000 };
static const float T = 0.020f;

static void charge_par_cycle() {
  (void)digitalRead(BROCHE_ARRET);
  (void)digitalRead(BROCHE_PRISE);
  (void)micros();

  for (int i = 0; i < 6; i++) {
    const float vmax = d_vmax[i] * T;
    const float amax = d_amax[i] * T * T;
    const float e = d_cible[i] - d_courant[i];
    float vise = e;
    if (vise >  vmax) vise =  vmax;
    if (vise < -vmax) vise = -vmax;
    const float frein = sqrtf(2.0f * amax * fabsf(e)
                              + 0.25f * amax * amax) - 0.5f * amax;
    if (vise >  frein) vise =  frein;
    if (vise < -frein) vise = -frein;
    float dv = vise - d_vitesse[i];
    if (dv >  amax) dv =  amax;
    if (dv < -amax) dv = -amax;
    d_vitesse[i] += dv;
    if (d_vitesse[i] * e > 0.0f && fabsf(d_vitesse[i]) > fabsf(e))
      d_vitesse[i] = e;
    d_courant[i] += d_vitesse[i];
  }
}

// ---------------------------------------------------------------------------
// Attente, avec ou sans la charge du palier 4

static void attendre(unsigned long duree) {
  // Aux paliers 1 a 3 on attend comme balayage_simple, avec delay(). Une
  // attente active en millis() serait deja une charge, et le palier 1 ne
  // serait plus l'equivalent du sketch qui ne vibre pas - on ne saurait
  // alors pas si c'est la charge ou la couche ajoutee qui parle.
  if (palier < 4) {
    delay(duree);
    return;
  }
  const unsigned long debut = millis();
  unsigned long cycle = 0;
  while (millis() - debut < duree) {
    if (millis() - cycle >= PERIODE_MS) {
      cycle = millis();
      charge_par_cycle();
    }
  }
}

static void annoncer(int n) {            // n va-et-vient : le numero du palier
  for (int k = 0; k < n; k++) {
    ecrire(80);
    attendre(160);
    ecrire(100);
    attendre(160);
  }
  ecrire(90);
  attendre(700);
}

static void tenir_les_trois() {
  ecrire(45);  attendre(MAINTIEN_MS);
  ecrire(90);  attendre(MAINTIEN_MS);
  ecrire(135); attendre(MAINTIEN_MS);
}

// ---------------------------------------------------------------------------

void setup() {
  pinMode(BROCHE_ARRET, INPUT);
  pinMode(BROCHE_PRISE, INPUT);
  palier = 1;
  servo_a.attach(BROCHE_A);              // sans bornes : Arduino par defaut
  servo_b.attach(BROCHE_B);
  ecrire(90);
  delay(1000);
}

void loop() {
  // Palier 1 : write(angle), rien de plus.
  palier = 1;
  annoncer(1);
  tenir_les_trois();

  // Palier 2 : nos bornes d'impulsion et notre conversion.
  servo_a.detach();
  servo_b.detach();
  servo_a.attach(BROCHE_A, 500, 2500);
  servo_b.attach(BROCHE_B, 500, 2500);
  dernier_us_a = dernier_us_b = -1;
  palier = 2;
  annoncer(2);
  tenir_les_trois();

  // Palier 3 : le pont demarre, sans trafic.
  static bool pont_demarre = false;
  if (!pont_demarre) {
    Bridge.begin();
    Monitor.begin();
    Bridge.provide("rien", rien);       // pour le palier 6
    pont_demarre = true;
  }
  palier = 3;
  annoncer(3);
  tenir_les_trois();

  // Palier 4 : notre charge par cycle, toutes les 20 ms.
  palier = 4;
  annoncer(4);
  tenir_les_trois();

  // Palier 5 : les sept voies attachees, comme le sketch du bras.
  static bool autres_attachees = false;
  if (!autres_attachees) {
    for (int k = 0; k < 5; k++)
      servo_autres[k].attach(BROCHE_AUTRES[k], 500, 2500);
    autres_attachees = true;
  }
  palier = 5;
  annoncer(5);
  tenir_les_trois();

  // Palier 6 : on tient 90 degres SANS FIN, et c'est le Linux qui fait
  // varier la seule chose qui reste - le trafic. Un palier minute ne
  // conviendrait pas : on veut pouvoir lancer et couper le marteau en
  // ecoutant, et comparer au meme instant, meme servo, meme temperature.
  palier = 6;
  annoncer(6);
  ecrire(90);
  for (;;) attendre(1000);              // la charge par cycle continue
}
