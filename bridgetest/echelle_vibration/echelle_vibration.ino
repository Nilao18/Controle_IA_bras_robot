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
 *   1. Servo.h seul : attach(broche) sans bornes, write(angle).
 *      C'est balayage_simple, celui qui ne vibre pas.
 *   2. + nos bornes et notre conversion : attach(broche, 500, 2500) et
 *      writeMicroseconds(500 + angle / 180 * 2000).
 *   3. + le pont demarre : Bridge.begin() et Monitor.begin(), sans trafic.
 *   4. + notre charge par cycle : cadence de 20 ms, deux digitalRead,
 *      micros(), et l'arithmetique de rampe des six axes - sqrtf comprise.
 *      Ecriture seulement sur changement, comme le sketch du bras.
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
#include <Servo.h>

static const int BROCHE_A = 9;
static const int BROCHE_B = 2;
static const int BROCHE_ARRET = 7;      // lue au palier 4, rien n'y est cable
static const int BROCHE_PRISE = 8;      // idem

static const unsigned long MAINTIEN_MS = 5000;
static const unsigned long PERIODE_MS = 20;

Servo servo_a;
Servo servo_b;

static int palier = 0;                  // 1 a 4, voir l'entete
static int dernier_us_a = -1, dernier_us_b = -1;

// ---------------------------------------------------------------------------
// Sorties

static int largeur(int angle) {          // la conversion du sketch du bras
  return 500 + (int)((float)angle / 180.0f * 2000.0f + 0.5f);
}

static void ecrire(int angle) {
  if (palier <= 1) {                     // Servo.h tel quel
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
  // Palier 1 : Servo.h seul.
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
    pont_demarre = true;
  }
  palier = 3;
  annoncer(3);
  tenir_les_trois();

  // Palier 4 : notre charge par cycle, toutes les 20 ms.
  palier = 4;
  annoncer(4);
  tenir_les_trois();

  // Et on recommence, pour pouvoir reecouter sans reflasher. Le pont reste
  // demarre : les paliers 1 et 2 du second tour ne sont donc plus vierges,
  // seul le PREMIER tour les donne purs.
}
