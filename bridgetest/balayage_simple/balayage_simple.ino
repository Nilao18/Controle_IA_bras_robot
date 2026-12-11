/* Balayage minimal : rien que Servo.h, rien que le MCU.
 *
 * Test de controle, pour isoler la vibration des servos d'inclinaison. Le
 * sketch du bras empile une rampe en vitesse et acceleration, un pont RPC
 * vers le Linux, un watchdog, un verrou d'arret, une ecriture conditionnelle
 * et un facteur de vitesse. Tout cela a ete mesure et semble propre, mais
 * une mesure ne vaut que ce que vaut son instrument : le seul moyen de
 * blanchir vraiment cette pile est de ne pas l'utiliser.
 *
 * Ici il n'y a donc QUE la bibliotheque Servo et deux write(). Pas de
 * Bridge, pas de Monitor, rien cote Linux, aucun fil de securite. Si un
 * servo vibre dans ces conditions, la cause est dans le servo ou dans
 * l'environnement electrique du banc, et nulle part dans notre code.
 *
 * CABLAGE
 *
 *     servo A  signal -> D9
 *     servo B  signal -> D2
 *     les deux +      -> + de l'alimentation, 5,0 V, via le fusible
 *     les deux -      -> - de l'alimentation ET une broche GND de l'UNO Q
 *
 * Les masses DOIVENT etre reliees : sans cela l'impulsion n'a pas de
 * reference et le servo part n'importe ou.
 *
 * Pas de cavalier D7 ni D8 : ce sketch ne les lit pas. Pas de D4 non plus -
 * la carte de puissance n'est pas branchee, donc rien a activer.
 *
 * DEROULEMENT, en boucle
 *
 *     1. montee 0 -> 180 degres, un degre toutes les 15 ms ;
 *     2. descente 180 -> 0 ;
 *     3. maintiens de 4 s a 0, 45, 90, 135 puis 180 degres.
 *
 * Les deux servos recoivent LE MEME angle, sans miroir : c'est ce qu'il faut
 * pour comparer un ancien et un neuf dans des conditions identiques. Ne les
 * accouple donc pas mecaniquement avec ce sketch.
 *
 * CE QU'IL FAUT ECOUTER
 *
 * Les maintiens, et surtout ceux de 45, 90 et 135 degres. Aux extremites, un
 * servo pousse contre sa butee interne et grogne de facon parfaitement
 * normale : 0 et 180 ne prouvent rien.
 *
 * attach() est appele SANS bornes d'impulsion, donc avec celles d'Arduino -
 * 544 a 2400 us - et non les 500 a 2500 du sketch du bras. C'est voulu :
 * on veut le comportement le plus standard possible, sans aucun de nos
 * reglages.
 *
 * Pendant un maintien, plus rien n'est ecrit. La bibliotheque entretient
 * seule le train d'impulsions.
 *
 * POUR REVENIR AU BRAS
 *
 *     cd ~/bridgetest && arduino-cli compile --fqbn arduino:zephyr:unoq \
 *                        --upload sketch/
 */

#include <Servo.h>

static const int BROCHE_A = 9;
static const int BROCHE_B = 2;

static const int PAS_MS = 15;                  // exemple Sweep d'Arduino
static const unsigned long MAINTIEN_MS = 4000;

Servo servo_a;
Servo servo_b;

static void ecrire(int angle) {
  servo_a.write(angle);
  servo_b.write(angle);
}

void setup() {
  servo_a.attach(BROCHE_A);
  servo_b.attach(BROCHE_B);
  ecrire(90);
  delay(1000);
}

void loop() {
  for (int p = 0; p <= 180; p++) {
    ecrire(p);
    delay(PAS_MS);
  }
  for (int p = 180; p >= 0; p--) {
    ecrire(p);
    delay(PAS_MS);
  }

  // Un seul write par position, puis le silence : c'est l'etat ou la
  // vibration se juge.
  ecrire(0);   delay(MAINTIEN_MS);
  ecrire(45);  delay(MAINTIEN_MS);
  ecrire(90);  delay(MAINTIEN_MS);
  ecrire(135); delay(MAINTIEN_MS);
  ecrire(180); delay(MAINTIEN_MS);
}
