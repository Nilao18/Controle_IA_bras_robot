/*
 * test_d2 - la bibliotheque Servo sait-elle piloter D2 ?
 *
 * Pourquoi ce test. La carte route le 7eme signal servo - le deuxieme servo
 * d'inclinaison, J502 - sur D2. Or D2 est PB3, et les six sorties PWM de
 * l'UNO Q sont D3, D5, D6, D9, D10 et D11 : D2 n'en fait pas partie.
 *
 * Cela ne condamne rien d'avance. `Servo` ne passe pas forcement par
 * analogWrite : selon l'implementation du coeur, elle bascule les broches
 * depuis une interruption de timer, et alors n'importe quel GPIO convient.
 * Si au contraire elle s'appuie sur un canal de timer attache a la broche,
 * D2 ne sortira rien et la carte demandera un strap. Mieux vaut le savoir
 * avant de la faire fabriquer que apres.
 *
 * Le test se mesure lui-meme, sans oscilloscope : on commande une largeur
 * d'impulsion connue et on la relit avec pulseIn sur une autre broche.
 *
 *   CABLAGE : un fil entre D2 et D12, et un autre entre D3 et D13.
 *             D3 sert de temoin - c'est une vraie broche PWM, deja utilisee
 *             par la base, donc si D3 echoue aussi c'est le test qui est
 *             en cause et non D2.
 *
 * Lecture du resultat : les largeurs mesurees doivent suivre les consignes
 * a quelques dizaines de microsecondes pres. Une mesure a 0 ou erratique
 * sur D2 alors que D3 suit, et D2 ne convient pas.
 */

#include <Servo.h>

static const int BROCHE_TEST   = 2;    // le 7eme signal, sans PWM materiel
static const int LECTURE_TEST  = 12;
static const int BROCHE_TEMOIN = 3;    // vraie broche PWM, pour comparaison
static const int LECTURE_TEMOIN = 13;

static const int CONSIGNES[] = { 1000, 1500, 2000 };

Servo s_test, s_temoin;

static long mesurer(int broche) {
  // moyenne de cinq impulsions ; pulseIn rend 0 si rien ne vient
  long somme = 0;
  int vues = 0;
  for (int k = 0; k < 5; k++) {
    unsigned long us = pulseIn(broche, HIGH, 50000UL);
    if (us > 0) { somme += (long)us; vues++; }
  }
  return vues ? somme / vues : 0;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  pinMode(LECTURE_TEST, INPUT);
  pinMode(LECTURE_TEMOIN, INPUT);

  s_test.attach(BROCHE_TEST, 500, 2500);
  s_temoin.attach(BROCHE_TEMOIN, 500, 2500);

  Serial.println();
  Serial.println("test D2 : fil D2-D12 et fil D3-D13");
  Serial.println("consigne     D2 (teste)   D3 (temoin)");

  for (unsigned i = 0; i < sizeof(CONSIGNES) / sizeof(CONSIGNES[0]); i++) {
    const int us = CONSIGNES[i];
    s_test.writeMicroseconds(us);
    s_temoin.writeMicroseconds(us);
    delay(400);                       // le temps que quelques periodes passent
    const long a = mesurer(LECTURE_TEST);
    const long b = mesurer(LECTURE_TEMOIN);
    Serial.print("  ");
    Serial.print(us);
    Serial.print(" us  ->  ");
    Serial.print(a);
    Serial.print(" us      ");
    Serial.print(b);
    Serial.println(" us");
  }

  Serial.println();
  Serial.println("D2 suit les consignes  -> la carte est bonne telle quelle");
  Serial.println("D2 a 0 et D3 suit      -> D2 ne sort rien, il faut un strap");
  Serial.println("les deux a 0           -> le cablage ou le test, pas D2");
}

void loop() {}
