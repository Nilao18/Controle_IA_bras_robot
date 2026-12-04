/*
 * test_d2 - la bibliotheque Servo sait-elle piloter D2 ?
 *
 * Pourquoi ce test. La carte route le 7eme signal servo - le deuxieme servo
 * d'inclinaison, J502 - sur D2. Or D2 est PB3, et les six sorties PWM de
 * l'UNO Q sont D3, D5, D6, D9, D10 et D11 : D2 n'en fait pas partie.
 *
 * Aucune autre broche n'aurait fait mieux : la carte expose exactement six
 * PWM materiels et le montage en miroir demande sept signaux distincts. La
 * question n'est donc pas de corriger la carte mais de savoir comment le
 * firmware doit emettre cette impulsion. Deux cas :
 *
 *   - `Servo` bascule les broches depuis une interruption de timer, et
 *     alors n'importe quel GPIO convient : on la garde telle quelle ;
 *   - `Servo` s'appuie sur un canal de timer attache a la broche, et D2 ne
 *     sort rien : on ecrit l'impulsion a la main dans ecrire_jumeau().
 *
 * CABLAGE : un fil entre D2 et D12, un fil entre D3 et D13.
 *           Rien d'autre - ni servo, ni resistance.
 *           D3 est une vraie broche PWM et sert de temoin : si D3 echoue
 *           aussi, c'est le cablage ou le banc, pas D2.
 *
 * La mesure est faite a la main, avec digitalRead et micros() : ni
 * oscilloscope, ni pulseIn, dont la presence sur ce coeur n'est pas acquise.
 *
 * Le resultat est relevable de DEUX facons. Monitor, comme le sketch du
 * bras, et surtout une methode `mesure()` sur le Bridge, qui rend le dernier
 * releve sous forme de texte : c'est le chemin que bras_servo.py emprunte
 * tous les jours pour `ping`, donc celui dont on sait qu'il fonctionne.
 *
 *   python3 -c "
 *   from bras_servo import BrasServo
 *   with BrasServo() as m: print(m.bridge.call('mesure', timeout=10))"
 *
 * Le releve est refait en continu dans loop() et seulement range la ;
 * `mesure()` ne fait que le rendre, donc l'appel ne bloque pas le Bridge
 * pendant la seconde que prend le balayage.
 */

#include <Arduino_RouterBridge.h>
#include <Servo.h>

static const int BROCHE_TEST    = 2;    // le 7eme signal, sans PWM materiel
static const int LECTURE_TEST   = 12;
static const int BROCHE_TEMOIN  = 3;    // vraie broche PWM, pour comparer
static const int LECTURE_TEMOIN = 13;

static const int CONSIGNES[] = { 1000, 1500, 2000 };
static const int NB_CONSIGNES = 3;

static const unsigned long PATIENCE_US = 60000UL;   // trois periodes de 20 ms

Servo s_test, s_temoin;

/* Largeur d'une impulsion haute, en microsecondes.
 * Rend 0 si la broche reste basse - aucune impulsion - et -1 si elle reste
 * haute, ce qui n'est pas un signal servo non plus.
 */
static long largeur_us(int broche) {
  unsigned long t0 = micros();
  while (digitalRead(broche) == HIGH)             // attendre l'etat bas
    if (micros() - t0 > PATIENCE_US) return -1;
  t0 = micros();
  while (digitalRead(broche) == LOW)              // attendre le front montant
    if (micros() - t0 > PATIENCE_US) return 0;
  const unsigned long debut = micros();
  while (digitalRead(broche) == HIGH)             // jusqu'au front descendant
    if (micros() - debut > PATIENCE_US) return -1;
  return (long)(micros() - debut);
}

// Mediane de cinq mesures : une interruption peut allonger une lecture.
static long mesurer(int broche) {
  long v[5];
  for (int k = 0; k < 5; k++) v[k] = largeur_us(broche);
  for (int i = 1; i < 5; i++)                     // tri par insertion
    for (int j = i; j > 0 && v[j - 1] > v[j]; j--) {
      const long t = v[j]; v[j] = v[j - 1]; v[j - 1] = t;
    }
  return v[2];
}

// Periode entre deux fronts montants : doit valoir 20 ms.
static long periode_us(int broche) {
  unsigned long t0 = micros();
  while (digitalRead(broche) == HIGH)
    if (micros() - t0 > PATIENCE_US) return -1;
  t0 = micros();
  while (digitalRead(broche) == LOW)
    if (micros() - t0 > PATIENCE_US) return 0;
  const unsigned long premier = micros();
  while (digitalRead(broche) == HIGH)
    if (micros() - premier > PATIENCE_US) return -1;
  while (digitalRead(broche) == LOW)
    if (micros() - premier > PATIENCE_US) return 0;
  return (long)(micros() - premier);
}

static void dire(const char *t) { Monitor.println(t); }

static String resume = String("pas encore de releve");

String mesure() { return resume; }

void setup() {
  Bridge.begin();
  Monitor.begin();

  pinMode(LECTURE_TEST, INPUT);
  pinMode(LECTURE_TEMOIN, INPUT);
  s_test.attach(BROCHE_TEST, 500, 2500);
  s_temoin.attach(BROCHE_TEMOIN, 500, 2500);

  Bridge.provide("mesure", mesure);

  dire("");
  dire("test D2 : fil D2-D12, fil D3-D13, rien d'autre");
  dire("0 = la broche reste basse, aucune impulsion");
  dire("-1 = la broche reste haute, pas un signal servo");
}

void loop() {
  String bilan = String("");
  for (int i = 0; i < NB_CONSIGNES; i++) {
    const int us = CONSIGNES[i];
    s_test.writeMicroseconds(us);
    s_temoin.writeMicroseconds(us);
    delay(300);                       // le temps que quelques periodes passent

    const long a = mesurer(LECTURE_TEST);
    const long b = mesurer(LECTURE_TEMOIN);
    const long pa = periode_us(LECTURE_TEST);
    const long pb = periode_us(LECTURE_TEMOIN);

    const String ligne = String("consigne ") + String(us)
                       + String(" us   D2 teste ") + String((int)a)
                       + String(" us (periode ") + String((int)pa)
                       + String(")   D3 temoin ") + String((int)b)
                       + String(" us (periode ") + String((int)pb) + String(")");
    Monitor.println(ligne);
    bilan = bilan + ligne + String("\n");
  }
  resume = bilan;
  dire("---");
  dire("D2 suit les consignes a quelques dizaines d'us -> `Servo` suffit");
  dire("D2 a 0 et D3 suit -> D2 ne sort rien, impulsion a ecrire a la main");
  dire("les deux a 0 -> le cablage ou le banc, pas D2");
  delay(5000);
}
