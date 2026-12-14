#include <Adafruit_seesaw.h>
#include <MeAuriga.h>
#include <ArduinoJson.h>
#include "LedRing.h"
#include "Buzzer.h"

/*
  Projet de session - Compétition de robots autonomes

  Mission (commande « GO ») :
    20  Démarrage      : arc-en-ciel 3 s, rouge « 3 », jaune « 2 », vert « 1 », puis « GO!Boy »
    30  Recherche      : avance tout droit jusqu'à la ligne qui croise son chemin
    50  Virage         : tourne à gauche sur la ligne
    40  Suivi de ligne : jusqu'à voir la boîte à 50 cm                -> Checkpoint A
    60  Approche colis : quitte la ligne, s'arrête à 20 cm             -> Checkpoint B (colis orange)
    70  Demi-tour      : pivote 180°, puis reprend la ligne (état 30 -> 40)
    80  Attentif       : un objet de signalisation est devant (T qui approche)
    90  Vérification   : regarde d'un côté puis de l'autre             -> Checkpoint C + x
    100 Stationnement  : T sans issue -> se stationne, dépose le colis -> Checkpoint E (colis vert)
    110 Manuel         : WASD jusqu'à 10 cm de l'objet                 -> Checkpoint F
    120 Terminé        : commande « STOP », arc-en-ciel
*/

#pragma region Configuration
// ================== PARAMÈTRES LIÉS AU NUMÉRO D'ÉTUDIANT ==================
// Numéro d'étudiant PAIR -> regarde à DROITE en premier à un T. IMPAIR -> à GAUCHE.
const bool NUMERO_ETUDIANT_PAIR = false;
// Avant-dernier chiffre PAIR -> le DEVANT de l'anneau sert à l'avancement (checkpoints)
// et le DERRIÈRE à l'état du colis. IMPAIR -> l'inverse.
const bool AVANT_DERNIER_CHIFFRE_PAIR = true;

// ================== ANNEAU DE LED ==================
// Positions (1 à 12) des LED de chaque secteur, dans l'ordre d'allumage des checkpoints.
// À ajuster selon l'orientation de la carte Auriga sur votre robot.
const int SECTEUR_AVANT[6] = { 1, 2, 3, 4, 5, 6 };
const int SECTEUR_ARRIERE[6] = { 7, 8, 9, 10, 11, 12 };

// ================== TRACÉ ==================
// Le tracé peut être en miroir : mettre false pour tourner à droite sur la première ligne.
const bool PREMIER_VIRAGE_A_GAUCHE = true;

// ================== VITESSES (PWM) ==================
const int VITESSE_MIN = 50;
const int VITESSE_MAX = 255;
const int VITESSE_RECHERCHE = 80;      // départ : ligne droite jusqu'au T (lent pour ne pas dépasser la ligne)
const int VITESSE_LENTE = 80;        // approche de la boîte, reprise de ligne
const int VITESSE_AVANCE = 100;      // petites avances avant un pivot
const int VITESSE_PIVOT = 110;       // pivots précis (gyro) et mode manuel
const int VITESSE_PIVOT_LENTE = 75;  // fin de pivot (moins de dépassement)
const int VITESSE_VIRAGE = 65;       // pivot qui cherche la ligne
const int VITESSE_CALIBRATION = 70;     // lent : chaque capteur doit avoir le temps de voir la ligne
const float FACTEUR_ATTENTIF = 0.6;  // vitesse en mode attentif = croisière x facteur

// ================== DISTANCES (cm) ==================
const float DIST_BOITE_A = 50.0;              // Checkpoint A : boîte vue à 50 cm devant
const float DIST_COLIS = 20.0;                // s'arrête à 20 cm de la boîte (Checkpoint B)
const float DIST_RALENTIR = 35.0;             // ralentit en approchant de la boîte
const float DIST_ATTENTIF = 50.0;             // objet de signalisation -> mode attentif
const float DIST_BLOQUE = 30.0;               // côté bloqué si objet à moins de 30 cm
const float DIST_ARRET_STATIONNEMENT = 12.0;  // sécurité : arrêt si objet devant au stationnement
const float DIST_OBJET_FINAL = 10.0;          // Checkpoint F en mode manuel

// ================== TEMPS (ms) ==================
const unsigned long AVANCE_VIRAGE_MS = 150;         // avance avant le premier virage (roues sur la ligne)
const unsigned long AVANCE_T_MS = 150;              // avance avant de regarder à un T (roues sur le T)
const unsigned long AVANCE_STATIONNEMENT_MS = 0;    // avance entre les deux lignes du stationnement (0 : pas de stationnement sur votre tracé)
const unsigned long PERTE_LIGNE_MS = 150;           // ligne perdue depuis ce délai -> virage ou fin de ligne
const unsigned long DELAI_MESURE_MS = 250;          // stabilisation avant de mesurer un côté
const unsigned long TIMEOUT_REPRISE_MS = 4000;      // reprise de ligne après le demi-tour
const unsigned long RECUL_MAX_MS = 3000;            // demi-tour : recul max pour retrouver le bout de la ligne
const unsigned long RECUL_APRES_LIGNE_MS = 150;     // demi-tour : recul après avoir revu la ligne
const unsigned long TIMEOUT_APPROCHE_MS = 4000;     // approche de la boîte sans ligne
const unsigned long IGNORER_T_MS = 400;             // pas de détection de T juste après un embranchement
const unsigned long IGNORER_BOITE_MS = 1500;        // après le premier virage : ignore les objets (boîte près du croisement)
const unsigned long DUREE_LED_A_MS = 3000;          // LED 2 et 9 rouges au Checkpoint A
const unsigned long DUREE_KLAXON_MS = 400;
const unsigned long PERIODE_ULTRASON_MS = 60;
const unsigned long PERIODE_TELEMETRIE_MS = 1000;
const unsigned long PERIODE_ARC_EN_CIEL_MS = 40;

// ================== CAPTEUR DE LIGNE ==================

const int ECART_MIN_CALIBRATION = 200;  // écart min/max minimal de chaque capteur pour accepter la calibration
const int SEUIL_NOIR = 150;             // valeur normalisée (0-1000) au-dessus de laquelle un capteur voit la ligne
const int BRUIT_CAPTEUR = 60;           // valeurs normalisées ignorées dans le calcul de la position
// Votre capteur donne une valeur BASSE sur le noir : true. (Vérif. : après C, « capt » ~0 sur le fond blanc.)
const bool CAPTEUR_BAS_SUR_NOIR = true;
const bool LIGNE_BLANCHE = false;        // true : ligne blanche sur fond noir
// true si le capteur 4 est du côté GAUCHE du robot. Si le robot s'éloigne de la ligne au lieu de la suivre : false.
bool capteur4AGauche = false;  // false : capteur 4 à droite (vérifié sur le robot). INVERSER le change en direct
const float SEUIL_POS_VIRAGE = 700;     // ligne perdue sur le côté -> virage ; sinon -> fin de ligne
const unsigned long FENETRE_T_MS = 150;
const unsigned long FENETRE_BRANCHE_MS = 100;    // attentif : délai pour distinguer un T en biais d'une branche
const unsigned long AVANCE_DEJA_FAITE_MS = 60;   // avance retirée après ce délai  // les 2 capteurs extrêmes noirs dans cette fenêtre -> T

// ================== GYROSCOPE / PIVOTS ==================
const float KP_CAP = 4.0;              // correction de cap en ligne droite (PWM par degré)
const float TOLERANCE_PIVOT = 3.0;     // degrés
const float ANGLE_MIN_PREMIER = 30.0;  // premier virage : angle minimal avant d'accepter la ligne
const float ANGLE_MAX_PREMIER = 150.0;
const float ANGLE_MIN_BRANCHE = 45.0;   // branche d'un seul côté : angle minimal avant d'accepter la ligne
const float ANGLE_MAX_COIN = 360.0;  // virage à angle droit : angle max avant d'abandonner
const unsigned long RECUL_RECHERCHE_MS = 700;   // ligne perdue : recul max pour la retrouver
const unsigned long PRUDENT_MS = 1500;          // après avoir retrouvé la ligne : vitesse lente pendant ce temps
const float FACTEUR_COURBE = 0.6;               // ralentit dans les courbes (0 = jamais, 1 = beaucoup)
const float ANGLE_BALAYAGE = 35.0;   // alignement après un T si la ligne n'est pas sous les capteurs
#pragma endregion


#pragma region Declarations
#define PULSE 9
#define RATIO 39.267
#define NB_IR 5

MeUltrasonicSensor ultraSensor(PORT_10);

LedRing led;
Buzzer buzzer;
Adafruit_seesaw ss;
MeGyro gyro(0, 0x69);

MeEncoderOnBoard encoderRight(SLOT1);
MeEncoderOnBoard encoderLeft(SLOT2);

// La valeur de chaque état est celle envoyée dans la télémétrie (champ « etat »)
enum Etat {
  ATTENTE = 0,
  CALIBRATION = 10,
  DEMARRAGE = 20,
  RECHERCHE_LIGNE = 30,
  SUIVI_LIGNE = 40,
  VIRAGE = 50,
  APPROCHE_COLIS = 60,
  DEMI_TOUR = 70,
  ATTENTIF = 80,
  VERIFICATION = 90,
  STATIONNEMENT = 100,
  MANUEL = 110,
  TERMINE = 120
};

enum ModeVirage {
  VIRAGE_PREMIER,    // première ligne croisée : avance puis tourne pour suivre le tracé
  VIRAGE_COIN,       // angle droit / courbe serrée : pivote jusqu'à retrouver la ligne
  VIRAGE_ALIGNEMENT, // après un T : s'aligne sur la nouvelle portion du tracé
  VIRAGE_BRANCHE     // branche perpendiculaire d'un seul côté (coin ou embranchement) : avance puis tourne
};

enum EvenementLigne {
  EVT_AUCUN,
  EVT_T,         // embranchement en T (les deux capteurs extrêmes voient la ligne)
  EVT_VIRAGE,    // ligne perdue sur un côté
  EVT_FIN_LIGNE, // ligne perdue alors qu'elle était centrée
  EVT_BRANCHE    // ligne large d'un seul côté : branche perpendiculaire
};

// Numéros de checkpoint (A = 1, B = 2, ...)
const int CP_A = 1;
const int CP_B = 2;
const int CP_C = 3;
const int CP_E = 5;
const int CP_F = 6;

const int DROITE = 1;   // pivot horaire
const int GAUCHE = -1;  // pivot antihoraire
const int PREMIER_COTE = NUMERO_ETUDIANT_PAIR ? DROITE : GAUCHE;

const int* SECTEUR_AVANCEMENT = AVANT_DERNIER_CHIFFRE_PAIR ? SECTEUR_AVANT : SECTEUR_ARRIERE;
const int* SECTEUR_COLIS = AVANT_DERNIER_CHIFFRE_PAIR ? SECTEUR_ARRIERE : SECTEUR_AVANT;

// ---- Machine à états ----
Etat etat = ATTENTE;
int sousEtat = 0;
bool entreeEtat = true;
unsigned long etatDebut = 0;
unsigned long sousEtatDebut = 0;

ModeVirage modeVirage = VIRAGE_COIN;
int directionVirage = GAUCHE;
Etat etatApresVirage = SUIVI_LIGNE;

unsigned long currentTime;
bool debugMode = false;

// ---- Mission ----
bool missionActive = false;
bool chronoActif = false;
unsigned long chronoDebut = 0;
unsigned long chronoValeur = 0;

int dernierCheckpoint = 0;  // nombre de LED d'avancement allumées
int nbT = 0;                // x dans « C + x »
bool premierVirageFait = false;
bool colisCharge = false;
bool colisDepose = false;
bool cpEFait = false;
bool cpFFait = false;
bool repriseLigne = false;  // recherche de ligne après un demi-tour (pas de virage)
bool calibrationFaite = false;

int coteCourant = GAUCHE;
bool virageVuBlanc = false;  // premier virage : les capteurs ont quitté la ligne croisée
float capArriveeT = 0;
unsigned long debutSansObjet = 0;
unsigned long ignorerTJusqua = 0;
unsigned long finPremierVirage = 0;
bool tDepasse = false;  // T reconnu en perdant la ligne (déjà dépassé)
float capRetour = 0;    // demi-tour : cap opposé à celui de l'approche de la boîte
unsigned long debutBranche = 0;  // mode attentif : branche d'un seul côté vue à ce moment
int directionBranche = DROITE;
bool brancheTardive = false;
unsigned long prudentJusqua = 0;    // suivi lent jusqu'à ce moment
unsigned long finDernierCoin = 0;
int tentativeCoin = 0;              // pertes de ligne rapprochées au même endroit

// ---- Mode manuel ----
char cmdManuelle = 'T';
char cmdManuellePrecedente = 0;

// ---- Vitesse et PID ----
int vitesseCroisiere = 100;  // « p,x »

double kp = 0.12;  // réglables en direct avec KP,x / KI,x / KD,x
double ki = 0;
double kd = 0.5;
const float LIMITE_INTEGRALE = 1000;

float pidIntegrale = 0;
float pidErreurPrecedente = 0;
unsigned long pidTempsPrecedent = 0;

// ---- Gyroscope : cap cumulé (sans saut à ±180°) ----
float capTotal = 0;
float dernierAngleZ = 0;
float signeDroite = 1.0;  // +1 si l'angle Z augmente quand le robot tourne à droite (appris pendant les pivots)
float capCible = 0;

float pivotAngleCible = 0;
int pivotDirection = DROITE;
float pivotCapDepart = 0;
unsigned long pivotDebut = 0;

// ---- Capteurs ----
struct LineSensor {
  int valMin = 1023;
  int valMax = 0;
  int val = 0;
  int normalizedVal = 0;
  unsigned long dernierNoir = 0;
};

LineSensor sensor[NB_IR];
float dernierePosition = 0;
unsigned long debutPerteLigne = 0;

float distance = 400;
unsigned long tempsBoucleMax = 0;  // ms, affiché par DEBOGUER puis remis à 0

// ---- LED et klaxon ----
bool ledsAJour = true;
unsigned long finLedsA = 0;
unsigned long finKlaxon = 0;
#pragma endregion


#pragma region Prototypes
void changeEtat(Etat nouvelEtat);
void setSousEtat(int n);
void stateManager();
void etatAttente();
void etatCalibration();
void etatDemarrage();
void etatRechercheLigne();
void etatSuiviLigne();
void etatVirage();
void etatApprocheColis();
void etatDemiTour();
void etatAttentif();
void etatVerification();
void etatStationnement();
void etatManuel();
void etatTermine();
void lancerVirage(ModeVirage mode, int direction, Etat etatSuivant);
void finVirage();
void traiterEvenementLigne(EvenementLigne evt, Etat etatRetour);
EvenementLigne suivreLigne(int vitesse);
void reinitialiserSuivi();
bool tDetecte();
bool ligneAuCentre(int direction);
void cheminTrouve();
void demarrerMission();
void arreterMission();
void validerCheckpoint(int cp);
unsigned long getChrono();
void moteurs(int gauche, int droite);
void arreter();
void pivoter(int vitesse, int direction);
void avancerCap(int vitesse);
void updateCap();
void pivotDemarrer(float angle, int direction);
float pivotAngleFait();
bool pivotTermine(int vitesse);
void lireCapteurs();
bool estNoir(int i);
int nbNoirs();
float getLinePos();
float computePID(float position);
void resetPID();
void scanDistance();
float lireDistanceCm();
void gererLeds();
void afficherLedsMission();
void gererBuzzer();
void klaxonner();
void telemetrie();
void envoyerTelemetrie(bool periodique, int etatEnvoye, int cp);
void sendJsonData();
void debugModeOn();
void encoderConfig();
void serialEvent();
void parseData(String& receivedData);
void gererCommandeSimple(const String& cmdRecue);
void gererCommandeComposee(const String& actionRecue, const String& parametre);
int decouperEntiers(const String& texte, int valeurs[], int maxValeurs);
void commandeManuelle(char cmd);
#pragma endregion


#pragma region Main
void setup() {
  Serial.begin(115200);

  encoderConfig();
  led.begin();
  buzzer.begin();
  gyro.begin();  // le robot doit être immobile (calibration du gyroscope)

  led.turnOff();

  if (!ss.begin()) {
    Serial.println(F("Erreur : capteur de ligne (seesaw) introuvable."));
    while (1)
      ;
  }

  currentTime = millis();
  gyro.update();
  dernierAngleZ = gyro.getAngleZ();
  scanDistance();

  Serial.println(F("Main setup completed."));
  changeEtat(ATTENTE);
}

void loop() {
  static unsigned long debutBouclePrecedente = 0;
  currentTime = millis();
  unsigned long dureeBoucle = currentTime - debutBouclePrecedente;
  if (debutBouclePrecedente != 0 && dureeBoucle > tempsBoucleMax) tempsBoucleMax = dureeBoucle;
  debutBouclePrecedente = currentTime;
  gyro.update();
  updateCap();
  encoderLeft.loop();
  encoderRight.loop();

  serialEvent();
  scanDistance();
  lireCapteurs();

  stateManager();

  gererLeds();
  gererBuzzer();
  telemetrie();

  if (debugMode) debugModeOn();
}
#pragma endregion


#pragma region appState
void changeEtat(Etat nouvelEtat) {
  etat = nouvelEtat;
  sousEtat = 0;
  entreeEtat = true;
  etatDebut = currentTime;
  sousEtatDebut = currentTime;
  ledsAJour = true;

  if (nouvelEtat == MANUEL) cmdManuelle = 'T';  // le robot s'arrête en entrant en mode manuel

  // Télémétrie : un message à chaque entrée dans un état
  envoyerTelemetrie(false, (int)etat, 0);
}

void setSousEtat(int n) {
  sousEtat = n;
  sousEtatDebut = currentTime;
}

void stateManager() {
  switch (etat) {
    case ATTENTE: etatAttente(); break;
    case CALIBRATION: etatCalibration(); break;
    case DEMARRAGE: etatDemarrage(); break;
    case RECHERCHE_LIGNE: etatRechercheLigne(); break;
    case SUIVI_LIGNE: etatSuiviLigne(); break;
    case VIRAGE: etatVirage(); break;
    case APPROCHE_COLIS: etatApprocheColis(); break;
    case DEMI_TOUR: etatDemiTour(); break;
    case ATTENTIF: etatAttentif(); break;
    case VERIFICATION: etatVerification(); break;
    case STATIONNEMENT: etatStationnement(); break;
    case MANUEL: etatManuel(); break;
    case TERMINE: etatTermine(); break;
  }
}

// ---------- 0 : Attente ----------
void etatAttente() {
  if (entreeEtat) {
    entreeEtat = false;
    arreter();
  }
}

// ---------- 10 : Calibration (360° sur lui-même) ----------
void etatCalibration() {
  if (entreeEtat) {
    entreeEtat = false;
    for (int i = 0; i < NB_IR; i++) {
      sensor[i].valMin = 1023;
      sensor[i].valMax = 0;
    }
    pivotDemarrer(360, DROITE);
  }

  // Les min/max sont mis à jour dans lireCapteurs() pendant cet état
  if (pivotTermine(VITESSE_CALIBRATION)) {
    calibrationFaite = true;
    for (int i = 0; i < NB_IR; i++) {
      if (sensor[i].valMax - sensor[i].valMin < ECART_MIN_CALIBRATION) calibrationFaite = false;
    }

    Serial.println(calibrationFaite ? F("Calibration terminee.") : F("Calibration ratee : un capteur n'a pas vu la ligne. Centrer les roues sur la ligne et refaire C."));
    for (int i = 0; i < NB_IR; i++) {
      Serial.print(F("  capteur "));
      Serial.print(i);
      Serial.print(F(" min="));
      Serial.print(sensor[i].valMin);
      Serial.print(F(" max="));
      Serial.println(sensor[i].valMax);
    }
    changeEtat(ATTENTE);
  }
}

// ---------- 20 : Démarrage (6 s) ----------
void etatDemarrage() {
  static unsigned long derniereAnim = 0;
  unsigned long ecoule = currentTime - etatDebut;

  if (entreeEtat) {
    entreeEtat = false;
    arreter();
  }

  if (ecoule < 3000) {
    if (currentTime - derniereAnim >= PERIODE_ARC_EN_CIEL_MS) {
      derniereAnim = currentTime;
      led.rainbow();
    }
  } else if (ecoule < 4000) {
    if (sousEtat == 0) {
      setSousEtat(1);
      led.displayAll(255, 0, 0);
      Serial.println("3");
    }
  } else if (ecoule < 5000) {
    if (sousEtat == 1) {
      setSousEtat(2);
      led.displayAll(255, 180, 0);
      Serial.println("2");
    }
  } else if (ecoule < 6000) {
    if (sousEtat == 2) {
      setSousEtat(3);
      led.displayAll(0, 255, 0);
      Serial.println("1");
    }
  } else {
    led.turnOff();
    Serial.println("GO!Boy");

    // Le chronomètre démarre quand le robot se met à avancer
    chronoDebut = currentTime;
    chronoValeur = 0;
    chronoActif = true;

    repriseLigne = false;
    changeEtat(RECHERCHE_LIGNE);
  }
}

// ---------- 30 : Recherche de ligne (tout droit) ----------
void etatRechercheLigne() {
  if (entreeEtat) {
    entreeEtat = false;
    capCible = repriseLigne ? capRetour : capTotal;  // reprise : cap opposé à l'approche
    reinitialiserSuivi();
    if (!repriseLigne && nbNoirs() == NB_IR) {
      Serial.println(F("Erreur : les 5 capteurs voient la ligne au depart. Verifier C et CAPTEUR_BAS_SUR_NOIR."));
      missionActive = false;
      changeEtat(ATTENTE);
      return;
    }
  }

  // Deux lectures de suite pour éviter une fausse détection (ombre de la boîte, reflet)
  static int lecturesLigne = 0;
  lecturesLigne = (nbNoirs() > 0) ? lecturesLigne + 1 : 0;

  if (lecturesLigne >= 2) {
    lecturesLigne = 0;
    if (repriseLigne) {
      // Après le demi-tour : la ligne est droit devant, on la suit directement
      repriseLigne = false;
      prudentJusqua = currentTime + PRUDENT_MS;  // repart doucement sur la ligne
      changeEtat(SUIVI_LIGNE);
    } else {
      lancerVirage(VIRAGE_PREMIER, PREMIER_VIRAGE_A_GAUCHE ? GAUCHE : DROITE, SUIVI_LIGNE);
    }
    return;
  }

  if (repriseLigne && currentTime - etatDebut >= TIMEOUT_REPRISE_MS) {
    // Dernier recours : chercher la ligne en pivotant
    repriseLigne = false;
    lancerVirage(VIRAGE_COIN, DROITE, SUIVI_LIGNE);
    return;
  }

  avancerCap(repriseLigne ? VITESSE_LENTE : VITESSE_RECHERCHE);
}

// ---------- 40 : Suivi de ligne ----------
void etatSuiviLigne() {
  if (entreeEtat) {
    entreeEtat = false;
    reinitialiserSuivi();
  }

  // Checkpoint A : la boîte est à 50 cm devant (à l'aller seulement)
  bool chercherBoite = missionActive && premierVirageFait && !colisCharge && dernierCheckpoint < CP_A
                       && currentTime - finPremierVirage >= IGNORER_BOITE_MS;
  if (chercherBoite && distance <= DIST_BOITE_A) {
    validerCheckpoint(CP_A);
    changeEtat(APPROCHE_COLIS);
    return;
  }

  // Objet de signalisation devant : un embranchement approche
  bool chercherSignalisation = !missionActive || (colisCharge && !colisDepose);
  if (chercherSignalisation && distance <= DIST_ATTENTIF) {
    changeEtat(ATTENTIF);
    return;
  }

  traiterEvenementLigne(suivreLigne(vitesseCroisiere), SUIVI_LIGNE);
}

// ---------- 50 : Virage ----------
void lancerVirage(ModeVirage mode, int direction, Etat etatSuivant) {
  modeVirage = mode;
  directionVirage = direction;
  etatApresVirage = etatSuivant;
  changeEtat(VIRAGE);
}

void finVirage() {
  arreter();
  if (modeVirage == VIRAGE_PREMIER) {
    premierVirageFait = true;
    finPremierVirage = currentTime;
  }
  if (modeVirage != VIRAGE_COIN) ignorerTJusqua = currentTime + IGNORER_T_MS;
  if (modeVirage == VIRAGE_COIN) {
    finDernierCoin = currentTime;
    prudentJusqua = currentTime + PRUDENT_MS;
  }
  changeEtat(etatApresVirage);
}

void etatVirage() {
  if (entreeEtat) {
    entreeEtat = false;
    capCible = capTotal;
    if (modeVirage == VIRAGE_COIN) {
      arreter();
      tentativeCoin = (currentTime - finDernierCoin < 3000) ? tentativeCoin + 1 : 1;
    } else if (modeVirage == VIRAGE_ALIGNEMENT) {
      arreter();
      pivotDemarrer(ANGLE_BALAYAGE, directionVirage);
    }
  }

  switch (modeVirage) {
    case VIRAGE_PREMIER:
    case VIRAGE_BRANCHE:
      if (sousEtat == 0) {
        // Avance pour placer le centre de rotation sur la ligne
        avancerCap(VITESSE_AVANCE);
        unsigned long avance = AVANCE_VIRAGE_MS;
        if (brancheTardive) avance = (avance > AVANCE_DEJA_FAITE_MS) ? avance - AVANCE_DEJA_FAITE_MS : 0;
        if (currentTime - sousEtatDebut >= avance) {
          brancheTardive = false;
          arreter();
          pivotDemarrer(ANGLE_MAX_PREMIER, directionVirage);
          virageVuBlanc = false;
          setSousEtat(1);
        }
      } else {
        // Les capteurs quittent d'abord la ligne croisée, puis la retrouvent en pivotant
        // Branche : la ligne d'arrivée peut continuer, on exige seulement un angle minimal
        if (nbNoirs() == 0 || modeVirage == VIRAGE_BRANCHE) virageVuBlanc = true;
        float angleMin = (modeVirage == VIRAGE_BRANCHE) ? ANGLE_MIN_BRANCHE : ANGLE_MIN_PREMIER;
        if (virageVuBlanc && pivotAngleFait() >= angleMin && ligneAuCentre(directionVirage)) {
          finVirage();
        } else if (pivotTermine(VITESSE_VIRAGE)) {
          finVirage();  // filet de sécurité : le suivi de ligne prendra le relais
        }
      }
      break;

    case VIRAGE_COIN:
      if (sousEtat == 0) {
        // 1) Recule sur son propre chemin jusqu'à revoir la ligne
        if (nbNoirs() > 0) {
          arreter();
          if (tentativeCoin == 1) {
            finVirage();  // repart lentement sur la ligne retrouvée
          } else {
            // Déjà perdue ici : on pivote vers le côté de la ligne avant de repartir (30°, 60°, 90°)
            pivotDemarrer(min(30 * (tentativeCoin - 1), 90), directionVirage);
            setSousEtat(2);
          }
        } else if (currentTime - sousEtatDebut >= RECUL_RECHERCHE_MS) {
          arreter();
          pivotDemarrer(ANGLE_MAX_COIN, directionVirage);  // 2) dernier recours : pivot sur place
          setSousEtat(1);
        } else {
          avancerCap(-VITESSE_LENTE);
        }
      } else if (sousEtat == 1) {
        if (nbNoirs() > 0) {
          finVirage();
        } else if (pivotTermine(VITESSE_VIRAGE)) {
          Serial.println(F("Ligne perdue (virage). Utiliser MAN."));
          changeEtat(ATTENTE);
        }
      } else {
        if (pivotTermine(VITESSE_VIRAGE)) finVirage();
      }
      break;

    case VIRAGE_ALIGNEMENT:
      // Normalement la ligne est déjà sous les capteurs après le pivot de 90°
      if (nbNoirs() > 0) {
        finVirage();
      } else if (pivotTermine(VITESSE_PIVOT_LENTE)) {
        if (sousEtat == 0) {
          pivotDemarrer(2 * ANGLE_BALAYAGE, -directionVirage);
          setSousEtat(1);
        } else {
          finVirage();
        }
      }
      break;
  }
}

// ---------- 60 : Approche du colis ----------
void etatApprocheColis() {
  if (entreeEtat) {
    entreeEtat = false;
    reinitialiserSuivi();
  }

  bool arrive = distance <= DIST_COLIS;
  if (sousEtat == 1 && currentTime - sousEtatDebut >= TIMEOUT_APPROCHE_MS) arrive = true;  // sécurité

  if (arrive) {
    arreter();
    colisCharge = true;
    ledsAJour = true;
    validerCheckpoint(CP_B);
    changeEtat(DEMI_TOUR);
    return;
  }

  int vitesse = (distance <= DIST_RALENTIR) ? VITESSE_LENTE : vitesseCroisiere;

  if (sousEtat == 0) {
    // Suit la ligne tant qu'elle existe, puis continue tout droit
    EvenementLigne evt = suivreLigne(vitesse);
    if (evt == EVT_FIN_LIGNE || evt == EVT_VIRAGE) {
      capCible = capTotal;
      setSousEtat(1);
    }
  } else {
    avancerCap(vitesse);
  }
}

// ---------- 70 : Demi-tour ----------
void etatDemiTour() {
  if (entreeEtat) {
    entreeEtat = false;
    arreter();
  }

  if (sousEtat == 0) {
    if (currentTime - sousEtatDebut >= 150) {  // laisse le robot s'immobiliser
      pivotDemarrer(180, DROITE);
      // Cap exactement opposé à l'approche : le robot refera son trajet à l'envers jusqu'à la ligne
      capRetour = capTotal + 180.0 * signeDroite * DROITE;
      setSousEtat(1);
    }
  } else if (pivotTermine(VITESSE_PIVOT)) {
    repriseLigne = true;
    changeEtat(RECHERCHE_LIGNE);
  }
}

// ---------- 80 : Attentif ----------
void etatAttentif() {
  if (entreeEtat) {
    entreeEtat = false;
    debutSansObjet = 0;
    debutBranche = 0;
    reinitialiserSuivi();
  }

  // Fausse alerte : l'objet n'est plus devant depuis 1 s
  if (distance > DIST_ATTENTIF + 20) {
    if (debutSansObjet == 0) debutSansObjet = currentTime;
    if (currentTime - debutSansObjet >= 1000) {
      changeEtat(SUIVI_LIGNE);
      return;
    }
  } else {
    debutSansObjet = 0;
  }

  int vitesse = max(VITESSE_LENTE, (int)(vitesseCroisiere * FACTEUR_ATTENTIF));
  EvenementLigne evt = suivreLigne(vitesse);

  // Un embranchement est annoncé : si la ligne disparaît, c'est qu'on est au T
  // (seulement si l'objet est vraiment devant : sinon c'est un coin, géré normalement)
  // Branche d'un seul côté : on attend un court instant. Si l'autre côté apparaît aussi, c'est un
  // T abordé en biais (suivreLigne renverra EVT_T). Sinon : embranchement d'un côté (l'objet bloque
  // le chemin tout droit), on tourne vers la branche et ça compte comme un checkpoint.
  if (evt == EVT_BRANCHE) {
    if (debutBranche == 0) {
      debutBranche = currentTime;
      directionBranche = dernierePosition > 0 ? GAUCHE : DROITE;
    }
    evt = EVT_AUCUN;
  }
  if (debutBranche != 0 && evt == EVT_AUCUN && currentTime - debutBranche >= FENETRE_BRANCHE_MS) {
    debutBranche = 0;
    validerCheckpoint(CP_C + nbT);
    nbT++;
    brancheTardive = true;  // le robot a déjà un peu avancé : avance réduite avant le pivot
    lancerVirage(VIRAGE_BRANCHE, directionBranche, SUIVI_LIGNE);
    return;
  }
  if (evt == EVT_T) debutBranche = 0;
  if ((evt == EVT_VIRAGE || evt == EVT_FIN_LIGNE) && distance <= DIST_ATTENTIF) {
    evt = EVT_T;
    tDepasse = true;  // la ligne est déjà dépassée : pas d'avance avant de pivoter
  }

  traiterEvenementLigne(evt, ATTENTIF);
}

// ---------- 90 : Vérification (embranchement en T) ----------
void etatVerification() {
  if (entreeEtat) {
    entreeEtat = false;
    arreter();
    capArriveeT = capTotal;
    capCible = capTotal;
    coteCourant = PREMIER_COTE;
  }

  switch (sousEtat) {
    case 0:  // avance pour placer le centre de rotation sur le T
      avancerCap(VITESSE_AVANCE);
      if (tDepasse || currentTime - sousEtatDebut >= AVANCE_T_MS) {
        tDepasse = false;
        arreter();
        pivotDemarrer(90, coteCourant);
        setSousEtat(1);
      }
      break;

    case 1:  // regarde le premier côté
      if (pivotTermine(VITESSE_PIVOT)) setSousEtat(2);
      break;

    case 2:  // mesure
      arreter();
      if (currentTime - sousEtatDebut >= DELAI_MESURE_MS) {
        Serial.print(coteCourant == GAUCHE ? F("T : gauche = ") : F("T : droite = "));
        Serial.print(distance, 0);
        Serial.println(distance >= DIST_BLOQUE ? F(" cm (libre)") : F(" cm (bloque)"));

        if (distance >= DIST_BLOQUE) {
          cheminTrouve();
        } else if (coteCourant == PREMIER_COTE) {
          coteCourant = -coteCourant;
          pivotDemarrer(180, coteCourant);  // regarde de l'autre côté
          setSousEtat(3);
        } else {
          // Les deux côtés sont bloqués : T sans issue (pas de doublon avec le E du stationnement)
          Serial.println(F("T sans issue : mission terminee."));
          if (CP_C + nbT < CP_E) validerCheckpoint(CP_C + nbT);
          nbT++;
          changeEtat(STATIONNEMENT);
        }
      }
      break;

    case 3:  // pivot de 180° vers l'autre côté
      if (pivotTermine(VITESSE_PIVOT)) setSousEtat(2);
      break;
  }
}

void cheminTrouve() {
  validerCheckpoint(CP_C + nbT);
  nbT++;
  lancerVirage(VIRAGE_ALIGNEMENT, coteCourant, SUIVI_LIGNE);
}

// ---------- 100 : Stationnement ----------
void etatStationnement() {
  if (entreeEtat) {
    entreeEtat = false;
    arreter();
    // Le robot regarde le 2e côté : il revient face au stationnement (direction d'arrivée)
    pivotDemarrer(90, PREMIER_COTE);
  }

  switch (sousEtat) {
    case 0:
      if (pivotTermine(VITESSE_PIVOT)) {
        capCible = capArriveeT;
        setSousEtat(1);
      }
      break;

    case 1:  // entre entre les deux lignes du stationnement
      avancerCap(VITESSE_AVANCE);
      if (currentTime - sousEtatDebut >= AVANCE_STATIONNEMENT_MS || distance <= DIST_ARRET_STATIONNEMENT) {
        arreter();
        setSousEtat(2);
      }
      break;

    case 2:  // dépose le colis
      colisDepose = true;
      cpEFait = true;
      ledsAJour = true;
      validerCheckpoint(CP_E);
      changeEtat(MANUEL);
      break;
  }
}

// ---------- 110 : Manuel ----------
void etatManuel() {
  if (entreeEtat) {
    entreeEtat = false;
    arreter();
    cmdManuellePrecedente = 0;
  }

  // Checkpoint F : le conducteur amène le robot à 10 cm de l'objet
  if (missionActive && cpEFait && !cpFFait && distance <= DIST_OBJET_FINAL) {
    cpFFait = true;
    cmdManuelle = 'T';
    validerCheckpoint(CP_F);
    Serial.println(F("Objet atteint. Envoyer STOP."));
  }

  if (cmdManuelle != cmdManuellePrecedente) {
    cmdManuellePrecedente = cmdManuelle;
    capCible = capTotal;
  }

  switch (cmdManuelle) {
    case 'W': avancerCap(vitesseCroisiere); break;
    case 'S': avancerCap(-vitesseCroisiere); break;
    case 'A': pivoter(VITESSE_PIVOT, GAUCHE); break;
    case 'D': pivoter(VITESSE_PIVOT, DROITE); break;
    default: arreter(); break;
  }
}

// ---------- 120 : Terminé ----------
void etatTermine() {
  if (entreeEtat) {
    entreeEtat = false;
    arreter();
  }
}
#pragma endregion


#pragma region Mission
void demarrerMission() {
  missionActive = true;
  chronoActif = false;
  chronoValeur = 0;

  dernierCheckpoint = 0;
  nbT = 0;
  premierVirageFait = false;
  colisCharge = false;
  colisDepose = false;
  cpEFait = false;
  cpFFait = false;
  repriseLigne = false;
  finLedsA = 0;

  if (!calibrationFaite) Serial.println(F("Attention : calibration douteuse ou absente (commande C)."));

  changeEtat(DEMARRAGE);
}

void arreterMission() {
  if (chronoActif) {
    chronoValeur = currentTime - chronoDebut;
    chronoActif = false;
  }
  missionActive = false;

  changeEtat(TERMINE);

  Serial.print(F("Mission terminee. Chrono : "));
  Serial.print(chronoValeur / 1000.0, 3);
  Serial.println(F(" s"));
}

unsigned long getChrono() {
  return chronoActif ? currentTime - chronoDebut : chronoValeur;
}

void validerCheckpoint(int cp) {
  if (cp > dernierCheckpoint) dernierCheckpoint = cp;
  if (cp == CP_A) finLedsA = currentTime + DUREE_LED_A_MS;
  ledsAJour = true;

  envoyerTelemetrie(false, -1, cp);
}
#pragma endregion


#pragma region LineTracker
void reinitialiserSuivi() {
  resetPID();
  debutPerteLigne = 0;
}

// Suit la ligne avec le PID et signale les événements rencontrés
EvenementLigne suivreLigne(int vitesse) {
  if (nbNoirs() == 0) {
    if (debutPerteLigne == 0) debutPerteLigne = currentTime;

    if (currentTime - debutPerteLigne >= PERTE_LIGNE_MS) {
      debutPerteLigne = 0;
      return (fabs(dernierePosition) >= SEUIL_POS_VIRAGE) ? EVT_VIRAGE : EVT_FIN_LIGNE;
    }
    return EVT_AUCUN;  // garde la dernière commande des moteurs un court instant
  }
  debutPerteLigne = 0;

  if (currentTime >= ignorerTJusqua && tDetecte()) return EVT_T;

  float position = getLinePos();
  dernierePosition = position;

  // Branche perpendiculaire d'un seul côté (2 lectures de suite pour éviter les fausses alertes)
  static int compteurBranche = 0;
  bool branche = nbNoirs() >= 3 && (estNoir(0) != estNoir(NB_IR - 1));
  compteurBranche = branche ? compteurBranche + 1 : 0;
  if (currentTime >= ignorerTJusqua && compteurBranche >= 2) {
    compteurBranche = 0;
    return EVT_BRANCHE;
  }

  // Ralentit dans les courbes et juste après avoir retrouvé la ligne
  if (currentTime < prudentJusqua) vitesse = min(vitesse, VITESSE_LENTE);
  vitesse = vitesse * (1.0 - FACTEUR_COURBE * min(fabs(position), 2000.0) / 2000.0);

  float ajustement = computePID(position);
  moteurs(vitesse - ajustement, vitesse + ajustement);

  return EVT_AUCUN;
}

void traiterEvenementLigne(EvenementLigne evt, Etat etatRetour) {
  switch (evt) {
    case EVT_AUCUN:
      break;

    case EVT_T:
      arreter();
      changeEtat(VERIFICATION);
      break;

    case EVT_BRANCHE:
      // position > 0 : la branche est à gauche
      lancerVirage(VIRAGE_BRANCHE, dernierePosition > 0 ? GAUCHE : DROITE, etatRetour);
      break;

    case EVT_VIRAGE:
      // position > 0 : la ligne est du côté du capteur 4 (le PID tourne à gauche)
      lancerVirage(VIRAGE_COIN, dernierePosition > 0 ? GAUCHE : DROITE, etatRetour);
      break;

    case EVT_FIN_LIGNE:
      if (missionActive && !colisCharge && distance <= DIST_BOITE_A + 30) {
        // Fin de la ligne avant la boîte : on continue tout droit vers elle
        if (dernierCheckpoint < CP_A) validerCheckpoint(CP_A);
        changeEtat(APPROCHE_COLIS);
      } else if (missionActive) {
        // Pendant la mission, la ligne ne se termine pas ailleurs : c'est un coin, on la cherche en pivotant
        lancerVirage(VIRAGE_COIN, dernierePosition > 0 ? GAUCHE : DROITE, etatRetour);
      } else {
        changeEtat(DEMI_TOUR);  // mode test (SUIVRE_LIGNE) : fin de ligne -> demi-tour
      }
      break;
  }
}

// T : les deux capteurs extrêmes ont vu la ligne presque en même temps
bool tDetecte() {
  bool gaucheVu = currentTime - sensor[NB_IR - 1].dernierNoir <= FENETRE_T_MS;
  bool droiteVu = currentTime - sensor[0].dernierNoir <= FENETRE_T_MS;
  return gaucheVu && droiteVu && nbNoirs() >= 3;
}

// Pendant un pivot, la ligne arrive par le côté vers lequel on tourne
bool ligneAuCentre(int direction) {
  int voisin = 2 - direction * (capteur4AGauche ? 1 : -1);  // capteur voisin du centre, du côté où arrive la ligne
  return estNoir(2) || estNoir(voisin);
}

void lireCapteurs() {
  for (int i = 0; i < NB_IR; i++) {
    sensor[i].val = ss.analogRead(i);

    if (etat == CALIBRATION) {
      if (sensor[i].val < sensor[i].valMin) sensor[i].valMin = sensor[i].val;
      if (sensor[i].val > sensor[i].valMax) sensor[i].valMax = sensor[i].val;
    }

    if (sensor[i].valMax > sensor[i].valMin) {
      sensor[i].normalizedVal = constrain(((sensor[i].val - sensor[i].valMin) * 1000L) / (sensor[i].valMax - sensor[i].valMin), 0, 1000);
      // Inverse pour que 1000 = sur la ligne, peu importe le capteur et la couleur de la ligne
      if (CAPTEUR_BAS_SUR_NOIR != LIGNE_BLANCHE) sensor[i].normalizedVal = 1000 - sensor[i].normalizedVal;
    } else {
      sensor[i].normalizedVal = 0;
    }

    if (sensor[i].normalizedVal >= SEUIL_NOIR) sensor[i].dernierNoir = currentTime;
  }
}

bool estNoir(int i) {
  return sensor[i].normalizedVal >= SEUIL_NOIR;
}

int nbNoirs() {
  int n = 0;
  for (int i = 0; i < NB_IR; i++) {
    if (estNoir(i)) n++;
  }
  return n;
}

// Position de la ligne entre -2000 (capteur 0) et +2000 (capteur 4)
float getLinePos() {
  float numerator = 0;
  float denominator = 0;

  for (int i = 0; i < NB_IR; i++) {
    int valeur = sensor[i].normalizedVal > BRUIT_CAPTEUR ? sensor[i].normalizedVal : 0;
    numerator += (float)valeur * (i - 2);
    denominator += valeur;
  }

  if (denominator == 0) return dernierePosition;
  float position = numerator / denominator * 1000;
  return capteur4AGauche ? position : -position;  // position > 0 : ligne à gauche
}

float computePID(float position) {
  float erreur = position;  // consigne = 0 (ligne centrée)

  if (pidTempsPrecedent == 0) {
    pidErreurPrecedente = erreur;
    pidTempsPrecedent = currentTime - 10;
  }

  float dt = currentTime - pidTempsPrecedent;
  if (dt < 1) dt = 1;
  pidTempsPrecedent = currentTime;

  // Intégrale et dérivée normalisées sur une période de 10 ms
  pidIntegrale = constrain(pidIntegrale + erreur * dt / 10.0, -LIMITE_INTEGRALE, LIMITE_INTEGRALE);
  float derivee = (erreur - pidErreurPrecedente) * 10.0 / dt;
  pidErreurPrecedente = erreur;

  return kp * erreur + ki * pidIntegrale + kd * derivee;
}

void resetPID() {
  pidIntegrale = 0;
  pidErreurPrecedente = 0;
  pidTempsPrecedent = 0;
}
#pragma endregion


#pragma region Motors
// Vitesses positives = vers l'avant pour les deux roues
void moteurs(int gauche, int droite) {
  encoderLeft.setMotorPwm(constrain(gauche, -255, 255));
  encoderRight.setMotorPwm(-constrain(droite, -255, 255));
}

void arreter() {
  moteurs(0, 0);
}

// direction : DROITE (+1) = horaire, GAUCHE (-1) = antihoraire
void pivoter(int vitesse, int direction) {
  moteurs(vitesse * direction, -vitesse * direction);
}

// Ligne droite (avant ou arrière) en gardant le cap « capCible » avec le gyroscope
void avancerCap(int vitesse) {
  float erreur = (capTotal - capCible) * signeDroite;  // > 0 : le robot a dérivé vers la droite
  float correction = constrain(KP_CAP * erreur, -80, 80);
  moteurs(vitesse - correction, vitesse + correction);
}

// Cap cumulé : additionne les variations de l'angle Z en gérant le passage à ±180°
void updateCap() {
  float angle = gyro.getAngleZ();
  float diff = angle - dernierAngleZ;

  if (diff > 180) diff -= 360;
  if (diff < -180) diff += 360;

  capTotal += diff;
  dernierAngleZ = angle;
}

void pivotDemarrer(float angle, int direction) {
  pivotAngleCible = angle;
  pivotDirection = direction;
  pivotCapDepart = capTotal;
  pivotDebut = currentTime;
}

float pivotAngleFait() {
  return fabs(capTotal - pivotCapDepart);
}

// Retourne true quand l'angle demandé est atteint (le robot est alors arrêté)
bool pivotTermine(int vitesse) {
  float fait = capTotal - pivotCapDepart;

  // Apprend le sens du gyroscope (utile pour la correction de cap en ligne droite)
  if (fabs(fait) > 20) signeDroite = (fait * pivotDirection > 0) ? 1.0 : -1.0;

  float restant = pivotAngleCible - fabs(fait);
  unsigned long delaiMax = 1500 + (unsigned long)(pivotAngleCible * 20);

  if (restant <= TOLERANCE_PIVOT || currentTime - pivotDebut >= delaiMax) {
    arreter();
    return true;
  }

  pivoter(restant < 25 ? min(vitesse, VITESSE_PIVOT_LENTE) : vitesse, pivotDirection);
  return false;
}
#pragma endregion


#pragma region EncoderSetup
void rightEncoderInterrupt(void) {
  if (digitalRead(encoderRight.getPortB()) == 0) {
    encoderRight.pulsePosMinus();
  } else {
    encoderRight.pulsePosPlus();
  }
}

void leftEncoderInterrupt(void) {
  if (digitalRead(encoderLeft.getPortB()) == 0) {
    encoderLeft.pulsePosMinus();
  } else {
    encoderLeft.pulsePosPlus();
  }
}

void encoderConfig() {
  attachInterrupt(encoderRight.getIntNum(), rightEncoderInterrupt, RISING);
  attachInterrupt(encoderLeft.getIntNum(), leftEncoderInterrupt, RISING);

  encoderRight.setPulse(PULSE);
  encoderLeft.setPulse(PULSE);

  encoderRight.setRatio(RATIO);
  encoderLeft.setRatio(RATIO);

  encoderRight.setPosPid(1.8, 0, 1.2);
  encoderLeft.setPosPid(1.8, 0, 1.2);

  encoderRight.setSpeedPid(0.18, 0, 0);
  encoderLeft.setSpeedPid(0.18, 0, 0);

  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);

  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
}
#pragma endregion


#pragma region UtilityTasks
// Lecture de l'ultrason avec délai limité. distanceCm() de la librairie peut bloquer jusqu'à 1 s
// (pulseIn sans délai), ce qui rend le robot aveugle à la ligne. Ici : 8 ms max (~130 cm).
float lireDistanceCm() {
  const unsigned long TIMEOUT_ECHO_US = 8000;
  uint8_t broche = ultraSensor.pin2();

  pinMode(broche, OUTPUT);
  digitalWrite(broche, LOW);
  delayMicroseconds(2);
  digitalWrite(broche, HIGH);
  delayMicroseconds(10);
  digitalWrite(broche, LOW);
  pinMode(broche, INPUT);

  unsigned long duree = pulseIn(broche, HIGH, TIMEOUT_ECHO_US);
  if (duree == 0) return 400;  // rien devant (à moins de ~130 cm)
  return duree / 58.0;
}

// Distance filtrée : médiane des 3 dernières lectures
void scanDistance() {
  static unsigned long previousTime = 0;

  // La lecture de l'ultrason bloque le programme (20 ms et plus) : pendant ce temps les
  // capteurs de ligne ne sont pas lus. On ne la fait donc que dans les états qui s'en servent.
  switch (etat) {
    case CALIBRATION:
    case DEMARRAGE:
    case RECHERCHE_LIGNE:
    case VIRAGE:
    case DEMI_TOUR:
      return;
    default:
      break;
  }

  static float lectures[3] = { 400, 400, 400 };
  static int index = 0;

  if (currentTime - previousTime >= PERIODE_ULTRASON_MS) {
    previousTime = currentTime;

    lectures[index] = lireDistanceCm();
    index = (index + 1) % 3;

    float a = lectures[0], b = lectures[1], c = lectures[2];
    distance = max(min(a, b), min(max(a, b), c));
  }
}

void gererLeds() {
  static unsigned long derniereAnim = 0;
  static bool ledsAAffichees = false;

  switch (etat) {
    case DEMARRAGE:
      return;  // séquence gérée par etatDemarrage()

    case CALIBRATION:
      led.blinkAll(5, 5, 0);
      return;

    case TERMINE:
      if (currentTime - derniereAnim >= PERIODE_ARC_EN_CIEL_MS) {
        derniereAnim = currentTime;
        led.rainbow();
      }
      return;

    default:
      break;
  }

  // Fin des 3 s des LED 2 et 9 rouges -> on rafraîchit
  bool ledsA = currentTime < finLedsA;
  if (ledsA != ledsAAffichees) {
    ledsAAffichees = ledsA;
    ledsAJour = true;
  }

  if (!ledsAJour) return;
  ledsAJour = false;

  afficherLedsMission();
}

void afficherLedsMission() {
  led.clear();

  // Secteur avancement : une LED violette par checkpoint
  int nbLeds = min(dernierCheckpoint, 6);
  for (int k = 0; k < nbLeds; k++) {
    led.setOne(SECTEUR_AVANCEMENT[k] - 1, 50, 0, 50);
  }

  // Secteur colis : orange = en route, vert = déposé
  if (colisCharge || colisDepose) {
    for (int k = 0; k < 6; k++) {
      if (colisDepose) {
        led.setOne(SECTEUR_COLIS[k] - 1, 0, 255, 0);
      } else {
        led.setOne(SECTEUR_COLIS[k] - 1, 255, 80, 0);
      }
    }
  }

  // Checkpoint A : LED 2 et 9 en rouge pendant 3 s
  if (currentTime < finLedsA) {
    led.setOne(2 - 1, 255, 0, 0);
    led.setOne(9 - 1, 255, 0, 0);
  }

  led.show();
}

void klaxonner() {
  finKlaxon = currentTime + DUREE_KLAXON_MS;
}

void gererBuzzer() {
  if (currentTime < finKlaxon) {
    buzzer.turnOn();
  } else if (etat == MANUEL && cmdManuelle == 'S') {
    buzzer.bip();  // bip de recul
  } else {
    buzzer.turnOff();
  }
}
#pragma endregion


#pragma region Telemetry
void telemetrie() {
  static unsigned long previousTime = 0;

  if (currentTime - previousTime >= PERIODE_TELEMETRIE_MS) {
    previousTime = currentTime;
    envoyerTelemetrie(true, -1, 0);
  }
}

// periodique : ajoute gz, pwm et capt ; etatEnvoye >= 0 : ajoute etat ; cp > 0 : ajoute cp
void envoyerTelemetrie(bool periodique, int etatEnvoye, int cp) {
  StaticJsonDocument<256> doc;

  doc["ts"] = currentTime;
  doc["chrono"] = getChrono();

  if (periodique) {
    doc["gz"] = round(gyro.getAngleZ() * 100) / 100.0;

    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = encoderLeft.getCurPwm();
    pwm["r"] = -encoderRight.getCurPwm();  // positif = vers l'avant

    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < NB_IR; i++) {
      capt.add(sensor[i].normalizedVal);
    }
  }

  if (etatEnvoye >= 0) doc["etat"] = etatEnvoye;
  if (cp > 0) doc["cp"] = cp;

  serializeJson(doc, Serial);
  Serial.println();
}
#pragma endregion


#pragma region DebugMode
void sendJsonData() {
  StaticJsonDocument<512> doc;

  doc["ts"] = currentTime;
  doc["etat"] = (int)etat;
  doc["sous"] = sousEtat;
  doc["cap"] = capTotal;
  doc["d"] = distance;
  doc["pos"] = dernierePosition;
  doc["vit"] = vitesseCroisiere;
  doc["kp"] = kp;
  doc["ki"] = ki;
  doc["kd"] = kd;
  doc["cp"] = dernierCheckpoint;
  doc["boucleMax"] = tempsBoucleMax;
  tempsBoucleMax = 0;

  JsonArray captArr = doc.createNestedArray("capteurs");
  for (int i = 0; i < NB_IR; i++) {
    JsonObject capteur = captArr.createNestedObject();
    capteur["min"] = sensor[i].valMin;
    capteur["max"] = sensor[i].valMax;
    capteur["lue"] = sensor[i].val;
  }

  serializeJson(doc, Serial);
  Serial.println();
}

void debugModeOn() {
  static unsigned long previousTime = 0;
  const unsigned long rate = 2000;

  if (currentTime - previousTime >= rate) {
    previousTime = currentTime;

    sendJsonData();
  }
}
#pragma endregion


#pragma region Serial
void serialEvent() {
  static String receivedData = "";

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (receivedData.length() > 0) {
        parseData(receivedData);
        receivedData = "";
      }
    } else {
      receivedData += c;

      if (receivedData.length() > 100) {
        receivedData = "";
        Serial.println("Erreur : commande trop longue.");
      }
    }
  }
}

void parseData(String& receivedData) {
  receivedData.trim();

  if (receivedData.length() == 0) {
    return;
  }

  if (debugMode) {
    Serial.print("Commande reçue : ");
    Serial.println(receivedData);
  }

  int index = receivedData.indexOf(',');

  if (index == -1) {
    gererCommandeSimple(receivedData);
  } else {
    String action = receivedData.substring(0, index);
    String parametre = receivedData.substring(index + 1);

    gererCommandeComposee(action, parametre);
  }
}

void commandeManuelle(char cmd) {
  if (etat != MANUEL) {
    static unsigned long dernierAvis = 0;
    if (currentTime - dernierAvis >= 2000) {
      dernierAvis = currentTime;
      Serial.println(F("Passer en mode manuel d'abord (MAN)."));
    }
    return;
  }

  if (cmd != cmdManuelle) {
    Serial.print(F("j'ai execute "));
    Serial.println(cmd);
  }
  cmdManuelle = cmd;
}

void gererCommandeSimple(const String& cmdRecue) {
  String cmd = cmdRecue;
  cmd.toUpperCase();

  // ---- Déplacement (mode manuel) : W, A, S, D, T ----
  if (cmd == "W" || cmd == "AVANCER") {
    commandeManuelle('W');
    return;
  }
  if (cmd == "A" || cmd == "TOURNER_GAUCHE") {
    commandeManuelle('A');
    return;
  }
  if (cmd == "S" || cmd == "RECULER") {
    commandeManuelle('S');
    return;
  }
  if (cmd == "D" || cmd == "TOURNER_DROITE") {
    commandeManuelle('D');
    return;
  }
  if (cmd == "T" || cmd == "ARRETER") {
    commandeManuelle('T');
    return;
  }

  // ---- Klaxon ----
  if (cmd == "E" || cmd == "KLAXONNER") {
    klaxonner();
    Serial.println(F("j'ai execute E"));
    return;
  }

  // ---- Calibration ----
  if (cmd == "C" || cmd == "CALIBRER") {
    if (missionActive) {
      Serial.println(F("Calibration refusee : mission en cours (STOP d'abord)."));
      return;
    }
    Serial.println(F("j'ai execute C"));
    changeEtat(CALIBRATION);
    return;
  }

  // ---- Mission ----
  if (cmd == "GO") {
    if (missionActive) {
      Serial.println(F("Mission deja en cours."));
      return;
    }
    if (etat == CALIBRATION) {
      Serial.println(F("Calibration en cours."));
      return;
    }
    if (!calibrationFaite) {
      Serial.println(F("GO refuse : calibration absente ou ratee. Faire C, roues centrees sur la ligne."));
      return;
    }
    Serial.println(F("j'ai execute GO"));
    demarrerMission();
    return;
  }

  if (cmd == "STOP") {
    Serial.println(F("j'ai execute STOP"));
    arreterMission();
    return;
  }

  if (cmd == "MAN" || cmd == "MANUEL") {
    Serial.println(F("j'ai execute MAN"));
    changeEtat(MANUEL);
    return;
  }

  // ---- Commandes de test ----
  if (cmd == "INVERSER") {
    capteur4AGauche = !capteur4AGauche;
    Serial.print(F("capteur4AGauche = "));
    Serial.println(capteur4AGauche ? F("true") : F("false"));
    return;
  }

  if (cmd == "DEBOGUER") {
    debugMode = !debugMode;
    return;
  }

  if (cmd == "SUIVRE_LIGNE") {
    changeEtat(SUIVI_LIGNE);
    return;
  }

  if (cmd == "NEUTRE") {
    if (chronoActif) {
      chronoValeur = currentTime - chronoDebut;
      chronoActif = false;
    }
    missionActive = false;
    changeEtat(ATTENTE);
    return;
  }

  Serial.print(F("Commande inconnue : "));
  Serial.println(cmdRecue);
}

void gererCommandeComposee(const String& actionRecue, const String& parametre) {
  String action = actionRecue;
  action.trim();

  // ---- Vitesse de croisière : p,x ----
  if (action == "p" || action == "P" || action == "VITESSE") {
    int valeurs[1];
    if (decouperEntiers(parametre, valeurs, 1) == 1 && valeurs[0] >= VITESSE_MIN && valeurs[0] <= VITESSE_MAX) {
      vitesseCroisiere = valeurs[0];
      Serial.print(F("j'ai execute p,"));
      Serial.println(vitesseCroisiere);
    } else {
      Serial.println(F("La vitesse doit se situer entre 50 et 255. Aucun changement."));
    }
    return;
  }

  // ---- Lumière : l,r,g,b ou l,i,r,g,b ----
  if (action == "l" || action == "L") {
    int v[4];
    int n = decouperEntiers(parametre, v, 4);

    if (n == 3 && v[0] >= 0 && v[0] <= 255 && v[1] >= 0 && v[1] <= 255 && v[2] >= 0 && v[2] <= 255) {
      led.displayAll(v[0], v[1], v[2]);
    } else if (n == 4 && v[0] >= 1 && v[0] <= 12 && v[1] >= 0 && v[1] <= 255 && v[2] >= 0 && v[2] <= 255 && v[3] >= 0 && v[3] <= 255) {
      led.displayOne(v[0] - 1, v[1], v[2], v[3]);
    } else {
      Serial.println(F("Format : l,r,g,b ou l,i,r,g,b (i de 1 a 12, couleurs de 0 a 255)."));
      return;
    }
    Serial.print(F("j'ai execute l,"));
    Serial.println(parametre);
    return;
  }

  // ---- Réglage du PID de suivi de ligne ----
  if (action == "KP") {
    kp = parametre.toFloat();
    Serial.print("NEW KP = ");
    Serial.println(kp);
    return;
  }

  if (action == "KI") {
    ki = parametre.toFloat();
    Serial.print("NEW KI = ");
    Serial.println(ki);
    return;
  }

  if (action == "KD") {
    kd = parametre.toFloat();
    Serial.print("NEW KD = ");
    Serial.println(kd);
    return;
  }

  Serial.print(F("Commande inconnue : "));
  Serial.print(actionRecue);
  Serial.print(',');
  Serial.println(parametre);
}

// Découpe « 12,255,0,0 » en entiers. Retourne le nombre de valeurs, ou -1 si le format est invalide.
int decouperEntiers(const String& texte, int valeurs[], int maxValeurs) {
  int n = 0;
  int debut = 0;

  while (true) {
    int virgule = texte.indexOf(',', debut);
    String morceau = (virgule == -1) ? texte.substring(debut) : texte.substring(debut, virgule);
    morceau.trim();

    if (morceau.length() == 0 || n >= maxValeurs) return -1;
    for (unsigned int i = 0; i < morceau.length(); i++) {
      if (!isDigit(morceau.charAt(i)) && !(i == 0 && morceau.charAt(i) == '-')) return -1;
    }

    valeurs[n++] = morceau.toInt();

    if (virgule == -1) return n;
    debut = virgule + 1;
  }
}
#pragma endregion
