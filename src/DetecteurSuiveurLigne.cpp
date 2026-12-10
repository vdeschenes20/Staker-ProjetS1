#include <Arduino.h>
#include <math.h>
#include <LibRobus.h>
#include <Mouvement2.h>
#include <DetecteurSuiveurLigne.h>

namespace {
// Capteurs vus dans le sens de marche du robot.
const byte CAPTEUR_GAUCHE = A4;
const byte CAPTEUR_CENTRE = A5;
const byte CAPTEUR_DROITE = A6;

// Si la mesure atteint le seuil, le capteur voit la ligne noire.
const int SEUIL_GAUCHE = 105;
const int SEUIL_CENTRE = 146;
const int SEUIL_DROITE = 77;

// ============================================================================
// PARAMÈTRES À AJUSTER POUR PEAUFINER LE SUIVEUR DE LIGNE
// ============================================================================
constexpr float VITESSE_BASE_MS = 0.08f;           // m/s en ligne droite
constexpr float REDUCTION_VITESSE_VIRAGE = 0.045f; // Ralentissement progressif en virage (erreur^2)
constexpr float ZONE_MORTE_ERREUR = 0.06f;         // Ignore le micro-bruit autour du centre

constexpr float KP_LIGNE = 13.0f;                  // deg/s : douceur en ligne droite
constexpr float KP_VIRAGE = 34.0f;                 // deg/s : force de rappel au bord / en virage
constexpr float KI_LIGNE = 0.0f;                   // 0 : les encodeurs égalisent déjà les 2 roues
constexpr float KD_LIGNE = 4.0f;                   // deg/s : amortit les zigzags
constexpr float INTEGRALE_MAX_DEG_S = 8.0f;
constexpr float OMEGA_MAX_DEG_S = 46.0f;           // Plafond de vitesse de rotation (deg/s)

constexpr float VITESSE_RECHERCHE_MS = 0.0f;       // Pivote sur place si la ligne est perdue (évite de s'éloigner)
constexpr float OMEGA_RECHERCHE_DEG_S = 40.0f;     // Vitesse de rotation pour retrouver la ligne

constexpr float RATIO_BLANC_CAPTEUR = 0.65f;       // <= 65 % du seuil considéré comme blanc (0.0)
constexpr float RATIO_NOIR_CAPTEUR = 1.35f;        // >= 135 % du seuil considéré comme noir (1.0)
constexpr float SEUIL_SOMME_LIGNE = 0.20f;         // En dessous, ligne considérée comme perdue

constexpr unsigned long PERIODE_PID_MS = 10UL;     // 100 Hz
constexpr unsigned long DELAI_REINIT_PID_MS = 250UL; // Réinitialise après une pause (virage, arrêt)
constexpr float DT_MAX_S = 0.15f;
constexpr float TAU_FILTRE_ERREUR = 0.03f;         // Lissage de l'erreur (plus grand = plus doux mais plus lent)
constexpr float TAU_FILTRE_D = 0.06f;              // Filtre passe-bas sur la dérivée (s)

enum Direction { TOUT_DROIT, GAUCHE, DROITE };
Direction dernierVirage = TOUT_DROIT;

// État interne du PID de suivi de ligne.
float integrale = 0.0f;
float erreurFiltree = 0.0f;
float erreurPrecedente = 0.0f;
float deriveeFiltree = 0.0f;
float vitesseCibleMs = 0.0f;
float omegaCibleDegS = 0.0f;
unsigned long dernierTempsMs = 0UL;
bool pidInitialise = false;

float borne(float x, float minimum, float maximum) {
  return fmaxf(minimum, fminf(x, maximum));
}

// Zone morte continue autour de 0 (aucun saut à la sortie de la zone).
float appliquerZoneMorte(float e, float zone) {
  const float a = fabsf(e);
  if (a <= zone) return 0.0f;
  const float s = (e > 0.0f) ? 1.0f : -1.0f;
  return s * (a - zone) / (1.0f - zone);
}

// Convertit la lecture analogique d'un capteur en intensité [0.0 = blanc, 1.0 = noir].
float normaliserCapteur(int valeur, int seuil) {
  const float bas = RATIO_BLANC_CAPTEUR * seuil;
  const float haut = RATIO_NOIR_CAPTEUR * seuil;
  return borne((valeur - bas) / (haut - bas), 0.0f, 1.0f);
}

struct AccumulateurCapteur {
  unsigned long somme;
  int minimum;
  int maximum;
};

struct StatistiquesCapteur {
  float moyenne;
  int minimum;
  int maximum;
};

struct StatistiquesCalibration {
  StatistiquesCapteur gauche;
  StatistiquesCapteur centre;
  StatistiquesCapteur droite;
};

void ajouterMesure(AccumulateurCapteur &accumulateur, int valeur) {
  accumulateur.somme += valeur;
  if (valeur < accumulateur.minimum) accumulateur.minimum = valeur;
  if (valeur > accumulateur.maximum) accumulateur.maximum = valeur;
};

void attendreEntreeSerie(const __FlashStringHelper *message) {
  while (Serial.available() > 0) Serial.read();
  Serial.println(message);
  while (Serial.available() == 0) delay(10);
  while (Serial.available() > 0) Serial.read();
}

StatistiquesCalibration mesurerStatistiquesCapteurs() {
  AccumulateurCapteur gauche = {0, 1023, 0};
  AccumulateurCapteur centre = {0, 1023, 0};
  AccumulateurCapteur droite = {0, 1023, 0};
  unsigned int nombreMesures = 0;
  const unsigned long debut = millis();

  while (millis() - debut < 5000UL) {
    const MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
    ajouterMesure(gauche, mesures.gauche);
    ajouterMesure(centre, mesures.centre);
    ajouterMesure(droite, mesures.droite);
    ++nombreMesures;
    delay(10);
  }

  return {
    {
      static_cast<float>(gauche.somme) / nombreMesures,
      gauche.minimum,
      gauche.maximum
    },
    {
      static_cast<float>(centre.somme) / nombreMesures,
      centre.minimum,
      centre.maximum
    },
    {
      static_cast<float>(droite.somme) / nombreMesures,
      droite.minimum,
      droite.maximum
    }
  };
}

void afficherStatistiquesCapteur(
    const __FlashStringHelper *nom,
    const StatistiquesCapteur &blanc,
    const StatistiquesCapteur &noir) {
  Serial.print(nom);
  Serial.print(F(" | blanc moy: "));
  Serial.print(blanc.moyenne, 1);
  Serial.print(F(" min: "));
  Serial.print(blanc.minimum);
  Serial.print(F(" max: "));
  Serial.print(blanc.maximum);
  Serial.print(F(" | noir moy: "));
  Serial.print(noir.moyenne, 1);
  Serial.print(F(" min: "));
  Serial.print(noir.minimum);
  Serial.print(F(" max: "));
  Serial.println(noir.maximum);
}

} // namespace

void reinitialiserSuiveurLigne() {
  Mouvement2::desactiverPID();
  dernierVirage = TOUT_DROIT;
  integrale = 0.0f;
  erreurFiltree = 0.0f;
  erreurPrecedente = 0.0f;
  deriveeFiltree = 0.0f;
  vitesseCibleMs = 0.0f;
  omegaCibleDegS = 0.0f;
  dernierTempsMs = 0UL;
  pidInitialise = false;
}

void initialiserSuiveurLigne() {
  pinMode(CAPTEUR_GAUCHE, INPUT);
  pinMode(CAPTEUR_CENTRE, INPUT);
  pinMode(CAPTEUR_DROITE, INPUT);
}

MesuresCapteursSuiveurLigne lireCapteursSuiveurLigne() {
  return {
    analogRead(CAPTEUR_GAUCHE),
    analogRead(CAPTEUR_CENTRE),
    analogRead(CAPTEUR_DROITE)
  };
}

void CalibrationSuiveurLigne() {
  attendreEntreeSerie(F("Placez les capteurs sur le BLANC, puis appuyez sur Entree."));
  Serial.println(F("Mesure du blanc pendant 5 secondes..."));
  const StatistiquesCalibration blanc = mesurerStatistiquesCapteurs();

  attendreEntreeSerie(F("Placez les capteurs sur le NOIR, puis appuyez sur Entree."));
  Serial.println(F("Mesure du noir pendant 5 secondes..."));
  const StatistiquesCalibration noir = mesurerStatistiquesCapteurs();

  Serial.println();
  Serial.println(F("Calibration: moyenne, minimum et maximum"));
  afficherStatistiquesCapteur(F("Gauche"), blanc.gauche, noir.gauche);
  afficherStatistiquesCapteur(F("Centre"), blanc.centre, noir.centre);
  afficherStatistiquesCapteur(F("Droite"), blanc.droite, noir.droite);
}

int detecterPositionRobot() {
  const MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
  const bool gauche = mesures.gauche >= SEUIL_GAUCHE;
  const bool centre = mesures.centre >= SEUIL_CENTRE;
  const bool droite = mesures.droite >= SEUIL_DROITE;
  return (gauche << 2) | (centre << 1) | droite;
}

bool ligneCentree() {
  return (detecterPositionRobot() & 2) != 0;
}

bool suivreLigne() {
  const unsigned long maintenant = millis();
  if (pidInitialise && (maintenant - dernierTempsMs < PERIODE_PID_MS)) {
    return Mouvement2::piloter(vitesseCibleMs, omegaCibleDegS);
  }

  const bool nouveauDepart = !pidInitialise || (maintenant - dernierTempsMs > DELAI_REINIT_PID_MS);
  float dt = PERIODE_PID_MS / 1000.0f;
  if (nouveauDepart) {
    integrale = 0.0f;
    deriveeFiltree = 0.0f;
    pidInitialise = true;
  } else {
    dt = borne((maintenant - dernierTempsMs) / 1000.0f, 0.005f, DT_MAX_S);
  }
  dernierTempsMs = maintenant;

  const MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
  const float g = normaliserCapteur(mesures.gauche, SEUIL_GAUCHE);
  const float c = normaliserCapteur(mesures.centre, SEUIL_CENTRE);
  const float d = normaliserCapteur(mesures.droite, SEUIL_DROITE);
  const float somme = g + c + d;

  const bool lignePerdue = (somme < SEUIL_SOMME_LIGNE) &&
                           (mesures.gauche < SEUIL_GAUCHE) &&
                           (mesures.centre < SEUIL_CENTRE) &&
                           (mesures.droite < SEUIL_DROITE);

  if (lignePerdue) {
    integrale *= 0.9f;
    deriveeFiltree = 0.0f;

    Direction recherche = dernierVirage;
    if (recherche == TOUT_DROIT) recherche = GAUCHE;

    erreurFiltree = (recherche == DROITE) ? 1.0f : -1.0f;
    erreurPrecedente = erreurFiltree;

    vitesseCibleMs = VITESSE_RECHERCHE_MS;
    // Convention Mouvement2 : omega > 0 tourne à gauche (antihoraire), omega < 0 à droite.
    omegaCibleDegS = (recherche == GAUCHE) ? OMEGA_RECHERCHE_DEG_S : -OMEGA_RECHERCHE_DEG_S;
    return Mouvement2::piloter(vitesseCibleMs, omegaCibleDegS);
  }

  // Erreur continue dans [-1.0 (ligne à gauche) .. +1.0 (ligne à droite)].
  // Aux intersections (g ≈ d), l'erreur reste proche de 0 et le robot file droit.
  const float erreurBrute = (somme > 0.001f) ? (d - g) / somme : 0.0f;

  if (nouveauDepart) {
    erreurFiltree = erreurBrute;
    erreurPrecedente = erreurBrute;
  } else {
    const float alphaE = dt / (TAU_FILTRE_ERREUR + dt);
    erreurFiltree += alphaE * (erreurBrute - erreurFiltree);
  }

  // Mémoriser le côté à partir de l'erreur brute (sans retard de filtre)
  // pour toujours tourner du bon côté si le robot quitte la ligne.
  if (erreurBrute > 0.12f) {
    dernierVirage = DROITE;
  } else if (erreurBrute < -0.12f) {
    dernierVirage = GAUCHE;
  }

  // La dérivée agit sur erreurFiltree (même près du centre) pour redresser le robot.
  const float deriveeBrute = (erreurFiltree - erreurPrecedente) / dt;
  const float alphaD = dt / (TAU_FILTRE_D + dt);
  deriveeFiltree += alphaD * (deriveeBrute - deriveeFiltree);
  erreurPrecedente = erreurFiltree;

  // P progressif (doux en ligne droite, fort en virage) + zone morte au centre.
  const float erreurUtile = appliquerZoneMorte(erreurFiltree, ZONE_MORTE_ERREUR);
  const float termeP = KP_LIGNE * erreurUtile + KP_VIRAGE * erreurUtile * fabsf(erreurUtile);

  integrale = borne(integrale + KI_LIGNE * erreurUtile * dt, -INTEGRALE_MAX_DEG_S, INTEGRALE_MAX_DEG_S);

  // correction > 0 = tourner à droite => omega Mouvement2 = -correction.
  const float correctionDegS = borne(
      termeP + integrale + KD_LIGNE * deriveeFiltree,
      -OMEGA_MAX_DEG_S,
      OMEGA_MAX_DEG_S);

  vitesseCibleMs = VITESSE_BASE_MS - REDUCTION_VITESSE_VIRAGE * (erreurUtile * erreurUtile);
  omegaCibleDegS = -correctionDegS;

  return Mouvement2::piloter(vitesseCibleMs, omegaCibleDegS);
}