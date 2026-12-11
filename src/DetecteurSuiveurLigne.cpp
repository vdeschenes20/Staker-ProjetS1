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

// Calibration par capteur (blanc / noir mesurés -> normalisé dans [0.0 .. 1.0]).
// Ajuste ces valeurs avec la sortie de CalibrationSuiveurLigne() si besoin.
constexpr float BLANC_GAUCHE = 22.0f;
constexpr float NOIR_GAUCHE  = 450.9f;
constexpr float BLANC_CENTRE = 26.0f;
constexpr float NOIR_CENTRE  = 549.0f;
constexpr float BLANC_DROITE = 22.0f;
constexpr float NOIR_DROITE  = 342.0f; // Estimé (A6 n'a lu que 43 au scan : vérifie le fil A6 ou repasse-le sur le noir !)
constexpr float SEUIL_PIC_PERDU = 0.25f;           // Identique sur les 3 capteurs [0.0 .. 1.0]

// ============================================================================
// PARAMÈTRES À AJUSTER POUR PEAUFINER LE SUIVEUR DE LIGNE
// ============================================================================
constexpr float VITESSE_BASE_MS = 0.12f;           // m/s en ligne droite
constexpr float REDUCTION_VITESSE_VIRAGE = 0.06f;  // Ralentissement progressif en virage (erreur^2)
constexpr float ZONE_MORTE_ERREUR = 0.045f;        // Petite zone calme au centre

constexpr float KP_LIGNE = 20.0f;                  // deg/s : réaligne bien après virage à 0.12 m/s
constexpr float KP_VIRAGE = 34.0f;                 // deg/s : rappel au bord / en virage
constexpr float KI_LIGNE = 0.0f;                   // 0 : les encodeurs égalisent déjà les 2 roues
constexpr float KD_LIGNE = 2.5f;                   // deg/s : amortit sans freiner le retour
constexpr float INTEGRALE_MAX_DEG_S = 8.0f;
constexpr float OMEGA_MAX_DEG_S = 48.0f;           // Plafond de vitesse de rotation (deg/s)

// Gains dédiés à la vitesse rapide (> 0.14 m/s, ex: 0.20 m/s hors rangées)
// pour amortir le zigzag sans toucher au comportement à 0.12 m/s dans les rayons.
constexpr float SEUIL_MODE_RAPIDE_MS = 0.14f;
constexpr float ZONE_MORTE_RAPIDE = 0.03f;         // Plus petite : corrige avant de partir en diagonale
constexpr float KP_LIGNE_RAPIDE = 14.0f;           // Rappel doux en ligne droite à 0.20 m/s
constexpr float KP_VIRAGE_RAPIDE = 18.0f;          // Moins agressif pour éviter le rebond d'un côté à l'autre
constexpr float KD_LIGNE_RAPIDE = 3.5f;            // Amortissement réactif (sans retard de filtre)
constexpr float REDUCTION_VITESSE_VIRAGE_RAPIDE = 0.08f;
constexpr float TAU_FILTRE_ERREUR_RAPIDE = 0.015f; // Moins de retard à 0.20 m/s
constexpr float TAU_FILTRE_D_RAPIDE = 0.025f;      // Dérivée plus réactive (évite de pousser trop tard)

constexpr float VITESSE_RECHERCHE_MS = 0.0f;       // Pivote sur place si la ligne est vraiment perdue
constexpr float OMEGA_RECHERCHE_DEG_S = 35.0f;     // Rotation douce pour retrouver la ligne
constexpr unsigned long DELAI_LIGNE_PERDUE_MS = 60UL;    // Maintient le dernier virage pendant 60 ms
constexpr unsigned long DUREE_MAX_BALAYAGE_MS = 1600UL;  // Inverse le sens après ~55° (évite le 180° à l'envers!)

constexpr unsigned long PERIODE_PID_MS = 10UL;     // 100 Hz
constexpr unsigned long DELAI_REINIT_PID_MS = 350UL; // Tolère le bip buzzer sans reset
constexpr float DT_MAX_S = 0.15f;
constexpr float TAU_FILTRE_ERREUR = 0.025f;        // Lissage léger (s)
constexpr float TAU_FILTRE_D = 0.05f;              // Filtre passe-bas sur la dérivée (s)
constexpr float DERIVEE_MAX = 3.0f;                // Empêche tout coup brusque de la dérivée

enum Direction { TOUT_DROIT, GAUCHE, DROITE };
Direction dernierVirage = TOUT_DROIT;
Direction sensRecherche = GAUCHE;
bool rechercheInversee = false;

// État interne du PID de suivi de ligne.
float integrale = 0.0f;
float erreurFiltree = 0.0f;
float erreurPrecedente = 0.0f;
float deriveeFiltree = 0.0f;
float vitesseCibleMs = 0.0f;
float vitesseBaseActuelleMs = VITESSE_BASE_MS;
float omegaCibleDegS = 0.0f;
unsigned long dernierTempsMs = 0UL;
unsigned long debutLignePerdueMs = 0UL;
unsigned long debutBalayageMs = 0UL;
bool pidInitialise = false;
bool etaitPerdue = false;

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

// Normalise chaque capteur individuellement entre son blanc (0.0) et son noir (1.0).
float normaliserCapteur(int valeur, float blanc, float noir) {
  return borne((static_cast<float>(valeur) - blanc) / (noir - blanc), 0.0f, 1.0f);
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
  sensRecherche = GAUCHE;
  rechercheInversee = false;
  integrale = 0.0f;
  erreurFiltree = 0.0f;
  erreurPrecedente = 0.0f;
  deriveeFiltree = 0.0f;
  vitesseCibleMs = 0.0f;
  omegaCibleDegS = 0.0f;
  dernierTempsMs = 0UL;
  debutLignePerdueMs = 0UL;
  debutBalayageMs = 0UL;
  pidInitialise = false;
  etaitPerdue = false;
}

void definirVitesseSuiveurLigne(float vitesseMs) {
  vitesseBaseActuelleMs = borne(vitesseMs, 0.04f, 0.22f);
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
  attendreEntreeSerie(F("Placez les 3 capteurs sur le BLANC, puis envoyez un caractere."));
  Serial.println(F("Mesure du blanc pendant 5 secondes (ne bougez pas)..."));
  const StatistiquesCalibration blanc = mesurerStatistiquesCapteurs();

  attendreEntreeSerie(F("Faites passer lentement les 3 capteurs sur la LIGNE NOIRE, puis envoyez un caractere."));
  Serial.println(F("Mesure du noir pendant 5 secondes (balayez gauche-droite sur la ligne)..."));
  const StatistiquesCalibration noir = mesurerStatistiquesCapteurs();

  Serial.println();
  Serial.println(F("Calibration: moyenne, minimum et maximum"));
  afficherStatistiquesCapteur(F("Gauche"), blanc.gauche, noir.gauche);
  afficherStatistiquesCapteur(F("Centre"), blanc.centre, noir.centre);
  afficherStatistiquesCapteur(F("Droite"), blanc.droite, noir.droite);

  // Valeurs prêtes à copier-coller en haut de DetecteurSuiveurLigne.cpp
  // (blanc = max sur blanc pour éviter le bruit, noir = 90 % du pic noir mesuré)
  Serial.println();
  Serial.println(F("--- Copier-coller dans DetecteurSuiveurLigne.cpp ---"));
  Serial.print(F("constexpr float BLANC_GAUCHE = ")); Serial.print(static_cast<float>(blanc.gauche.maximum), 1); Serial.println(F("f;"));
  Serial.print(F("constexpr float NOIR_GAUCHE  = ")); Serial.print(noir.gauche.maximum * 0.90f, 1); Serial.println(F("f;"));
  Serial.print(F("constexpr float BLANC_CENTRE = ")); Serial.print(static_cast<float>(blanc.centre.maximum), 1); Serial.println(F("f;"));
  Serial.print(F("constexpr float NOIR_CENTRE  = ")); Serial.print(noir.centre.maximum * 0.90f, 1); Serial.println(F("f;"));
  Serial.print(F("constexpr float BLANC_DROITE = ")); Serial.print(static_cast<float>(blanc.droite.maximum), 1); Serial.println(F("f;"));
  Serial.print(F("constexpr float NOIR_DROITE  = ")); Serial.print(noir.droite.maximum * 0.90f, 1); Serial.println(F("f;"));
  Serial.println(F("----------------------------------------------------"));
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

bool estAligneeLigne() {
  const MesuresCapteursSuiveurLigne m = lireCapteursSuiveurLigne();
  const float g = normaliserCapteur(m.gauche, BLANC_GAUCHE, NOIR_GAUCHE);
  const float c = normaliserCapteur(m.centre, BLANC_CENTRE, NOIR_CENTRE);
  const float d = normaliserCapteur(m.droite, BLANC_DROITE, NOIR_DROITE);
  return (c >= 0.50f) && (fabsf(d - g) <= 0.25f);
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
  const float g = normaliserCapteur(mesures.gauche, BLANC_GAUCHE, NOIR_GAUCHE);
  const float c = normaliserCapteur(mesures.centre, BLANC_CENTRE, NOIR_CENTRE);
  const float d = normaliserCapteur(mesures.droite, BLANC_DROITE, NOIR_DROITE);
  const float pic = fmaxf(c, fmaxf(g, d));

  const bool lignePerdue = (pic < SEUIL_PIC_PERDU);

  if (lignePerdue) {
    if (debutLignePerdueMs == 0UL) {
      debutLignePerdueMs = maintenant;
      debutBalayageMs = 0UL;
      rechercheInversee = false;
      sensRecherche = (dernierVirage == DROITE) ? DROITE : GAUCHE;
    }
    // Pendant les 60 ms d'anti-rebond, ralentir en gardant le dernier omegaCibleDegS
    // au lieu de filer tout droit hors de la ligne.
    if (maintenant - debutLignePerdueMs < DELAI_LIGNE_PERDUE_MS) {
      vitesseCibleMs = 0.5f * vitesseBaseActuelleMs;
      return Mouvement2::piloter(vitesseCibleMs, omegaCibleDegS);
    }

    etaitPerdue = true;

    if (debutBalayageMs == 0UL) {
      debutBalayageMs = maintenant;
    } else if (!rechercheInversee && (maintenant - debutBalayageMs > DUREE_MAX_BALAYAGE_MS)) {
      // Si la ligne n'est pas retrouvée après ~55°, inverser le sens au lieu de faire un 180° !
      sensRecherche = (sensRecherche == GAUCHE) ? DROITE : GAUCHE;
      rechercheInversee = true;
      debutBalayageMs = maintenant;
    }

    integrale *= 0.9f;
    deriveeFiltree = 0.0f;

    vitesseCibleMs = VITESSE_RECHERCHE_MS;
    // Convention Mouvement2 : omega > 0 tourne à gauche (antihoraire), omega < 0 à droite.
    omegaCibleDegS = (sensRecherche == GAUCHE) ? OMEGA_RECHERCHE_DEG_S : -OMEGA_RECHERCHE_DEG_S;
    return Mouvement2::piloter(vitesseCibleMs, omegaCibleDegS);
  }
  debutLignePerdueMs = 0UL;
  debutBalayageMs = 0UL;
  rechercheInversee = false;

  // Erreur continue dans [-1.0 (ligne à gauche) .. +1.0 (ligne à droite)].
  // Aux intersections en T (g ≈ c ≈ d ≈ 1.0), l'erreur reste proche de 0.
  const float somme = g + c + d;
  const float erreurBrute = (somme > 0.001f) ? (d - g) / somme : 0.0f;

  const bool modeRapide = (vitesseBaseActuelleMs > SEUIL_MODE_RAPIDE_MS);
  const float tauErreur = modeRapide ? TAU_FILTRE_ERREUR_RAPIDE : TAU_FILTRE_ERREUR;
  const float tauD = modeRapide ? TAU_FILTRE_D_RAPIDE : TAU_FILTRE_D;

  if (nouveauDepart || etaitPerdue) {
    // Reprise sans pic de dérivée au démarrage ou en retrouvant la ligne.
    erreurFiltree = erreurBrute;
    erreurPrecedente = erreurBrute;
    deriveeFiltree = 0.0f;
    etaitPerdue = false;
  } else {
    const float alphaE = dt / (tauErreur + dt);
    erreurFiltree += alphaE * (erreurBrute - erreurFiltree);
  }

  // Mémoriser le côté à partir de l'erreur brute (sans retard de filtre)
  // pour toujours tourner du bon côté si le robot quitte la ligne.
  if (erreurBrute > 0.12f) {
    dernierVirage = DROITE;
  } else if (erreurBrute < -0.12f) {
    dernierVirage = GAUCHE;
  }

  // La dérivée agit sur erreurFiltree (bornée pour éviter tout coup brusque).
  const float deriveeBrute = (erreurFiltree - erreurPrecedente) / dt;
  const float alphaD = dt / (tauD + dt);
  deriveeFiltree = borne(deriveeFiltree + alphaD * (deriveeBrute - deriveeFiltree),
                         -DERIVEE_MAX, DERIVEE_MAX);
  erreurPrecedente = erreurFiltree;

  // Gains adaptés à la vitesse : plus réactif et amorti à 0.20 m/s, inchangé à 0.12 m/s.
  const float zoneMorte = modeRapide ? ZONE_MORTE_RAPIDE : ZONE_MORTE_ERREUR;
  const float kpLigne = modeRapide ? KP_LIGNE_RAPIDE : KP_LIGNE;
  const float kpVirage = modeRapide ? KP_VIRAGE_RAPIDE : KP_VIRAGE;
  const float kdLigne = modeRapide ? KD_LIGNE_RAPIDE : KD_LIGNE;
  const float reductionVirage = modeRapide ? REDUCTION_VITESSE_VIRAGE_RAPIDE : REDUCTION_VITESSE_VIRAGE;

  // P progressif (doux en ligne droite, fort en virage) + zone morte au centre.
  const float erreurUtile = appliquerZoneMorte(erreurFiltree, zoneMorte);
  const float termeP = kpLigne * erreurUtile + kpVirage * erreurUtile * fabsf(erreurUtile);

  integrale = borne(integrale + KI_LIGNE * erreurUtile * dt, -INTEGRALE_MAX_DEG_S, INTEGRALE_MAX_DEG_S);

  // correction > 0 = tourner à droite => omega Mouvement2 = -correction.
  const float correctionDegS = borne(
      termeP + integrale + kdLigne * deriveeFiltree,
      -OMEGA_MAX_DEG_S,
      OMEGA_MAX_DEG_S);

  vitesseCibleMs = vitesseBaseActuelleMs - reductionVirage * (erreurUtile * erreurUtile);
  omegaCibleDegS = -correctionDegS;

  return Mouvement2::piloter(vitesseCibleMs, omegaCibleDegS);
}