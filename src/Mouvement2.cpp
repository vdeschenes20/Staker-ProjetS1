/*
 * Mouvement2.cpp - Stack3r / P13
 * Asservissement local des roues et de la trajectoire.
 * Toutes les longueurs internes sont en mètres, les angles en radians.
 * Les valeurs de calibration sont provisoires : tester sur le robot.
 */
#include <Arduino.h>
#include <LibRobus.h>
#include <math.h>
#include <stdint.h>
#include "Mouvement2.h"

namespace Mouvement2 {
namespace {

// ============================================================================
// 1. PARAMÈTRES MODIFIABLES
// ============================================================================

// Géométrie effective, à calibrer sur le coroplast avec le robot chargé.
constexpr float DIAMETRE_ROUE_G = 0.07632f;     // m
constexpr float DIAMETRE_ROUE_D = 0.07632f;     // m
constexpr float ECART_ROUES = 0.221f;         // m, entre centres des roues
constexpr float TICKS_PAR_TOUR_G = 3200.0f;
constexpr float TICKS_PAR_TOUR_D = 3200.0f;
constexpr uint8_t ENCODEUR_G = 0;
constexpr uint8_t ENCODEUR_D = 1;
constexpr int SIGNE_ENCODEUR_G = 1;          // +1 ou -1, vérifier avant essai
constexpr int SIGNE_ENCODEUR_D = 1;
constexpr int SIGNE_MOTEUR_G = 1;            // +1 ou -1, selon montage
constexpr int SIGNE_MOTEUR_D = 1;

// Limites cinématiques.
constexpr float VITESSE_LINEAIRE_MAX = 0.22f; // m/s (permet 0.20 m/s hors rangées)
constexpr float VITESSE_ROUE_MAX = 0.26f;     // m/s (marge pour corriger à 0.20 m/s)
constexpr float ACCEL_LINEAIRE = 0.15f;       // m/s²
constexpr float DECEL_LINEAIRE = 0.20f;       // m/s², hors arrêt sur distance
constexpr float VITESSE_ANGULAIRE_MAX = 90.0f;// degrés/s
constexpr float ACCEL_ANGULAIRE = 100.0f;     // degrés/s²
constexpr float DECEL_ANGULAIRE = 100.0f;     // degrés/s²

// PID de vitesse : erreur en m/s, sortie PWM normalisée.
// Gains initiaux NON calibrés; KD nul pour éviter d'amplifier les ticks discrets.
struct Gains { float kp, ki, kd, kv, pwmFriction; };
constexpr Gains GAINS_G = {1.5f, 5.0f, 0.0f, 1.5f, 0.08f};
constexpr Gains GAINS_D = {1.5f, 5.0f, 0.0f, 1.5f, 0.08f};
// kv : PWM par m/s. pwmFriction : compensation approximative du frottement.
constexpr float PWM_MAX = 0.55f;             // plafond de sécurité (marge pour 0.20 m/s)
constexpr float INTEGRALE_PWM_MAX = 0.22f;   // contribution maximale de I
constexpr float VITESSE_FRICTION_RAMPE = 0.015f; // m/s, lisse la compensation
constexpr float TAU_FILTRE_VITESSE = 0.035f;  // s
constexpr float TAU_FILTRE_DERIVEE = 0.040f;  // s

// Correcteur de trajectoire (odométrie locale uniquement).
constexpr float KP_CAP = 3.0f;               // rad/s par rad
constexpr float KP_LATERAL = 8.0f;           // rad/s par m
constexpr float CORRECTION_CAP_MAX = 45.0f;  // degrés/s
constexpr float FRACTION_CORRECTION = 0.65f; // limite relative à la vitesse

// Rotation et immobilisation.
constexpr float KP_ANGLE_FINAL = 10.0f;       // rad/s par rad
constexpr float TOLERANCE_ANGLE = 1.0f;     // degrés, estimée aux encodeurs
constexpr float VITESSE_ROUE_ARRETEE = 0.004f; // m/s
constexpr float VITESSE_ANGULAIRE_ARRETEE = 3.0f; // degrés/s
constexpr unsigned long STABILISATION_MS = 120;
constexpr unsigned long DELAI_IMMOBILISATION_MS = 1200;
constexpr float FACTEUR_TIMEOUT_ROTATION = 3.0f;
constexpr float MARGE_TIMEOUT_ROTATION_S = 4.0f;
constexpr unsigned long TIMEOUT_ROTATION_MAX_MS = 60000;

// Freinage. En virage, distance = déplacement absolu de la roue la plus rapide.
constexpr bool FREINAGE_ACTIF = false;       // ne pas activer sans valider le pont moteur
constexpr float PWM_FREINAGE_MAX = 0.10f;
constexpr float DECEL_FREINAGE_MAX = 0.40f;   // m/s², hypothèse NON mesurée
constexpr float DISTANCE_ARRET_TOL = 0.007f;  // m
constexpr float KP_SYNCHRO_FREINAGE = 3.0f;  // (m/s)/m
constexpr float FRACTION_SYNCHRO_FREINAGE = 0.35f; // limite de correction
constexpr unsigned long MESURE_INITIALE_MS = 20;
constexpr unsigned long TIMEOUT_FREINAGE_MAX_MS = 15000;
constexpr float MARGE_TIMEOUT_FREINAGE_S = 2.0f;

// Temps d'échantillonnage et détection de blocage.
constexpr unsigned long PERIODE_PID_MS = 10;
constexpr unsigned long INTERVALLE_MAX_APPELS_MS = 150;
constexpr float PWM_TEST_BLOCAGE = 0.18f;
constexpr float VITESSE_TEST_BLOCAGE = 0.005f; // m/s
constexpr unsigned long DELAI_BLOCAGE_MS = 600;

// Conversions mathématiques (pas des paramètres physiques).
constexpr float PI_LOCAL = 3.14159265358979323846f;
constexpr float RAD_PAR_DEG = PI_LOCAL / 180.0f;
constexpr float M_PAR_TICK_G = PI_LOCAL * DIAMETRE_ROUE_G / TICKS_PAR_TOUR_G;
constexpr float M_PAR_TICK_D = PI_LOCAL * DIAMETRE_ROUE_D / TICKS_PAR_TOUR_D;

// Ajouts pour avanceDistance()
constexpr float TOLERANCE_DISTANCE = 0.003f;       // m
constexpr float SEUIL_ARRET_DISTANCE = 0.001f;     // m
constexpr float KP_DISTANCE_FINAL = 4.0f;
constexpr float VITESSE_APPROCHE_DISTANCE = 0.012f; // m/s
constexpr float FACTEUR_TIMEOUT_DISTANCE = 3.0f;
constexpr float MARGE_TIMEOUT_DISTANCE_S = 4.0f;
constexpr unsigned long TIMEOUT_DISTANCE_MAX_MS = 120000;

// ============================================================================
// 2. OUTILS ET ÉTAT INTERNE
// ============================================================================
float borne(float x, float a, float b) { return fmaxf(a, fminf(x, b)); }
float signe(float x) { return (x > 0.0f) - (x < 0.0f); }
float approche(float actuel, float cible, float pas) {
    return actuel + borne(cible - actuel, -pas, pas);
}
float maxAbs(float a, float b) { return fmaxf(fabsf(a), fabsf(b)); }
float filtre(float ancien, float nouveau, float dt, float tau) {
    return ancien + (tau > 0.0f ? dt / (tau + dt) : 1.0f) * (nouveau - ancien);
}

struct PID {
    float integrale = 0.0f;   // déjà multipliée par KI (PWM)
    float vitessePrec = 0.0f;
    float derivee = 0.0f;
    float pwm = 0.0f;
    unsigned long blocageMS = 0;

    void reset(float vitesse) {
        integrale = derivee = pwm = 0.0f;
        vitessePrec = vitesse;
        blocageMS = 0;
    }

    float calcul(float cible, float mesure, float dt, const Gains& g,
                 float minimum, float maximum) {
        if (cible == 0.0f && minimum == 0.0f && maximum == 0.0f) {
            reset(mesure);
            return 0.0f;
        }
        const float e = cible - mesure;
        derivee = filtre(derivee, -(mesure - vitessePrec) / dt,
                         dt, TAU_FILTRE_DERIVEE);
        vitessePrec = mesure;
        const float ff = g.kv * cible + g.pwmFriction *
            borne(cible / VITESSE_FRICTION_RAMPE, -1.0f, 1.0f);
        const float base = ff + g.kp * e + g.kd * derivee;
        const float iEssai = borne(integrale + g.ki * e * dt,
                                   -INTEGRALE_PWM_MAX, INTEGRALE_PWM_MAX);
        const float sortieEssai = base + iEssai;
        // Anti-windup : refuse l'intégration qui aggrave une saturation.
        if (!((sortieEssai > maximum && iEssai > integrale) ||
              (sortieEssai < minimum && iEssai < integrale))) {
            integrale = iEssai;
        }
        pwm = borne(base + integrale, minimum, maximum);
        return pwm;
    }
};

struct Local {
    int32_t ticksG = 0, ticksD = 0;
    unsigned long dernier = 0;
    float vG = 0, vD = 0, bruteG = 0, bruteD = 0;
    float x = 0, y = 0, theta = 0;
    float sG = 0, sD = 0;
    float cheminG = 0, cheminD = 0; // distances absolues cumulées
    PID pidG, pidD;
};
Local local;
enum class Mode { Aucun, Avance, Pilotage, Distance, Rotation, Freinage };
Mode mode = Mode::Aucun;
Etat resultat = Etat::Inactif;
bool (*conditionArret)() = nullptr;
float vReference = 0.0f;
float omegaReference = 0.0f;

void moteurs(float g, float d) {
    MOTOR_SetSpeed(LEFT, SIGNE_MOTEUR_G * borne(g, -PWM_MAX, PWM_MAX));
    MOTOR_SetSpeed(RIGHT, SIGNE_MOTEUR_D * borne(d, -PWM_MAX, PWM_MAX));
}
void finir(Etat e) {
    moteurs(0, 0);
    local.pidG.reset(local.vG);
    local.pidD.reset(local.vD);
    vReference = 0.0f;
    omegaReference = 0.0f;
    mode = Mode::Aucun;
    resultat = e;
}
bool interruption() {
    if (conditionArret && conditionArret()) {
        finir(Etat::Interrompu);
        return true;
    }
    return false;
}
void initialiser(Mode nouveau) {
    local = Local();
    local.ticksG = ENCODER_Read(ENCODEUR_G);
    local.ticksD = ENCODER_Read(ENCODEUR_D);
    local.dernier = millis();
    vReference = 0.0f;
    omegaReference = 0.0f;
    mode = nouveau;
    resultat = Etat::EnCours;
}

// Soustraction modulo 2^32 pour gérer le débordement des compteurs.
float deltaTicks(int32_t actuel, int32_t ancien) {
    const uint32_t delta = uint32_t(actuel) - uint32_t(ancien);
    if (delta <= 0x7FFFFFFFUL) return float(delta);
    return -float(uint32_t(0) - delta);
}

bool echantillon(float& dt, bool premier = false,
                 unsigned long periode = PERIODE_PID_MS) {
    const unsigned long maintenant = millis();
    const unsigned long ecoule = maintenant - local.dernier;
    if (ecoule < periode) return false;
    dt = ecoule / 1000.0f;
    const int32_t g = ENCODER_Read(ENCODEUR_G);
    const int32_t d = ENCODER_Read(ENCODEUR_D);
    const float dsG = SIGNE_ENCODEUR_G * M_PAR_TICK_G * deltaTicks(g, local.ticksG);
    const float dsD = SIGNE_ENCODEUR_D * M_PAR_TICK_D * deltaTicks(d, local.ticksD);
    local.ticksG = g;
    local.ticksD = d;
    local.dernier = maintenant;
    local.bruteG = dsG / dt;
    local.bruteD = dsD / dt;
    local.vG = premier ? local.bruteG : filtre(local.vG, local.bruteG, dt, TAU_FILTRE_VITESSE);
    local.vD = premier ? local.bruteD : filtre(local.vD, local.bruteD, dt, TAU_FILTRE_VITESSE);
    local.sG += dsG;
    local.sD += dsD;
    local.cheminG += fabsf(dsG);
    local.cheminD += fabsf(dsD);
    const float ds = (dsD + dsG) * 0.5f;
    const float dtheta = (dsD - dsG) / ECART_ROUES;
    // Intégration au point milieu, suffisamment fine à 100 Hz.
    local.x += ds * cosf(local.theta + 0.5f * dtheta);
    local.y += ds * sinf(local.theta + 0.5f * dtheta);
    local.theta += dtheta;
    return true;
}

bool mesurerDepart() {
    // Conserve la dernière commande externe durant cette courte mesure.
    float dt;
    while (!echantillon(dt, true, MESURE_INITIALE_MS)) {
        if (interruption()) return false;
        delay(1);
    }
    local.pidG.reset(local.vG);
    local.pidD.reset(local.vD);
    return true;
}

bool roueBloquee(PID& pid, float vitesse, float dt) {
    if (fabsf(pid.pwm) >= PWM_TEST_BLOCAGE &&
        signe(pid.pwm) * vitesse < VITESSE_TEST_BLOCAGE) {
        pid.blocageMS += (unsigned long)(dt * 1000.0f + 0.5f);
    } else pid.blocageMS = 0;
    return pid.blocageMS >= DELAI_BLOCAGE_MS;
}

float pwmRoue(PID& pid, float cible, float vitesse, float dt, const Gains& g,
              bool freinage, float sensInitial) {
    if (cible == 0.0f && !freinage) {
        pid.reset(vitesse);
        return 0.0f;
    }
    // Pendant le freinage, le sens initial reste l'unique sens moteur autorisé,
    // sauf si le freinage actif a été explicitement validé et activé.
    const float sens = freinage ? sensInitial : signe(cible);
    if (sens == 0.0f) { pid.reset(vitesse); return 0.0f; }
    const float oppose = freinage && FREINAGE_ACTIF &&
                         sens * vitesse > VITESSE_ROUE_ARRETEE ? PWM_FREINAGE_MAX : 0.0f;
    const float minimum = sens > 0.0f ? -oppose : -PWM_MAX;
    const float maximum = sens > 0.0f ? PWM_MAX : oppose;
    if (cible == 0.0f) {
        pid.reset(vitesse);
        if (oppose == 0.0f) return 0.0f;
        return borne(-g.kp * vitesse, minimum, maximum);
    }
    return pid.calcul(cible, vitesse, dt, g, minimum, maximum);
}

bool asservir(float cibleG, float cibleD, float dt, bool freinage = false,
              float sensG = 0.0f, float sensD = 0.0f) {
    const float maxi = maxAbs(cibleG, cibleD);
    if (maxi > VITESSE_ROUE_MAX) {
        cibleG *= VITESSE_ROUE_MAX / maxi;
        cibleD *= VITESSE_ROUE_MAX / maxi;
    }
    const float pwmG = pwmRoue(local.pidG, cibleG, local.vG, dt, GAINS_G, freinage, sensG);
    const float pwmD = pwmRoue(local.pidD, cibleD, local.vD, dt, GAINS_D, freinage, sensD);
    const bool bg = !freinage && roueBloquee(local.pidG, local.vG, dt);
    const bool bd = !freinage && roueBloquee(local.pidD, local.vD, dt);
    if (bg || bd) { finir(Etat::Blocage); return false; }
    moteurs(pwmG, pwmD);
    return true;
}

bool immobile() {
    return maxAbs(local.vG, local.vD) <= VITESSE_ROUE_ARRETEE &&
           maxAbs(local.bruteG, local.bruteD) <= VITESSE_ROUE_ARRETEE &&
           fabsf((local.vD - local.vG) / ECART_ROUES) <= VITESSE_ANGULAIRE_ARRETEE * RAD_PAR_DEG;
}

// Vérifie l'arrêt réel après avoir commandé PWM=0.
bool attendreImmobilisation() {
    moteurs(0, 0);
    const unsigned long debut = millis();
    unsigned long calmeDepuis = debut;
    while (millis() - debut < DELAI_IMMOBILISATION_MS) {
        if (interruption()) return false;
        float dt;
        if (!echantillon(dt)) { delay(1); continue; }
        if (!immobile()) calmeDepuis = millis();
        else if (millis() - calmeDepuis >= STABILISATION_MS) return true;
    }
    finir(Etat::DelaiDepasse);
    return false;
}

} // namespace interne

// ============================================================================
// 3. INTERFACE PUBLIQUE
// ============================================================================
void definirConditionArret(bool (*condition)()) { conditionArret = condition; }
Etat etat() { return resultat; }
Mesures mesures() {
    return {local.vG, local.vD, local.x, local.y, local.theta / RAD_PAR_DEG,
            local.sG, local.sD};
}
void arretMouvement() { finir(Etat::Inactif); }
void desactiverPID() {
    mode = Mode::Aucun;
    resultat = Etat::Inactif;
    local.pidG.reset(0.0f);
    local.pidD.reset(0.0f);
    vReference = 0.0f;
    omegaReference = 0.0f;
}

bool avance(float vitesse) {
    if (!isfinite(vitesse)) { finir(Etat::ParametreInvalide); return false; }
    if (interruption()) return false;
    if (vitesse == 0.0f) { arretMouvement(); return true; }
    vitesse = borne(vitesse, -VITESSE_LINEAIRE_MAX, VITESSE_LINEAIRE_MAX);
    if (mode != Mode::Avance) {
        initialiser(Mode::Avance);
        if (!mesurerDepart()) return false;
        vReference = borne((local.vG + local.vD) * 0.5f,
                           -VITESSE_LINEAIRE_MAX, VITESSE_LINEAIRE_MAX);
        // L'instant de prise de contrôle est la référence géométrique.
    }
    if (millis() - local.dernier > INTERVALLE_MAX_APPELS_MS) {
        finir(Etat::AppelsTropEspaces);
        return false;
    }
    float dt;
    if (!echantillon(dt)) return true;

    // Lors d'une inversion de sens, passer d'abord par une consigne nulle.
    const bool inverse = vReference * vitesse < 0.0f;
    const float cibleRampe = inverse ? 0.0f : vitesse;
    const float accel = fabsf(cibleRampe) < fabsf(vReference) ? DECEL_LINEAIRE : ACCEL_LINEAIRE;
    vReference = approche(vReference, cibleRampe, accel * dt);
    if (inverse && vReference == 0.0f) {
        local.pidG.reset(local.vG);
        local.pidD.reset(local.vD);
    }

    // Pour une marche arrière, le signe de la correction latérale s'inverse.
    const float omegaMax = fminf(CORRECTION_CAP_MAX * RAD_PAR_DEG,
        FRACTION_CORRECTION * 2.0f * fabsf(vReference) / ECART_ROUES);
    const float omega = borne(-KP_CAP * local.theta - KP_LATERAL * signe(vReference) * local.y,
                             -omegaMax, omegaMax);
    return asservir(vReference - omega * ECART_ROUES * 0.5f,
                    vReference + omega * ECART_ROUES * 0.5f, dt);
}

bool piloter(float vitesse, float omega_deg_s) {
    if (!isfinite(vitesse) || !isfinite(omega_deg_s)) {
        finir(Etat::ParametreInvalide); return false;
    }
    if (interruption()) return false;
    vitesse = borne(vitesse, -VITESSE_LINEAIRE_MAX, VITESSE_LINEAIRE_MAX);
    const float omegaCible = borne(omega_deg_s, -VITESSE_ANGULAIRE_MAX, VITESSE_ANGULAIRE_MAX) * RAD_PAR_DEG;
    constexpr unsigned long INTERVALLE_MAX_PILOTAGE_MS = 350;
    if (mode != Mode::Pilotage || (millis() - local.dernier > INTERVALLE_MAX_PILOTAGE_MS)) {
        initialiser(Mode::Pilotage);
        return true;
    }
    float dt;
    if (!echantillon(dt)) return true;

    constexpr float DECEL_PILOTAGE = 0.40f;
    const float accelLin = fabsf(vitesse) < fabsf(vReference) ? DECEL_PILOTAGE : ACCEL_LINEAIRE;
    vReference = approche(vReference, vitesse, accelLin * dt);

    constexpr float ACCEL_OMEGA_PILOTAGE = 220.0f * RAD_PAR_DEG;
    constexpr float ACCEL_OMEGA_PILOTAGE_RAPIDE = 450.0f * RAD_PAR_DEG;
    const float accelOmega = (fabsf(vReference) > 0.14f) ? ACCEL_OMEGA_PILOTAGE_RAPIDE : ACCEL_OMEGA_PILOTAGE;
    omegaReference = approche(omegaReference, omegaCible, accelOmega * dt);

    const float demiEcart = ECART_ROUES * 0.5f;
    return asservir(vReference - omegaReference * demiEcart,
                    vReference + omegaReference * demiEcart, dt);
}

bool tourne(float angle, float vitesse_angulaire) {
    if (!isfinite(angle) || !isfinite(vitesse_angulaire) || vitesse_angulaire <= 0.0f) {
        finir(Etat::ParametreInvalide); return false;
    }
    if (interruption()) return false;
    moteurs(0, 0);
    initialiser(Mode::Rotation);
    // Hypothèse d'utilisation : robot initialement immobile.
    if (!mesurerDepart()) return false;
    if (!immobile() && !attendreImmobilisation()) return false;
    initialiser(Mode::Rotation); // angle relatif au début effectif de rotation
    const float cible = angle * RAD_PAR_DEG;
    const float omegaMax = fminf(fminf(vitesse_angulaire, VITESSE_ANGULAIRE_MAX) * RAD_PAR_DEG,
                                2.0f * VITESSE_ROUE_MAX / ECART_ROUES);
    const float tol = TOLERANCE_ANGLE * RAD_PAR_DEG;
    const float accel = ACCEL_ANGULAIRE * RAD_PAR_DEG;
    const float decel = DECEL_ANGULAIRE * RAD_PAR_DEG;
    const float duree = fabsf(cible) / omegaMax + omegaMax / accel + omegaMax / decel;
    const unsigned long timeout = (unsigned long)fminf(float(TIMEOUT_ROTATION_MAX_MS),
        1000.0f * (FACTEUR_TIMEOUT_ROTATION * duree + MARGE_TIMEOUT_ROTATION_S));
    const unsigned long debut = millis();
    unsigned long calmeDepuis = debut;
    float omegaRef = 0.0f;
    while (millis() - debut < timeout) {
        if (interruption()) return false;
        float dt;
        if (!echantillon(dt)) { delay(1); continue; }
        const float erreur = cible - local.theta;
        if (fabsf(erreur) <= tol) {
            omegaRef = 0.0f;
            if (!asservir(0, 0, dt)) return false;
            if (!immobile()) calmeDepuis = millis();
            else if (millis() - calmeDepuis >= STABILISATION_MS) {
                finir(Etat::Termine); return true;
            }
            continue;
        }
        calmeDepuis = millis();
        // Profil de vitesse limité par la distance angulaire restante.
        const float limiteFrein = sqrtf(2.0f * decel * fabsf(erreur));
        const float demande = signe(erreur) * fminf(omegaMax,
            fminf(limiteFrein, KP_ANGLE_FINAL * fabsf(erreur)));
        const bool inverse = omegaRef * demande < 0.0f;
        const float cibleRampe = inverse ? 0.0f : demande;
        const float taux = fabsf(cibleRampe) < fabsf(omegaRef) ? decel : accel;
        omegaRef = approche(omegaRef, cibleRampe, taux * dt);
        if (inverse && omegaRef == 0.0f) {
            local.pidG.reset(local.vG); local.pidD.reset(local.vD);
        }
        const float roue = omegaRef * ECART_ROUES * 0.5f;
        if (!asservir(-roue, roue, dt)) return false;
    }
    finir(Etat::DelaiDepasse);
    return false;
}

bool arreturgence(float distance) {
    if (!isfinite(distance) || distance < 0.0f) {
        finir(Etat::ParametreInvalide); return false;
    }
    if (interruption()) return false;
    if (distance == 0.0f) {
        moteurs(0, 0);
        initialiser(Mode::Freinage);
        if (!attendreImmobilisation()) return false;
        finir(Etat::Termine); return true;
    }
    const bool depuisAvance = mode == Mode::Avance;
    initialiser(Mode::Freinage);
    if (!mesurerDepart()) return false;
    const float vG0 = local.vG, vD0 = local.vD;
    const float v0 = maxAbs(vG0, vD0);
    const float d = distance / 100.0f;
    // La distance utilisée pendant la mesure initiale est comptée dans le budget.
    const float restant = d - fmaxf(local.cheminG, local.cheminD);
    if (v0 <= VITESSE_ROUE_ARRETEE || restant <= 0.0f) {
        if (!attendreImmobilisation()) return false;
        const bool ok = fmaxf(local.cheminG, local.cheminD) <= d + DISTANCE_ARRET_TOL;
        finir(ok ? Etat::Termine : Etat::DistanceNonRespectee);
        return ok;
    }
    // En sortie du PID rectiligne, ne pas transformer le bruit de mesure
    // des vitesses initiales en une courbure permanente durant le freinage.
    // Depuis le suiveur de ligne, préserver plutôt la proportion mesurée.
    const bool rectiligne = depuisAvance && vG0 * vD0 > 0.0f;
    const float ratioG = rectiligne ? 1.0f : fabsf(vG0) / v0;
    const float ratioD = rectiligne ? 1.0f : fabsf(vD0) / v0;
    const float cheminG0 = local.cheminG, cheminD0 = local.cheminD;
    const float aDemandee = v0 * v0 / (2.0f * restant);
    const float a = fminf(aDemandee, DECEL_FREINAGE_MAX);
    const float duree = v0 / a;
    const unsigned long timeout = (unsigned long)fminf(float(TIMEOUT_FREINAGE_MAX_MS),
        1000.0f * (duree + MARGE_TIMEOUT_FREINAGE_S));
    const unsigned long debut = millis();
    // Si la consigne est physiquement trop ambitieuse, PWM nul immédiatement
    // en mode passif; aucune attente à vitesse élevée avant de freiner.
    if (aDemandee > DECEL_FREINAGE_MAX && !FREINAGE_ACTIF) {
        if (!attendreImmobilisation()) return false;
        finir(Etat::DistanceNonRespectee);
        return false;
    }
    while (millis() - debut < timeout) {
        if (interruption()) return false;
        float dt;
        if (!echantillon(dt)) { delay(1); continue; }
        const float t = (millis() - debut) / 1000.0f;
        const float chemin = fmaxf(local.cheminG, local.cheminD);
        const float facteurTemps = borne(1.0f - a * t / v0, 0.0f, 1.0f);
        // Limite supplémentaire basée sur la distance restante : la priorité
        // est de ne pas continuer à alimenter les moteurs au-delà de la cible.
        const float facteurDistance = sqrtf(2.0f * a * fmaxf(0.0f, d - chemin)) / v0;
        const float facteur = fminf(facteurTemps, facteurDistance);
        if (facteur <= 0.0f || chemin >= d) {
            if (!attendreImmobilisation()) return false;
            const float parcouru = fmaxf(local.cheminG, local.cheminD);
            const bool ok = fabsf(parcouru - d) <= DISTANCE_ARRET_TOL;
            finir(ok ? Etat::Termine : Etat::DistanceNonRespectee);
            return ok;
        }
        // Synchroniser les distances dans le rapport voulu, sans jamais
        // inverser la consigne de vitesse pendant un freinage.
        const float eSynchro = ratioD * (local.cheminG - cheminG0) -
                               ratioG * (local.cheminD - cheminD0);
        const float base = v0 * facteur;
        const float corr = borne(KP_SYNCHRO_FREINAGE * eSynchro,
            -FRACTION_SYNCHRO_FREINAGE * base, FRACTION_SYNCHRO_FREINAGE * base);
        const float refG = signe(vG0) * borne(base * ratioG - corr * ratioD, 0.0f, VITESSE_ROUE_MAX);
        const float refD = signe(vD0) * borne(base * ratioD + corr * ratioG, 0.0f, VITESSE_ROUE_MAX);
        if (!asservir(refG, refD, dt, true, signe(vG0), signe(vD0))) return false;
    }
    finir(Etat::DelaiDepasse);
    return false;
}

bool avanceDistance(float distance, float vitesse) {
    if (!isfinite(distance) || !isfinite(vitesse) || vitesse <= 0.0f) {
        finir(Etat::ParametreInvalide);
        return false;
    }

    if (interruption()) return false;

    // Initialisation du référentiel local.
    moteurs(0, 0);
    initialiser(Mode::Distance);

    if (!mesurerDepart()) return false;
    if (!attendreImmobilisation()) return false;

    initialiser(Mode::Distance);

    const float cible = fabsf(distance) / 100.0f;
    const float sens = signe(distance);

    const float vitesseMax = fminf(vitesse,
        fminf(VITESSE_LINEAIRE_MAX, VITESSE_ROUE_MAX));

    const float vitesseApproche = fminf(vitesseMax,
        VITESSE_APPROCHE_DISTANCE);

    const float duree = cible / vitesseMax
        + vitesseMax / ACCEL_LINEAIRE
        + vitesseMax / DECEL_LINEAIRE;

    const unsigned long timeout = (unsigned long)fminf(
        float(TIMEOUT_DISTANCE_MAX_MS),
        1000.0f * (FACTEUR_TIMEOUT_DISTANCE * duree
        + MARGE_TIMEOUT_DISTANCE_S));

    const unsigned long debut = millis();

    while (millis() - debut < timeout) {
        if (interruption()) return false;

        float dt;

        if (!echantillon(dt)) {
            delay(1);
            continue;
        }

        // Distance restante sur l'axe initial du robot.
        const float restant = cible - sens * local.x;

        // Vérification de l'atteinte de la cible.
        if (restant <= fminf(SEUIL_ARRET_DISTANCE, TOLERANCE_DISTANCE)) {

            if (!attendreImmobilisation()) return false;

            if (fabsf(cible - sens * local.x) <= TOLERANCE_DISTANCE) {
                finir(Etat::Termine);
                return true;
            }

            if (sens * local.x > cible) {
                finir(Etat::DistanceNonRespectee);
                return false;
            }

            vReference = 0.0f;
            local.pidG.reset(local.vG);
            local.pidD.reset(local.vD);

            continue;
        }

        // Calcul de la vitesse permettant de freiner avant la cible.
        const float limiteFrein =
            sqrtf(2.0f * DECEL_LINEAIRE * restant);

        const float limitePosition =
            fmaxf(vitesseApproche, KP_DISTANCE_FINAL * restant);

        const float demande = sens * fminf(vitesseMax,
            fminf(limiteFrein, limitePosition));

        // Accélération et décélération progressives.
        const float taux = fabsf(demande) < fabsf(vReference)
            ? DECEL_LINEAIRE : ACCEL_LINEAIRE;

        vReference = approche(vReference, demande, taux * dt);

        // Correction angulaire et latérale.
        const float omegaMax = fminf(
            CORRECTION_CAP_MAX * RAD_PAR_DEG,
            FRACTION_CORRECTION * 2.0f
            * fabsf(vReference) / ECART_ROUES);

        const float omega = borne(
            -KP_CAP * local.theta
            -KP_LATERAL * signe(vReference) * local.y,
            -omegaMax, omegaMax);

        // Asservissement indépendant des deux roues.
        if (!asservir(
            vReference - omega * ECART_ROUES * 0.5f,
            vReference + omega * ECART_ROUES * 0.5f,
            dt)) return false;
    }

    finir(Etat::DelaiDepasse);
    return false;
}

} // namespace Mouvement2
