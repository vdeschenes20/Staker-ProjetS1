
/*
 * Projet Stack3r | Équipe P13
 * ActionsRobot.cpp | Intégration du déplacement et de la pince
 */

#include <Arduino.h>
#include <math.h>
#include "Bluetooth.h"
#include "Commande.h"
#include "capteurCouleur.h"
#include "ActionsRobot.h"
#include "DataBase.h"
#include "DelRGB.h"
#include "DetecteurSuiveurLigne.h"
#include "SDdriver.h"
#include "Sonar.h"
#include "SRF04Sonar.h"
#include "LibRobus.h"
#include "Mouvement.h"
#include "Mouvement2.h"
#include "Pince_servo.h"


float distance_mur_ligne = 0.0f;

namespace {
constexpr float DISTANCE_MAX_SONAR_CM = 300.0f;
constexpr unsigned long DELAI_ECHO_SONAR_US = 25000UL;
constexpr float DEMI_ANGLE_SCAN = 20.0f;
constexpr float VITESSE_SCAN = 15.0f;
constexpr unsigned long TIMEOUT_SCAN_MS = 8000UL;
constexpr unsigned long PERIODE_SONAR_MS = 50UL;
constexpr unsigned long TIMEOUT_ATTENTE_REPERE_MS = 120000UL;
constexpr unsigned long TIMEOUT_RECHERCHE_LIGNE_MS = 10000UL;
unsigned long delaiDetection = 6000UL;

bool lireDistanceSonar(float& distance) {
    distance = sonar.getRange(DELAI_ECHO_SONAR_US);
    return isfinite(distance) && distance > 0.0f &&
           distance <= DISTANCE_MAX_SONAR_CM;
}

float mediane5(const float valeurs[5]) {
    float triees[5];
    for (uint8_t i = 0; i < 5; ++i) triees[i] = valeurs[i];
    for (uint8_t i = 0; i < 4; ++i) {
        for (uint8_t j = i + 1; j < 5; ++j) {
            if (triees[j] < triees[i]) {
                const float temporaire = triees[i];
                triees[i] = triees[j];
                triees[j] = temporaire;
            }
        }
    }
    return triees[2];
}

void arreterSurErreur(const char* message) {
    Mouvement2::arretMouvement();
    AX_BuzzerOFF();
    envoyerTexteBluetooth(message);
}

bool lireCoordonnees(const String& position, int coordonnees[3]) {
    const int virgule = position.indexOf(',');
    const int point = position.indexOf('.');
    if (virgule >= 0 && point >= 0) return false;
    const char separateur = virgule >= 0 ? ',' : '.';
    int debut = 0;

    for (int i = 0; i < 3; ++i) {
        int fin = position.indexOf(separateur, debut);
        if ((i < 2 && fin < 0) || (i == 2 && fin >= 0)) return false;
        if (fin < 0) fin = position.length();
        if (fin - debut != 1) return false;
        const char chiffre = position[debut];
        if (chiffre < '1' || chiffre > '9') return false;
        coordonnees[i] = chiffre - '0';
        debut = fin + 1;
    }

    if (coordonnees[2] > 2) return false;
    return true;
}

bool avancerJusquaDistance(float distanceCible) {
    while (true) {
        float distance;
        if (!lireDistanceSonar(distance)) {
            arreterSurErreur("Sonar invalide, approche arretee");
            return false;
        }
        if (distance <= distanceCible) {
            Mouvement2::arretMouvement();
            return true;
        }
        if (!Mouvement2::avance(0.02f)) {
            arreterSurErreur("Echec mouvement, approche arretee");
            return false;
        }
        delay(PERIODE_SONAR_MS);
    }
}

bool reculerJusquaDistance(float distanceCible) {
    if (!isfinite(distanceCible) || distanceCible <= 0.0f ||
        distanceCible > DISTANCE_MAX_SONAR_CM) {
        arreterSurErreur("Distance sonar cible invalide");
        return false;
    }

    while (true) {
        float distance;
        if (!lireDistanceSonar(distance)) {
            arreterSurErreur("Sonar invalide, recul arrete");
            return false;
        }
        if (distance >= distanceCible) {
            Mouvement2::arretMouvement();
            return true;
        }
        if (!Mouvement2::avance(-0.05f)) {
            arreterSurErreur("Echec mouvement, recul arrete");
            return false;
        }
        delay(PERIODE_SONAR_MS);
    }
}
}

// La base valide la case avant l'appel. Position : colonne,rang,hauteur.
// Numéro : texte, par exemple "001". "---" signifie aucun numéro.
// État : "1" = placé.
// En mode réel, retourner true après confirmation physique, false si échec.
// Le CSV est modifié seulement après true.
// Pour un trajet long, prévoir une machine à états pour continuer à lire
// la manette et l'arrêt. Ces fonctions synchrones servent au test.
bool ScannerMur() {
    distance_mur_ligne = 0.0f;
    if (!Mouvement2::tourne(DEMI_ANGLE_SCAN, VITESSE_SCAN)) {
        arreterSurErreur("Echec rotation sonar");
        return false;
    }

    const float angleDepart = Mouvement2::mesures().angle;
    float angleActuel = angleDepart;
    float angleMin = 0.0f;
    float distanceMin = INFINITY;
    float distances[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    float angles[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    uint8_t nombreMesures = 0;
    uint8_t prochaineMesure = 0;
    const unsigned long debut = millis();

    while (angleActuel > angleDepart - 2.0f * DEMI_ANGLE_SCAN) {
        if (millis() - debut >= TIMEOUT_SCAN_MS ||
            !Mouvement2::piloter(0.0f, -VITESSE_SCAN)) {
            arreterSurErreur("Echec balayage sonar");
            return false;
        }

        angleActuel = angleDepart + Mouvement2::mesures().angle;
        if (angleActuel <= angleDepart - 2.0f * DEMI_ANGLE_SCAN) break;

        float distance;
        if (!lireDistanceSonar(distance)) {
            nombreMesures = 0;
            prochaineMesure = 0;
        } else {
            distances[prochaineMesure] = distance;
            angles[prochaineMesure] = angleActuel;
            prochaineMesure = (prochaineMesure + 1) % 5;
            if (nombreMesures < 5) ++nombreMesures;

            if (nombreMesures == 5) {
                const float distanceMediane = mediane5(distances);
                float angleMoyen = 0.0f;
                for (uint8_t i = 0; i < 5; ++i) {
                    angleMoyen += angles[i];
                }
                angleMoyen /= 5.0f;
                if (distanceMediane < distanceMin) {
                    distanceMin = distanceMediane;
                    angleMin = angleMoyen;
                }
            }
        }
        delay(PERIODE_SONAR_MS);
    }

    Mouvement2::arretMouvement();
    angleActuel = angleDepart + Mouvement2::mesures().angle;
    if (!isfinite(distanceMin) ||
        !Mouvement2::tourne(angleMin - angleActuel, VITESSE_SCAN)) {
        arreterSurErreur("Aucun alignement sonar valide");
        return false;
    }

    distance_mur_ligne = distanceMin;
    return true;
}

bool allerPlacer(const String& numero, const String& type, const String& position,
                 const String& etat) {
    if (!allerACoord(position) || !laisserObjet(position) || !retour(position)) return false;
    return true;
}

bool allerChercher(const String& numero, const String& type, const String& position,
                   const String& etat) {
    if (!allerACoord(position) || !prendreObjet(position) || !retour(position)) return false;
    
    // Déposer l'objet au plus bas
    envoyerTexteBluetooth("Deposer l'objet");
    Serial.println("Deposer l'objet");
    faireMouvement(false, GAP_CANNETTE_ETAGERE);

    // Ouverture de la pince
    envoyerTexteBluetooth("Ouverture de la pince");
    Serial.println("Ouverture de la pince");
    pince.write(angleOuvert);

    // Laisser l'objet se stabiliser
    delay(2500);
    return true;
}

bool laisserObjet(const String& position){
    int niveau = getNiveau(position);
    if (niveau < 1 || niveau > 2) {
        arreterSurErreur("Niveau de rangement invalide");
        return false;
    }

    envoyerTexteBluetooth("Alignement correct, monter la pince");
    Serial.println("Alignement correct, monter la pince");

    // Lever la pince
    faireMouvement(true, HAUTEURS[niveau-1] + GAP_CANNETTE_ETAGERE);

    envoyerTexteBluetooth("Hauteur de la pince correcte, s'avancer");
    Serial.println("Hauteur de la pince correcte, s'avancer");
    
    // Avancer avec sonar
    if (!avancerJusquaDistance(DISTANCE_CRITIQUE_MUR_SONAR)) return false;

    envoyerTexteBluetooth("Distance atteinte");
    Serial.println("Distance atteinte");

    // Déposer l'objet au plus bas
    envoyerTexteBluetooth("Deposer l'objet");
    Serial.println("Deposer l'objet");
    faireMouvement(false, GAP_CANNETTE_ETAGERE);

    // Ouverture de la pince
    envoyerTexteBluetooth("Ouverture de la pince");
    Serial.println("Ouverture de la pince");
    pince.write(angleOuvert);

    // Laisser l'objet se stabiliser
    delay(2500);
    
    // Reculer avec sonar
    envoyerTexteBluetooth("Recul");
    Serial.println("Recul");
    AX_BuzzerON();

    if (!reculerJusquaDistance(distance_mur_ligne)) return false;
    AX_BuzzerOFF();

    // Fermeture de la pince
    pince.write(angleFerme);
    envoyerTexteBluetooth("Fermeture de la pince");
    Serial.println("Fermeture de la pince");
    return true;
    /*
    // Descendre la pince
    faireMouvement(false, HAUTEURS[niveau-1]);
    envoyerTexteBluetooth("Pince descendue");
    Serial.println("Pince descendue");*/
}

bool prendreObjet(const String& position){
    int niveau = getNiveau(position);
    if (niveau < 1 || niveau > 2) {
        arreterSurErreur("Niveau de rangement invalide");
        return false;
    }

    Serial.println("J'essaie de bouger la pince");
    envoyerTexteBluetooth("Alignement correct, monter la pince");
    Serial.println("Alignement correct, monter la pince");

    // Lever la pince
    faireMouvement(true, HAUTEURS[niveau-1]); 

    envoyerTexteBluetooth("Hauteur de la pince correcte, ouverture de la pince");
    Serial.println("Hauteur de la pince correcte, ouverture de la pince");

    // Ouverture de la pince
    pince.write(angleOuvert);
    
    // Avancer avec sonar
    if (!avancerJusquaDistance(DISTANCE_CRITIQUE_MUR_SONAR)) return false;

    envoyerTexteBluetooth("Distance atteinte");
    Serial.println("Distance atteinte");

    // Fermeture de la pince
    envoyerTexteBluetooth("Fermeture de la pince");
    Serial.println("Fermeture de la pince");
    pince.write(angleFerme);

    // Surélever l'objet un petit peu
    faireMouvement(true, GAP_CANNETTE_ETAGERE);
    envoyerTexteBluetooth("Objet acquis");
    Serial.println("Objet acquis");
    
    // Reculer avec sonar
    envoyerTexteBluetooth("Recul");
    Serial.println("Recul");

    if (!isfinite(distance_mur_ligne) || distance_mur_ligne <= 0.0f ||
        distance_mur_ligne > DISTANCE_MAX_SONAR_CM) {
        arreterSurErreur("Distance sonar cible invalide");
        return false;
    }

    unsigned long dernierOn = millis();
    unsigned long dernierOff = millis() - 100;
        
    while (true) {
        float distance;
        if (!lireDistanceSonar(distance)) {
            arreterSurErreur("Sonar invalide, recul arrete");
            return false;
        }
        if (distance >= distance_mur_ligne) break;
        if (!Mouvement2::avance(-0.05f)) {
            arreterSurErreur("Echec mouvement, recul arrete");
            return false;
        }
        if (millis() >= dernierOn + 200) {
            set_DELrgb_color(255,255,0);
            AX_BuzzerON();
            dernierOn = millis();
        }
        if (millis() >= dernierOff + 200) {
            set_DELrgb_color(0,0,0);
            AX_BuzzerOFF();
            dernierOff = millis();
        }
        delay(PERIODE_SONAR_MS);
    }
    set_DELrgb_color(255,255,0);
    AX_BuzzerOFF();

    Mouvement2::arretMouvement();

    // Descendre la pince
    faireMouvement(false, GAP_CANNETTE_ETAGERE);
    envoyerTexteBluetooth("Pince descendue");
    Serial.println("Pince descendue");
    return true;
    /*
    // Descendre la pince
    faireMouvement(false, HAUTEURS[niveau-1] + GAP_CANNETTE_ETAGERE);
    envoyerTexteBluetooth("Pince descendue");
    Serial.println("Pince descendue");*/
}

bool arretObstacle(){
    bool okBluetooth = false;
    bool okBouton = false;

    envoyerTexteBluetooth("Obstacle !");
    Serial.println("Obstacle !");
    set_DELrgb_color(255, 0, 0);    // rouge

    if (!Mouvement2::arreturgence(7)) {
        arreterSurErreur("Echec arret obstacle");
        return false;
    }

    /*
    // Attendre signaux départ
    while(mesureSonar() || !okBouton || !okBluetooth){
        // okBluetooth = QQCHOSE; *
        // okBouton = QQCHOSEDAUTRE; *
    }*/

    delay(5000);

    envoyerTexteBluetooth("Reprise de l'activite");
    Serial.println("Reprise de l'activite");
    set_DELrgb_color(0, 255, 0);    // vert
    return true;
}

bool allerACoord(const String& position){

    // Savoir où aller
    int coordonnees[3];
    if (!lireCoordonnees(position, coordonnees)) {
        arreterSurErreur("Coordonnees de destination invalides");
        return false;
    }
    const int rangee = coordonnees[0];
    const int baie = coordonnees[1];

    Serial.println(rangee, baie);

    // Savoir la position actuelle
    int nbLectures = 0;
    
    envoyerTexteBluetooth("En route");
    Serial.println("En route");
    set_DELrgb_color(0,255,0); // vert suit ligne

    unsigned long temps_derniere_detection = 0UL;
    const int nombreJonctions = rangee == 1 ? 1 : 2;
    unsigned long debutAttente = millis();

    while (nbLectures < nombreJonctions) {
        if (millis() - debutAttente >= TIMEOUT_ATTENTE_REPERE_MS) {
            arreterSurErreur("Timeout attente ruban bleu");
            return false;
        }
        if (mesureSonar() && !arretObstacle()) return false;
        if (!suivreLigne()) {
            arreterSurErreur("Echec suivi de ligne");
            return false;
        }

        const bool estBleu = mesurerCouleur() == BLEU;
        if (estBleu) {
            set_DELrgb_color(0, 0, 255);
        }
        if (estBleu && millis() - temps_derniere_detection > delaiDetection) {
            ++nbLectures;
            AX_BuzzerON();
            delay(50);
            AX_BuzzerOFF();
            temps_derniere_detection = millis();
        }
    }

    bool accepterDetection = false;

    // Jonctions
    if (rangee <= 3) {
    // Arrêt du suiveur de ligne
    
        set_DELrgb_color(0, 0, 255);    // bleu
        if (!Mouvement2::arreturgence(3.0f)) {
            arreterSurErreur("Echec arret a la jonction");
            return false;
        }
        envoyerTexteBluetooth("Arret du suiveur de ligne");
        Serial.println("Arret du suiveur de ligne");

        envoyerTexteBluetooth("Virage a gauche");
        Serial.println("Virage a gauche");

        if (!Mouvement2::tourne(60.0f, 30.0f)) {
            arreterSurErreur("Echec virage vers la rangee");
            return false;
        }
        MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
        const unsigned long debutRecentrement = millis();
        while(mesures.centre <= 146) {
            if (millis() - debutRecentrement >= TIMEOUT_RECHERCHE_LIGNE_MS) {
                arreterSurErreur("Timeout recentrage ligne");
                return false;
            }
            if (!Mouvement2::avance(0.06f)) {
                arreterSurErreur("Echec recentrage ligne");
                return false;
            }
            mesures = lireCapteursSuiveurLigne();
        }
    }

    set_DELrgb_color(0,255,0); // vert
    
    // Se rendre à la baie
    nbLectures = 0;
    Mouvement2::desactiverPID();
    reinitialiserSuiveurLigne();
    accepterDetection = true;

    debutAttente = millis();

    while (nbLectures < baie) {
        if (millis() - debutAttente >= TIMEOUT_ATTENTE_REPERE_MS) {
            arreterSurErreur("Timeout attente baie");
            return false;
        }
        if (mesureSonar() && !arretObstacle()) return false;
        if (!suivreLigne()) {
            arreterSurErreur("Echec suivi de ligne");
            return false;
        }

        const bool estBleu = mesurerCouleur() == BLEU;
        if (estBleu && millis() - temps_derniere_detection > delaiDetection &&
            accepterDetection) {
            if (nbLectures == 0) delaiDetection = 2000UL;
            ++nbLectures;
            AX_BuzzerON();
            delay(50);
            AX_BuzzerOFF();
            temps_derniere_detection = millis();
        }
    }

    set_DELrgb_color(255,255,0); // jaune

    // Arrêt du suiveur de ligne
    if (!Mouvement2::arreturgence(3.0f)) {
        arreterSurErreur("Echec arret a la baie");
        return false;
    }
    envoyerTexteBluetooth("Arret du suiveur de ligne : Arrive a destination");
    Serial.println("Arret du suiveur de ligne : Arrive a destination");

    const float angleBaie = rangee % 2 == 0 ? 90.0f : -90.0f;
    if (!Mouvement2::tourne(angleBaie, 50.0f) || !ScannerMur()) {
        arreterSurErreur("Alignement sonar impossible");
        return false;
    }

    envoyerTexteBluetooth("Rotation effectuee, s'avancer");
    Serial.println("Rotation effectuee, s'avancer");
    return true;
}

bool retour(const String& position){
    int coordonnees[3];
    if (!lireCoordonnees(position, coordonnees)) {
        arreterSurErreur("Coordonnees de retour invalides");
        return false;
    }
    const int rangee = coordonnees[0];

    int nbLectures = 0;
    const float angleRetour = rangee % 2 == 0 ? 90.0f : -90.0f;
    if (!Mouvement2::tourne(angleRetour, 50.0f)) {
        arreterSurErreur("Echec rotation retour");
        return false;
    }

    envoyerTexteBluetooth("En route");
    Serial.println("En route");
    set_DELrgb_color(0,255,0); // vert

    unsigned long debutAttente = millis();
    while (nbLectures < 1) {
        if (millis() - debutAttente >= TIMEOUT_ATTENTE_REPERE_MS) {
            arreterSurErreur("Timeout attente ruban rouge");
            return false;
        }
        if (mesureSonar() && !arretObstacle()) return false;
        if (!suivreLigne()) {
            arreterSurErreur("Echec suivi de ligne au retour");
            return false;
        }
        if (mesurerCouleur() == ROUGE) ++nbLectures;
    }

    if (rangee <= 3) {
        set_DELrgb_color(255,0,255); // rose
        if (!Mouvement2::arreturgence(3.0f)) {
            arreterSurErreur("Echec arret au retour");
            return false;
        }
        envoyerTexteBluetooth("Arret du suiveur de ligne");
        Serial.println("Arret du suiveur de ligne");

        envoyerTexteBluetooth("Virage a droite");
        Serial.println("Virage a droite");

        delay(50);
        if (!Mouvement2::tourne(-65.0f, 25.0f)) {
            arreterSurErreur("Echec virage retour");
            return false;
        }
        MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
        const unsigned long debutRecentrement = millis();
        while (mesures.centre <= 146) {
            if (millis() - debutRecentrement >= TIMEOUT_RECHERCHE_LIGNE_MS) {
                arreterSurErreur("Timeout recentrage retour");
                return false;
            }
            if (!Mouvement2::avance(0.06f)) {
                arreterSurErreur("Echec recentrage retour");
                return false;
            }
            mesures = lireCapteursSuiveurLigne();
        }
    }

    set_DELrgb_color(0,255,0); // vert

    nbLectures = 0;
    Mouvement2::desactiverPID();
    reinitialiserSuiveurLigne();
    debutAttente = millis();

    while (nbLectures < 1) {
        if (millis() - debutAttente >= TIMEOUT_ATTENTE_REPERE_MS) {
            arreterSurErreur("Timeout attente ruban bleu au depot");
            return false;
        }
        if (mesureSonar() && !arretObstacle()) return false;
        if (!suivreLigne()) {
            arreterSurErreur("Echec suivi de ligne au depot");
            return false;
        }
        if (mesurerCouleur() == BLEU) ++nbLectures;
    }

    Mouvement2::arretMouvement();
    envoyerTexteBluetooth("Arrive a destination");
    Serial.println("Arrive a destination");
    return true;
}

int getRangee(const String& p_position){
    int coordonnees[3];
    return lireCoordonnees(p_position, coordonnees) ? coordonnees[0] : -1;
}

int getBaie(const String& p_position){
    int coordonnees[3];
    return lireCoordonnees(p_position, coordonnees) ? coordonnees[1] : -1;
}

int getNiveau(const String& p_position){
    int coordonnees[3];
    return lireCoordonnees(p_position, coordonnees) ? coordonnees[2] : -1;
}
