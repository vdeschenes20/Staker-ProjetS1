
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


float distance_mur_ligne = 15.0f;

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
    delaiDetection = 6000UL;
    disableMoteur();
    Mouvement2::tourne(180.0f, 50.0f);
    reinitialiserSuiveurLigne();
    allerACoord(position);
    laisserObjet(position);
    retour(position);
    finirMouvementPince();
    return true;
}


bool allerChercher(const String& numero, const String& type, const String& position,
                   const String& etat) {
    delaiDetection = 6000UL;
    disableMoteur();
    Mouvement2::tourne(180.0f, 50.0f);
    reinitialiserSuiveurLigne();
    allerACoord(position);
    prendreObjet(position);
    retour(position);
    
    // Attendre la fin de la descente si elle n'est pas déjà terminée pendant le retour
    finirMouvementPince();

    // Déposer l'objet (la pince est maintenant au niveau 1 = niveau de dépôt)
    envoyerTexteBluetooth("Deposer l'objet");
    Serial.println("Deposer l'objet");

    // Ouverture progressive de la pince
    envoyerTexteBluetooth("Ouverture de la pince");
    Serial.println("Ouverture de la pince");
    ouvrirPinceDoucement();

    // Laisser l'objet se stabiliser
    delay(1500);
    return true;
}


void laisserObjet(const String& position){
    int niveau = getNiveau(position);


    envoyerTexteBluetooth("Alignement correct, monter la pince");
    Serial.println("Alignement correct, monter la pince");


    // Lever la pince
    faireMouvement(true, HAUTEURS[niveau-1] + GAP_CANNETTE_ETAGERE);


    envoyerTexteBluetooth("Hauteur de la pince correcte, s'avancer");
    Serial.println("Hauteur de la pince correcte, s'avancer");
    
    // Avancer avec sonar (filtre les timeouts 0 et espace les pings de 35 ms)
    float distSonar = 999.0f;
    unsigned long dernierPingMs = 0UL;
    while (distSonar > DISTANCE_CRITIQUE_MUR_SONAR) {
        Mouvement2::avance(0.02f);
        if (millis() - dernierPingMs >= 35UL) {
            dernierPingMs = millis();
            float d = sonar.getRange();
            if (d > 2.0f) {
                distSonar = d;
            }
        }
    }

    const float distanceAvanceeCm = Mouvement2::mesures().x * 100.0f;
    envoyerTexteBluetooth("Distance atteinte");
    Serial.println("Distance atteinte");
    Mouvement2::arretMouvement();

    // Déposer l'objet doucement sur l'étagère
    envoyerTexteBluetooth("Deposer l'objet");
    Serial.println("Deposer l'objet");
    faireMouvement(false, GAP_CANNETTE_ETAGERE);

    // Ouverture progressive de la pince
    envoyerTexteBluetooth("Ouverture de la pince");
    Serial.println("Ouverture de la pince");
    ouvrirPinceDoucement();

    // Laisser l'objet se stabiliser
    delay(1500);
    
    // Reculer exactement de la distance avancée (aux encodeurs : insensible à la canette devant le sonar)
    envoyerTexteBluetooth("Recul");
    Serial.println("Recul");
    AX_BuzzerON();
    if (distanceAvanceeCm > 0.5f) {
        Mouvement2::avanceDistance(-distanceAvanceeCm, 0.05f);
    }
    Mouvement2::arretMouvement();
    AX_BuzzerOFF();


    // Fermeture de la pince
    pince.write(angleFerme);
    envoyerTexteBluetooth("Fermeture de la pince");
    Serial.println("Fermeture de la pince");

    // Lancer la descente de la pince en parallèle du retour au dépôt
    demarrerMouvement(false, HAUTEURS[niveau - 1]);
}


void prendreObjet(const String& position){
    int niveau = getNiveau(position);


    Serial.println("J'essaie de bouger la pince");
    envoyerTexteBluetooth("Alignement correct, monter la pince");
    Serial.println("Alignement correct, monter la pince");


    // Lever la pince
    faireMouvement(true, HAUTEURS[niveau-1]);


    envoyerTexteBluetooth("Hauteur de la pince correcte, ouverture de la pince");
    Serial.println("Hauteur de la pince correcte, ouverture de la pince");


    // Ouverture de la pince
    pince.write(angleOuvert);
    
    // Avancer avec sonar (filtre les timeouts 0 et espace les pings de 35 ms)
    float distSonar = 999.0f;
    unsigned long dernierPingMs = 0UL;
    while (distSonar > DISTANCE_CRITIQUE_MUR_SONAR) {
        Mouvement2::avance(0.02f);
        if (millis() - dernierPingMs >= 35UL) {
            dernierPingMs = millis();
            float d = sonar.getRange();
            if (d > 2.0f) {
                distSonar = d;
            }
        }
    }

    const float distanceAvanceeCm = Mouvement2::mesures().x * 100.0f;
    envoyerTexteBluetooth("Distance atteinte");
    Serial.println("Distance atteinte");
    Mouvement2::arretMouvement();


    // Fermeture de la pince
    envoyerTexteBluetooth("Fermeture de la pince");
    Serial.println("Fermeture de la pince");
    pince.write(angleFerme);


    // Surélever l'objet un petit peu
    faireMouvement(true, GAP_CANNETTE_ETAGERE);
    envoyerTexteBluetooth("Objet acquis");
    Serial.println("Objet acquis");
    
    // Reculer exactement de la distance avancée (aux encodeurs)
    envoyerTexteBluetooth("Recul");
    Serial.println("Recul");
    set_DELrgb_color(255, 255, 0);
    AX_BuzzerON();
    if (distanceAvanceeCm > 0.5f) {
        Mouvement2::avanceDistance(-distanceAvanceeCm, 0.05f);
    }
    AX_BuzzerOFF();
    Mouvement2::arretMouvement();

    // Lancer la descente vers le niveau 1 (HAUTEURS[0]) en parallèle du retour au dépôt
    const float descenteVersNiveau1 = (HAUTEURS[niveau - 1] - HAUTEURS[0]) + GAP_CANNETTE_ETAGERE;
    demarrerMouvement(false, descenteVersNiveau1);
    envoyerTexteBluetooth("Descente de la pince vers le niveau 1");
    Serial.println("Descente de la pince vers le niveau 1");
}


void arretObstacle(){
    bool okBluetooth = false;
    bool okBouton = false;


    envoyerTexteBluetooth("Obstacle !");
    Serial.println("Obstacle !");
    set_DELrgb_color(255, 0, 0);    // rouge


    Mouvement2::arreturgence(7);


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
}


void allerACoord(const String& position){


    // Savoir où aller
    int rangee = getRangee(position);
    int baie = getBaie(position);


    Serial.println(rangee, baie);


    // Savoir la position actuelle
    int nbLectures = 0;
    int total = 0;
   
    envoyerTexteBluetooth("En route");
    Serial.println("En route");
    set_DELrgb_color(0,255,0); // vert suit ligne


    unsigned long temps_derniere_detection = 0UL;
    bool aDejaDetecte = false;

    // Se rendre jusqu'à jonction
    // Ne pas virer au même endroit en fonction de la rangée
    if(rangee == 1) {
        while(nbLectures < 1){
            if (mesureSonar()) arretObstacle();


            suivreLigne();


            bool estBleu = mesurerCouleur() == BLEU;


            if (estBleu) {
                set_DELrgb_color(0, 0, 255);    //bleu
                }

            if(estBleu && (!aDejaDetecte || millis() - temps_derniere_detection > delaiDetection)){
                nbLectures++;
                AX_BuzzerON();
                delay(50);
                AX_BuzzerOFF();
                temps_derniere_detection = millis();
                aDejaDetecte = true;
            }
        }
    }
    else {


        while(nbLectures < 2){
            if (mesureSonar()) arretObstacle();


            suivreLigne();


            bool estBleu = mesurerCouleur() == BLEU;
           
            if (estBleu) {
                set_DELrgb_color(0, 0, 255);    //bleu
                }

            if(estBleu && (!aDejaDetecte || millis() - temps_derniere_detection > delaiDetection)){
                nbLectures++;
                AX_BuzzerON();
                delay(50);
                AX_BuzzerOFF();
                temps_derniere_detection = millis();
                aDejaDetecte = true;
            }
        }
    }


    bool accepterDetection = false;


   
    // Jonctions
    if (rangee <= 3) {
    // Arrêt du suiveur de ligne
   
        set_DELrgb_color(0, 0, 255);    // bleu
        Mouvement2::arreturgence(3.0f);
        envoyerTexteBluetooth("Arret du suiveur de ligne");
        Serial.println("Arret du suiveur de ligne");


        envoyerTexteBluetooth("Virage a gauche");
        Serial.println("Virage a gauche");


        Mouvement2::tourne(60.0f, 30.0f);
        MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
        while(mesures.centre <= 146) {
            Mouvement2::avance(0.06f);
            mesures = lireCapteursSuiveurLigne();
        }
    }


    set_DELrgb_color(0,255,0); // vert
   
    // Se rendre à la baie
    nbLectures = 0;
    Mouvement2::desactiverPID();
    reinitialiserSuiveurLigne();


    accepterDetection = true;


    while(nbLectures < baie){
        if (mesureSonar()) arretObstacle();


        suivreLigne();


        bool estBleu = mesurerCouleur() == BLEU;


        if(estBleu && millis() - temps_derniere_detection > delaiDetection && accepterDetection){
            if(nbLectures==0) delaiDetection= 2000UL;
            nbLectures++;
            AX_BuzzerON();
            delay(50);
            AX_BuzzerOFF();
            temps_derniere_detection = millis();
        }
    }


    set_DELrgb_color(255,255,0); // jaune


    // Arrêt du suiveur de ligne
    Mouvement2::arreturgence(3.0f);
    envoyerTexteBluetooth("Arret du suiveur de ligne : Arrive a destination");
    Serial.println("Arret du suiveur de ligne : Arrive a destination");


    // Rotation face à baie
    if(rangee % 2 == 0){
        Mouvement2::tourne(90, 50);
    }
    else if(rangee % 2 == 1){
        Mouvement2::tourne(-90, 50);
    }


    distance_mur_ligne = sonar.getRange();
   
    envoyerTexteBluetooth("Rotation effectuee, s'avancer");
    Serial.println("Rotation effectuee, s'avancer");


    // ScannerMur();
}


void retour(const String& position){


    // Savoir où aller
    int rangee = getRangee(position);


    // Savoir la position actuelle
    int nbLectures = 0;
   
    // Rotation pour longer la ligne
    if(rangee % 2 == 0){
        Mouvement2::tourne(90, 50);
    }
    else if(rangee % 2 == 1){
        Mouvement2::tourne(-90, 50);
    }


    envoyerTexteBluetooth("En route");
    Serial.println("En route");
    set_DELrgb_color(0,255,0); // vert

    // Se rendre jusqu'à jonction (la pince continue de descendre en parallèle)
    while (nbLectures < 1){
        majMouvementPince();
        if(mesureSonar()) arretObstacle();
        suivreLigne();
        if (mesurerCouleur() == ROUGE) {
            nbLectures++;
            AX_BuzzerON();
            delay(50);
            AX_BuzzerOFF();
        }
    }


    // Jonctions
    if (rangee <= 3) {
    // Arrêt du suiveur de ligne
        set_DELrgb_color(255,0,255); // rose
        Mouvement2::arreturgence(3.0f);
        envoyerTexteBluetooth("Arret du suiveur de ligne");
        Serial.println("Arret du suiveur de ligne");


        envoyerTexteBluetooth("Virage a droite");
        Serial.println("Virage a droite");


        delay(50);
        Mouvement2::tourne(-65.0f, 25.0f);
        MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
        while(mesures.centre <= 146) {
            majMouvementPince();
            Mouvement2::avance(0.06f);
            mesures = lireCapteursSuiveurLigne();
        }
    }


    set_DELrgb_color(0,255,0); //vert


    /*
    // Jonction
    if (rangee <= 1) {
        envoyerTexteBluetooth("Virage a gauche");
        Serial.println("Virage a gauche");
        // TOURNER A GAUCHE *
    }
    else if (rangee >= 2) {
        envoyerTexteBluetooth("Virage a droite");
        Serial.println("Virage a droite");
        // TOURNER A DROITE *
    }*/


    // Se rendre au dépôt
    nbLectures = 0;
    Mouvement2::desactiverPID();
    reinitialiserSuiveurLigne();


    while(nbLectures < 1){
        majMouvementPince();
        if (mesureSonar()) arretObstacle();
        suivreLigne();
        if(mesurerCouleur() == BLEU) nbLectures++;
    }


    Mouvement2::arretMouvement();


    envoyerTexteBluetooth("Arrive a destination");
    Serial.println("Arrive a destination");
}


int getRangee(const String& p_position){
    return (int)p_position[0] - 48;
}


int getBaie(const String& p_position){
    return (int)p_position[2] - 48;
}


int getNiveau(const String& p_position){
    return (int)p_position[4] - 48;
}


