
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
#include "LED_Flash.h"
#include "DetecteurSuiveurLigne.h"
#include "SDdriver.h"
#include "Sonar.h"
#include "SRF04Sonar.h"
#include "LibRobus.h"
#include "Mouvement.h"
#include "Mouvement2.h"
#include "Pince_servo.h"


float MurMinDist = 99999;
float PositionMin = 0;
float AngleParcouru = 0;
bool okBluetooth = true;
bool okBouton = true;

float distance_mur_ligne = 15.0f;
unsigned long delaiDetection = 6000UL;

// Recule de distanceCm aux encodeurs avec bip + clignotant jaune style chariot élévateur
// (1250 Hz, rythme 450 ms ON / 450 ms OFF).
static void reculerAvecAlarme(float distanceCm, float vitesse) {
    if (distanceCm <= 0.5f) return;
    const float cibleM = distanceCm / 100.0f;
    Mouvement2::desactiverPID();
    // Premier appel pour réinitialiser local.x à 0 avant de tester la condition du while
    Mouvement2::avance(-vitesse);

    unsigned long dernierBipMs = 0UL;
    bool premierBip = true;
    const unsigned long debut = millis();

    while (fabsf(Mouvement2::mesures().x) < cibleM && (millis() - debut < 10000UL)) {
        DELupdate();
        Mouvement2::avance(-vitesse);
        const unsigned long maintenant = millis();
        if (premierBip || (maintenant - dernierBipMs >= 900UL)) {
            AX_BuzzerON(1250, 450);
            set_DELrgb_color(255, 255, 0); // jaune allumé pendant le bip
            dernierBipMs = maintenant;
            premierBip = false;
        } else if (maintenant - dernierBipMs >= 450UL) {
            set_DELrgb_color(0, 0, 0);     // éteint entre deux bips
        }
        delay(5);
    }
    Mouvement2::arretMouvement();
    AX_BuzzerOFF();
    set_DELrgb_color(255, 255, 0);
}

// La base valide la case avant l'appel. Position : colonne,rang,hauteur.
// Numéro : texte, par exemple "001". "---" signifie aucun numéro.
// État : "1" = placé.
// En mode réel, retourner true après confirmation physique, false si échec.
// Le CSV est modifié seulement après true.
// Pour un trajet long, prévoir une machine à états pour continuer à lire
// la manette et l'arrêt. Ces fonctions synchrones servent au test.
void ScannerMur() {

    // Tourne vers la droite
    Mouvement2::tourne(30,20);
  
    // Prise des mesures de la distance 
    for (int i = 0; i < 100; i++) {
  
        float distance = sonar.getRange();
        Serial.print("Distance: ");
        Serial.println(distance);
        if (distance < MurMinDist) {
            MurMinDist = distance;
            PositionMin = i;
        }

        if ((distance > MurMinDist+1.5) && (distance < 40)) {
            Serial.println("Distance trop grande, on arrête le scan");
            break;
        }

        Mouvement2::tourne(-2,15);
        AngleParcouru = i+1.5; 
    }   

    // Retourne à la position minimale
    Mouvement2::tourne(AngleParcouru-PositionMin, 10);
}

bool allerPlacer(const String& numero, const String& type, const String& position,
                 const String& etat) {
    delaiDetection = 6000UL;
    disableMoteur();
    majMouvementPince();
    majMouvementPince();
    while(mesurerCouleur()!=BLEU){
        Mouvement2::avance(0.05f);
    }
    Mouvement2::arretMouvement();
    pince.write(angleFerme);
    Mouvement2::avanceDistance(-20, 0.1f);
    Mouvement2::tourne(180.0f, 50.0f);
    reinitialiserCouleur();
    reinitialiserSuiveurLigne();

    // Lancer la montée de la pince en parallèle du trajet aller (avec le gap au-dessus de l'étagère)
    const int niveau = getNiveau(position);
    demarrerMouvement(true, HAUTEURS[niveau - 1] + GAP_CANNETTE_ETAGERE);

    allerACoord(position);
    laisserObjet(position);
    retour(position);
    finirMouvementPince();
    pince.write(angleOuvert);
    return true;
}


bool allerChercher(const String& numero, const String& type, const String& position,
                   const String& etat) {
    delaiDetection = 6000UL;
    disableMoteur();
    Mouvement2::avanceDistance(-20, 0.1f);
    Mouvement2::tourne(180.0f, 50.0f);
    reinitialiserSuiveurLigne();

    // Lancer la montée de la pince en parallèle du trajet aller (pour le niveau 2)
    const int niveau = getNiveau(position);
    if (niveau > 1) {
        demarrerMouvement(true, HAUTEURS[niveau - 1]);
    }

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


    // Finir la montée de la pince si elle n'est pas déjà terminée pendant le trajet aller
    finirMouvementPince();

    envoyerTexteBluetooth("Hauteur de la pince correcte, s'avancer");
    Serial.println("Hauteur de la pince correcte, s'avancer");
    
    // Avancer avec sonar (filtre les timeouts 0 et espace les pings de 35 ms)
    float distSonar = 999.0f;
    unsigned long dernierPingMs = 0UL;
    while (distSonar > DISTANCE_CRITIQUE_MUR_SONAR) {
        DELupdate();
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
    reculerAvecAlarme(distanceAvanceeCm, 0.05f);


    // Fermeture de la pince
    pince.write(angleFerme);
    envoyerTexteBluetooth("Fermeture de la pince");
    Serial.println("Fermeture de la pince");

    // Lancer la descente de la pince en parallèle du retour au dépôt (une seule fois !)
    demarrerMouvement(false, HAUTEURS[niveau - 1]);
}


void prendreObjet(const String& position){
    int niveau = getNiveau(position);


    Serial.println("J'essaie de bouger la pince");
    envoyerTexteBluetooth("Alignement correct, monter la pince");
    Serial.println("Alignement correct, monter la pince");


    // Finir la montée de la pince si elle n'est pas déjà terminée pendant le trajet aller
    finirMouvementPince();



    envoyerTexteBluetooth("Hauteur de la pince correcte, ouverture de la pince");
    Serial.println("Hauteur de la pince correcte, ouverture de la pince");


    // Ouverture de la pince
    pince.write(angleOuvert);
    
    // Avancer avec sonar (filtre les timeouts 0 et espace les pings de 35 ms)
    float distSonar = 999.0f;
    unsigned long dernierPingMs = 0UL;
    while (distSonar > DISTANCE_CRITIQUE_MUR_SONAR) {
        DELupdate();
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
    reculerAvecAlarme(distanceAvanceeCm, 0.05f);

    // Lancer la descente vers le niveau 1 (HAUTEURS[0]) en parallèle du retour au dépôt
    const float descenteVersNiveau1 = (HAUTEURS[niveau - 1] - HAUTEURS[0]) + GAP_CANNETTE_ETAGERE;
    demarrerMouvement(false, descenteVersNiveau1);
    envoyerTexteBluetooth("Descente de la pince vers le niveau 1");
    Serial.println("Descente de la pince vers le niveau 1");
}


void arretObstacle(){
    envoyerTexteBluetooth("Obstacle !");
    Serial.println("Obstacle !");
    set_DELrgb_color(255, 0, 0);    // rouge
    Mouvement2::arreturgence(7);
    bool okBouton = false ;
    bool okBluetooth = false ;
    
    while(mesureSonar() || !okBouton || !okBluetooth){
        arret();
    };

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
    reinitialiserCouleur();
    definirVitesseSuiveurLigne(0.20f); // Plus rapide hors des rangées

    // Se rendre jusqu'à jonction
    // Ne pas virer au même endroit en fonction de la rangée
    if(rangee == 1) {
        while(nbLectures < 1){
            DELupdate();
            majMouvementPince();
            if (mesureSonar() || !okBouton || !okBluetooth) arretObstacle();


            suivreLigne();


            bool estBleu = mesurerCouleur() == BLEU;


            if (estBleu) {
                set_DELrgb_color(0, 0, 255);    //bleu
                }

            if(estBleu &&  millis() - temps_derniere_detection > delaiDetection){
                nbLectures++;
                AX_BuzzerON();
                delay(50);
                AX_BuzzerOFF();
                temps_derniere_detection = millis();
            }
        }
    }
    else {


        while(nbLectures < 2){
            DELupdate();
            majMouvementPince();
            if (mesureSonar() || !okBouton || !okBluetooth) arretObstacle();


            suivreLigne();


            bool estBleu = mesurerCouleur() == BLEU;
           
            if (estBleu) {
                set_DELrgb_color(0, 0, 255);    //bleu
                }

            if(estBleu &&  millis() - temps_derniere_detection > delaiDetection){
                nbLectures++;
                AX_BuzzerON();
                delay(50);
                AX_BuzzerOFF();
                temps_derniere_detection = millis();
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


        // 1. Tourner de +60° à gauche (pointe en diagonale vers la ligne de l'allée)
        Mouvement2::tourne(60.0f, 30.0f);

        // 2. Avancer au moins 650 ms (rampe d'accélération + espace blanc), puis jusqu'à toucher l'allée
        Mouvement2::desactiverPID();
        unsigned long debutRechercheBleu = millis();
        MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
        while ((millis() - debutRechercheBleu < 650UL || mesures.centre < 250) &&
               (millis() - debutRechercheBleu < 3000UL)) {
            DELupdate();
            majMouvementPince();
            Mouvement2::avance(0.06f);
            mesures = lireCapteursSuiveurLigne();
        }
        Mouvement2::arretMouvement();

        // 3. Finir les +30° restants (+60° + +30° = +90°) une fois sur la ligne de l'allée
        // Mouvement2::tourne(30.0f, 30.0f);

        // 4. Si le capteur centre n'est pas encore franchement sur la ligne, avancer un peu jusqu'à la capter
        Mouvement2::desactiverPID();
        unsigned long debutRattrapage = millis();
        mesures = lireCapteursSuiveurLigne();
        while (mesures.centre < 250 && (millis() - debutRattrapage < 1000UL)) {
            DELupdate();
            majMouvementPince();
            Mouvement2::avance(0.06f);
            mesures = lireCapteursSuiveurLigne();
        }
        Mouvement2::arretMouvement();
    }


    set_DELrgb_color(0,255,0); // vert
   
    // Se rendre à la baie (dans la rangée : vitesse précise 0.12 m/s)
    nbLectures = 0;
    Mouvement2::desactiverPID();
    reinitialiserSuiveurLigne();
    definirVitesseSuiveurLigne(0.12f);
    reinitialiserCouleur();


    accepterDetection = true;


    while(nbLectures < baie){
        DELupdate();
        majMouvementPince();
        if (mesureSonar() || !okBouton || !okBluetooth) arretObstacle();


        suivreLigne();


        bool estBleu = mesurerCouleur() == BLEU;


        if(estBleu && millis() - temps_derniere_detection > delaiDetection && accepterDetection){
            if(nbLectures==0) delaiDetection = 2000UL;
            nbLectures++;
            AX_BuzzerON();
            delay(50);
            AX_BuzzerOFF();
            temps_derniere_detection = millis();
        }
    }


    set_DELrgb_color(255,255,0); // jaune

    // Si le robot était en pleine correction sur la marque bleue, laisser jusqu'à 350 ms
    // au suiveur de ligne pour se redresser avant le pivot à 90°
    unsigned long debutAlignement = millis();
    while (!estAligneeLigne() && (millis() - debutAlignement < 350UL)) {
        DELupdate();
        majMouvementPince();
        suivreLigne();
    }

    // Arrêt du suiveur de ligne
    Mouvement2::arreturgence(2.0f);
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

    Mouvement2::desactiverPID();
    reinitialiserSuiveurLigne();
    definirVitesseSuiveurLigne(0.12f); // Dans la rangée : vitesse précise 0.12 m/s
    reinitialiserCouleur();


    envoyerTexteBluetooth("En route");
    Serial.println("En route");
    set_DELrgb_color(0,255,0); // vert

    // Se rendre jusqu'à jonction (la pince continue de descendre en parallèle)
    while (nbLectures < 1){
        DELupdate();
        majMouvementPince();
        if(mesureSonar() || !okBouton || !okBluetooth) arretObstacle();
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
        // 1. Tourner de -60° à droite (pointe en diagonale vers la ligne horizontale principale)
        Mouvement2::tourne(-60.0f, 30.0f);

        // 2. Avancer au moins 650 ms (rampe d'accélération + espace blanc), puis jusqu'à toucher la ligne principale
        Mouvement2::desactiverPID();
        unsigned long debutRechercheRose = millis();
        MesuresCapteursSuiveurLigne mesures = lireCapteursSuiveurLigne();
        while ((millis() - debutRechercheRose < 650UL || mesures.centre < 250) &&
               (millis() - debutRechercheRose < 3000UL)) {
            DELupdate();
            majMouvementPince();
            Mouvement2::avance(0.06f);
            mesures = lireCapteursSuiveurLigne();
        }
        Mouvement2::arretMouvement();

        // 3. Finir les -30° restants (-60° + -30° = -90°) une fois sur la ligne principale
        // Mouvement2::tourne(-30.0f, 30.0f);

        // 4. Si le capteur centre n'est pas encore franchement sur la ligne, avancer un peu jusqu'à la capter
        Mouvement2::desactiverPID();
        unsigned long debutRattrapageRose = millis();
        mesures = lireCapteursSuiveurLigne();
        while (mesures.centre < 250 && (millis() - debutRattrapageRose < 1000UL)) {
            DELupdate();
            majMouvementPince();
            Mouvement2::avance(0.06f);
            mesures = lireCapteursSuiveurLigne();
        }
        Mouvement2::arretMouvement();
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


    // Se rendre au dépôt (hors des rangées : vitesse rapide 0.20 m/s)
    nbLectures = 0;
    Mouvement2::desactiverPID();
    reinitialiserSuiveurLigne();
    definirVitesseSuiveurLigne(0.20f);


    while(nbLectures < 1){
        DELupdate();
        majMouvementPince();
        if (mesureSonar() || !okBouton || !okBluetooth) arretObstacle();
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


