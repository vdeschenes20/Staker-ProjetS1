// librairies
#include <math.h>
#include <Wire.h>
#include <Adafruit_TCS34725.h>
#include "capteurCouleur.h"

// ---------------------------------------------------------------
// CAPTEUR
// ---------------------------------------------------------------
Adafruit_TCS34725 capteur = Adafruit_TCS34725(
    TCS34725_INTEGRATIONTIME_50MS,
    TCS34725_GAIN_4X
);

bool capteurInitialise = false;

bool initialiserCapteurCouleur() {
    capteurInitialise = capteur.begin();
    return capteurInitialise;
}

//---------------------------------------------------------------
// Lecture brute du capteur
//lit le capteur et retourne les valeurs brutes RGB
//---------------------------------------------------------------
Couleur lireCapteur() {
    Couleur c;

    uint16_t rouge, vert, bleu, clair;  // "clair" pas utilisé pour l'instant,
                                        // mais utile pour la luminosité si besoin
    capteur.getRawData(&rouge, &vert, &bleu, &clair);

    c.R = rouge;
    c.G = vert;
    c.B = bleu;

    return c;
}



// ---------------------------------------------------------------
// TABLEAU DES SEUILS 
// ---------------------------------------------------------------
struct Seuil {
    CouleurId id;
    float minR, maxR;
    float minG, maxG;
    float minB, maxB;
};



static Seuil seuils[NB_COULEURS] = {  // NB_couleurs est le nombre de couleurs à reconnaître
    /*{BLEU, 354.60f, 434.50f, 579.60f, 709.50f, 605.70f, 740.30f},
    {ROUGE, 519.30f, 636.90f, 406.80f, 498.3f, 492.3f, 603.9f}
*/
    {BLEU, 412.50f, 619.60f, 691.50f, 1039.50f, 736.20f, 1106.90f},
    {ROUGE, 703.80, 862.40, 520.20, 636.90, 653.40, 801.90}
};





// ---------------------------------------------------------------
// IDENTIFICATION DE LA COULEUR
// Compare d'abord aux plages brutes calibrées, puis aux proportions
// RGB normalisées (insensible aux variations de lumière / batterie).
// ---------------------------------------------------------------
CouleurId identifierCouleur(Couleur m) {
    const float somme = m.R + m.G + m.B;
    if (somme < 300.0f) {
        return AUCUN;
    }

    const float r = m.R / somme;
    const float g = m.G / somme;
    const float b = m.B / somme;

    for (int i = 0; i < NB_COULEURS; i++) {
        if (m.R >= seuils[i].minR && m.R <= seuils[i].maxR &&
            m.G >= seuils[i].minG && m.G <= seuils[i].maxG &&
            m.B >= seuils[i].minB && m.B <= seuils[i].maxB) {
            return seuils[i].id;
        }

        const float cR = 0.5f * (seuils[i].minR + seuils[i].maxR);
        const float cG = 0.5f * (seuils[i].minG + seuils[i].maxG);
        const float cB = 0.5f * (seuils[i].minB + seuils[i].maxB);
        const float cSomme = cR + cG + cB;
        if (cSomme <= 0.0f) continue;

        if (somme >= 0.40f * cSomme && somme <= 2.00f * cSomme) {
            const float rRef = cR / cSomme;
            const float gRef = cG / cSomme;
            const float bRef = cB / cSomme;
            constexpr float TOL_RATIO = 0.045f;
            if (fabsf(r - rRef) <= TOL_RATIO &&
                fabsf(g - gRef) <= TOL_RATIO &&
                fabsf(b - bRef) <= TOL_RATIO) {
                return seuils[i].id;
            }
        }
    }
    return AUCUN;
}

// ---------------------------------------------------------------
// Mode de décision 
// Lit le capteur plusieurs fois et prend la décision par vote
//***fonction à appeler pour avoir la couleur identifiée par le capteur***
// ---------------------------------------------------------------

// Vote sur un tableau de lectures déjà prises
static CouleurId voter(const CouleurId lectures[]) {
    for (int i = 0; i < NB_LECTURES; i++) {
        int votes = 0;
        for (int j = 0; j < NB_LECTURES; j++) {
            if (lectures[j] == lectures[i]) votes++;
        }
        if (votes >= SEUIL_VOTES && lectures[i] != AUCUN) {
            Serial.println("Couleur reconnue : " + nomCouleur(lectures[i]));
            return lectures[i];
        }
    }
    
    return AUCUN;
}

// Lecture non bloquante des registres RGB (le TCS34725 intègre en continu
// toutes les 50.4 ms en arrière-plan une fois initialisé).
static Couleur lireCapteurRapide() {
    Couleur c = {0.0f, 0.0f, 0.0f};
    if (!capteurInitialise) return c;
    (void)capteur.read16(TCS34725_CDATAL);
    c.R = capteur.read16(TCS34725_RDATAL);
    c.G = capteur.read16(TCS34725_GDATAL);
    c.B = capteur.read16(TCS34725_BDATAL);
    return c;
}

static CouleurId lecturesCouleur[NB_LECTURES];
static int indexCouleur = 0;   // où écrire la prochaine mesure
static int nbLecturesCouleur = 0; // combien de mesures valides au départ
static unsigned long derniereLectureCouleurMs = 0UL;
static CouleurId derniereDecisionCouleur = AUCUN;
static bool dejaLuCouleur = false;

void reinitialiserCouleur() {
    for (int i = 0; i < NB_LECTURES; i++) {
        lecturesCouleur[i] = AUCUN;
    }
    indexCouleur = 0;
    nbLecturesCouleur = 0;
    derniereLectureCouleurMs = 0UL;
    derniereDecisionCouleur = AUCUN;
    dejaLuCouleur = false;
}

// Prend UNE mesure toutes les ~55 ms (sans bloquer le suivi de ligne avec delay)
// et la met dans un buffer circulaire.
// Retourne la couleur qui a au moins SEUIL_VOTES votes sur les
// NB_LECTURES dernières mesures, sinon AUCUN.
CouleurId mesurerCouleur() {
    const unsigned long maintenant = millis();
    if (dejaLuCouleur && (maintenant - derniereLectureCouleurMs < 55UL)) {
        return derniereDecisionCouleur;
    }
    dejaLuCouleur = true;
    derniereLectureCouleurMs = maintenant;

    lecturesCouleur[indexCouleur] = identifierCouleur(lireCapteurRapide());
    indexCouleur = (indexCouleur + 1) % NB_LECTURES;

    if (nbLecturesCouleur < NB_LECTURES) nbLecturesCouleur++;
    if (nbLecturesCouleur < NB_LECTURES) {
        derniereDecisionCouleur = AUCUN;
        return AUCUN;   // buffer pas encore plein
    }

    derniereDecisionCouleur = voter(lecturesCouleur);
    return derniereDecisionCouleur;
}




// ---------------------------------------------------------------
// CALIBRATION DE LA COULEUR
// À utiliser pour calibrer seulement, pas dans le programme final.
// ---------------------------------------------------------------
void calibrerCouleur(const char* nom, int index, int duree_ms) {
    float minR = 1e9, minG = 1e9, minB = 1e9;
    float maxR = 0,   maxG = 0,   maxB = 0;
    float sommeR = 0, sommeG = 0, sommeB = 0;

    int n = duree_ms / 50;           

    for (int i = 0; i < n; i++) {
        Couleur c = lireCapteur();

        if (c.R < minR) minR = c.R;
        if (c.G < minG) minG = c.G;
        if (c.B < minB) minB = c.B;
        if (c.R > maxR) maxR = c.R;
        if (c.G > maxG) maxG = c.G;
        if (c.B > maxB) maxB = c.B;

        sommeR += c.R;
        sommeG += c.G;
        sommeB += c.B;
        delay(50);
    }

    if (n == 0) return;

    // Écriture automatique dans le tableau de seuils avec une marge de sécurité
    seuils[index].minR = minR * (1.0f - MARGE);
    seuils[index].maxR = maxR * (1.0f + MARGE);
    seuils[index].minG = minG * (1.0f - MARGE);
    seuils[index].maxG = maxG * (1.0f + MARGE);
    seuils[index].minB = minB * (1.0f - MARGE);
    seuils[index].maxB = maxB * (1.0f + MARGE);

    // Affichage dans le moniteur série pour vérif
    Serial.print(nom);
    Serial.print(" | R: "); Serial.print(minR); Serial.print(" a "); Serial.print(maxR);
    Serial.print(" (moy "); Serial.print(sommeR / n); Serial.print(")");
    Serial.print(" | G: "); Serial.print(minG); Serial.print(" a "); Serial.print(maxG);
    Serial.print(" (moy "); Serial.print(sommeG / n); Serial.print(")");
    Serial.print(" | B: "); Serial.print(minB); Serial.print(" a "); Serial.print(maxB);
    Serial.print(" (moy "); Serial.print(sommeB / n); Serial.println(")");
}



// ---------------------------------------------------------------
// MODE CALIBRATION
//fonction a appeler dans setup() pour calibrer toutes les couleurs
// ---------------------------------------------------------------
void modeCalibration() {
 
    const char* noms[NB_COULEURS] = { "BLEU", "ROUGE" };

    for (int i = 0; i < NB_COULEURS; i++) {
        Serial.print("Place le capteur sur : ");
        Serial.print(noms[i]);
        Serial.println(" puis envoie une lettre");

        while (!Serial.available()) {}              // attend que tu envoies un caractère
        while (Serial.available()) Serial.read();   // vide ce que tu as envoyé

        calibrerCouleur(noms[i], i, 3000);          // lit pendant 3 secondes (peux changer la durée si besoin)
    }
      // Affiche le tableau final (utile pour copier-coller dans le code)
    Serial.println("--- Tableau de seuils ---");
    for (int i = 0; i < NB_COULEURS; i++) {
        Serial.print("{"); Serial.print(noms[i]); Serial.print(", ");
        Serial.print(seuils[i].minR); Serial.print(", "); Serial.print(seuils[i].maxR); Serial.print(", ");
        Serial.print(seuils[i].minG); Serial.print(", "); Serial.print(seuils[i].maxG); Serial.print(", ");
        Serial.print(seuils[i].minB); Serial.print(", "); Serial.print(seuils[i].maxB);
        Serial.println("},");
    }
    Serial.println("Calibration terminee.");
}



// ---------------------------------------------------------------
// DÉBOGAGE
// Change l'identifiant de couleur en texte pour l'affichage
// ---------------------------------------------------------------
String nomCouleur(CouleurId id) {
    switch (id) {
        case BLEU:   return "BLEU";
        case ROUGE: return "ROUGE";
        default:     return "Aucune";
    }
}