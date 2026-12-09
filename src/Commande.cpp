//**************************************
// Projet: staker-S1
// Fichiers: DataBase.cpp
// Equipe: P13
// Auteurs: 
// Description: Breve description du script
// Date: 24/09/2026
//***************************************

#include "Commande.h"


// Découpe CMD|id|action|arg... en conservant les champs vides.
bool decoderCommande(const String& ligne, Commande& commande) {
    String champs[7];
    Serial.println(ligne);
    uint8_t nombre = 0;
    unsigned int debut = 0;
    for (unsigned int i = 0; i <= ligne.length(); ++i) {
        if (i != ligne.length() && ligne[i] != '|') continue;
        if (nombre == 7) return false;
        champs[nombre++] = ligne.substring(debut, i);
        debut = i + 1;
    }
    if (nombre < 3 || !champs[1].length() || !champs[2].length()) return false;

    // DÉBUT TOLÉRANCE BLUETOOTH : lettres manquantes dans CMD et l'action.
    // Le bloc entier peut être retiré pour retrouver le décodage strict.
    const char* action = nullptr;
    if (nombre == 3) action = "SYNC";
    if (nombre == 5) action = "CHERCHER";

    if (action && (champs[0] != "CMD" || champs[2] != action)) {
        bool idNumerique = true;
        for (unsigned int i = 0; i < champs[1].length(); ++i) {
            if (champs[1][i] < '0' || champs[1][i] > '9') {
                idNumerique = false;
                break;
            }
        }

        // Chaque caractère reçu doit figurer dans le mot attendu, dans le même ordre.
        const auto lettresDansOrdre = [](const String& recu, const char* attendu) {
            unsigned int i = 0;
            for (; *attendu && i < recu.length(); ++attendu) {
                if (recu[i] == *attendu) ++i;
            }
            return i == recu.length();
        };

        const size_t lettresRecues = champs[0].length() + champs[2].length();
        const size_t lettresAttendues = 3 + strlen(action);
        if (idNumerique && lettresRecues * 4 >= lettresAttendues * 3 &&
            lettresDansOrdre(champs[0], "CMD") && lettresDansOrdre(champs[2], action)) {
            champs[0] = "CMD";
            champs[2] = action;
        }
    }
    // FIN TOLÉRANCE BLUETOOTH.

    if (champs[0] != "CMD") return false;
    commande.id = champs[1];
    commande.action = champs[2];
    commande.nombreArgs = nombre - 3;
    for (uint8_t i = 0; i < commande.nombreArgs; ++i) commande.args[i] = champs[i + 3];
    return true;
}
