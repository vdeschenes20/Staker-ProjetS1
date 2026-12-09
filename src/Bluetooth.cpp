#include <Arduino.h>
#include "Bluetooth.h"
#include "Commande.h"
#include "DataBase.h"
#include "ActionsRobot.h"
#include "Mouvement2.h"

#ifndef ROBUS_BLUETOOTH_PORT
#define ROBUS_BLUETOOTH_PORT Serial2
#endif

namespace {
HardwareSerial& portBluetooth = ROBUS_BLUETOOTH_PORT;
constexpr unsigned long DEBIT = 9600;
constexpr unsigned int MAX_LIGNE = 200;
constexpr uint8_t NOMBRE_COPIES = 3;
constexpr unsigned long INTERVALLE_COPIES_MS = 1000;
constexpr unsigned long MARGE_RECEPTION_MS = 650;
constexpr int MAX_ID = 20;
// En-tête TRI, identifiant, numéro de copie, CRC32, séparateurs et octet de fin.
constexpr unsigned int MAX_TRAME = MAX_LIGNE + MAX_ID + 17;
constexpr char FIN_TRAME = '\x03';

struct LotBluetooth {
    String id;
    String copies[NOMBRE_COPIES];
    uint32_t crc = 0;
    unsigned long debut = 0;
    unsigned long duree = 0;
    uint8_t copiesRecues = 0;
};

LotBluetooth lot;
String dernierLotTraite;
String reception;
bool ligneTropLongue = false;
bool arretLogiciel = false;

// Répond avec le même identifiant, même si la commande est refusée.
void accuser(const String& id, const char* erreur = nullptr) {
    portBluetooth.print(F("ACK|"));
    portBluetooth.print(id);
    if (erreur) {
        portBluetooth.print(F("|ERROR|"));
        portBluetooth.println(erreur);
    } else {
        portBluetooth.println(F("|OK"));
    }
}

// Écrit une pièce sur le port série sans gérer son contenu.
void envoyerPiece(const char* genre, const Piece& piece) {
    portBluetooth.print(genre);
    portBluetooth.print('|');
    portBluetooth.print(piece.numero);
    portBluetooth.print('|');
    portBluetooth.print(piece.type);
    portBluetooth.print('|');
    portBluetooth.print(piece.position);
    portBluetooth.print('|');
    portBluetooth.print(piece.etat);
    portBluetooth.print('|');
    portBluetooth.println(piece.nom);
}

// Adaptateurs pour la liste complète et les résultats filtrés.
void envoyerCase(const Piece& piece) { envoyerPiece("PIECE", piece); }
void envoyerResultat(const Piece& piece) { envoyerPiece("MATCH", piece); }

// Termine la liste seulement si la lecture est complète.
const char* envoyerListe(const Commande* recherche = nullptr) {
    portBluetooth.println(recherche ? F("MATCH_BEGIN") : F("INV_BEGIN"));
    const char* erreur = listerInventaire(recherche, recherche ? envoyerResultat : envoyerCase);
    if (erreur) portBluetooth.println(recherche ? F("MATCH_ABORT") : F("INV_ABORT"));
    else portBluetooth.println(recherche ? F("MATCH_END") : F("INV_END"));
    return erreur;
}

// Route la commande. L'inventaire et les écritures restent dans DataBase.
void traiterLigne(const String& ligne) {
    Commande recue;
    if (!decoderCommande(ligne, recue)) {
        portBluetooth.println(F("ERROR|FORMAT_COMMANDE"));
        return;
    }
    commande = recue;

    // La copie locale reste valide si une autre commande est ajoutée plus tard.
    const String& action = recue.action;
    if (action == "SYNC" && recue.nombreArgs == 0) {
        portBluetooth.println(F("INFO|TRANSPORT_TRIPLE"));
        accuser(recue.id);
        portBluetooth.println(F("INFO|MODE_INVENTAIRE_SD"));
        portBluetooth.println(F("INFO|PROTOCOLE_INVENTAIRE_2"));
        portBluetooth.println(arretLogiciel ? F("ETAT|ARRET") : F("ETAT|PRET"));
        const char* erreur = envoyerListe();
        if (erreur) {
            portBluetooth.print(F("ERROR|"));
            portBluetooth.println(erreur);
        }
    } else if ((action == "EMERGENCY_STOP" || action == "RESET_ESTOP") && recue.nombreArgs == 0) {
        // Ce verrou empêche les écritures. Relier l'arrêt matériel dans le futur pilote.
        arretLogiciel = action == "EMERGENCY_STOP";
        if (arretLogiciel) Mouvement2::arreturgence(7);
        accuser(recue.id);
        portBluetooth.println(arretLogiciel ? F("ETAT|ARRET") : F("ETAT|PRET"));
    } else if (action == "CHERCHER") {
        accuser(recue.id, envoyerListe(&recue));
    } else if (arretLogiciel) {
        accuser(recue.id, "ARRET_ACTIF");
    } else {
        Serial.println("gestion");
        const char* erreur = gestionDonnees(recue);
        accuser(recue.id, erreur);
        if (!erreur) {
            erreur = envoyerListe();
            if (erreur) {
                portBluetooth.print(F("ERROR|"));
                portBluetooth.println(erreur);
            }
        }
    }
}

// DÉBUT RÉCEPTION BLUETOOTH EN TROIS COPIES.
uint32_t calculerCrc(const String& texte) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (unsigned int i = 0; i < texte.length(); ++i) {
        crc ^= static_cast<uint8_t>(texte[i]);
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320UL : 0);
        }
    }
    return ~crc;
}

void viderLot() {
    lot.id.remove(0);
    for (String& copie : lot.copies) copie.remove(0);
    lot.copiesRecues = 0;
}

// Garde la copie la plus longue parmi celles ayant le plus de champs.
// Pour chaque champ, prend le fragment le plus long parmi ces copies.
String reconstruireCommande(const String& entete) {
    uint8_t champs[NOMBRE_COPIES] = {};
    uint8_t base = 0;
    for (uint8_t i = 0; i < NOMBRE_COPIES; ++i) {
        const String& copie = lot.copies[i];
        for (unsigned int pos = 0; pos < copie.length(); ++pos) {
            if (copie[pos] == '|') ++champs[i];
        }
        if (champs[i] > champs[base] ||
            (champs[i] == champs[base] && copie.length() > lot.copies[base].length())) {
            base = i;
        }
    }
    if (champs[base] < 2 || champs[base] > 6) return "";

    String resultat = entete;
    unsigned int debut[NOMBRE_COPIES] = {};
    for (uint8_t champ = 0; champ <= champs[base]; ++champ) {
        uint8_t indiceChoisi = base;
        unsigned int debutChoisi = 0;
        unsigned int longueurChoisie = 0;
        for (uint8_t i = 0; i < NOMBRE_COPIES; ++i) {
            if (champs[i] != champs[base]) continue;
            const String& copie = lot.copies[i];
            int separateur = copie.indexOf('|', debut[i]);
            unsigned int fin = separateur < 0 ? copie.length() : separateur;
            unsigned int longueur = fin - debut[i];
            if (longueur > longueurChoisie || (longueur == longueurChoisie && i == base)) {
                indiceChoisi = i;
                debutChoisi = debut[i];
                longueurChoisie = longueur;
            }
            debut[i] = fin + 1;
        }
        // La trame donne déjà l'en-tête CMD et l'identifiant d'origine.
        if (champ < 2) continue;
        if (champ > 2 && !resultat.concat('|')) return "";
        if (!resultat.concat(lot.copies[indiceChoisi].substring(debutChoisi, debutChoisi + longueurChoisie))) {
            return "";
        }
    }
    return resultat;
}

void terminerLot(const String& commandeFinale) {
    String id = lot.id;
    dernierLotTraite = id;
    viderLot();
    if (commandeFinale.length()) traiterLigne(commandeFinale);
    else accuser(id, "COPIES_INCOMPATIBLES");
}

void comparerCopies() {
    const String entete = String("CMD|") + lot.id + '|';
    for (const String& copie : lot.copies) {
        if (copie.startsWith(entete) && calculerCrc(copie) == lot.crc) {
            // Faire une copie avant que terminerLot efface les fragments.
            const String originale = copie;
            terminerLot(originale);
            return;
        }
    }
    const String reconstruite = reconstruireCommande(entete);
    if (reconstruite.length() <= MAX_LIGNE && calculerCrc(reconstruite) == lot.crc) {
        terminerLot(reconstruite);
    } else {
        terminerLot("");
    }
}

void recevoirCopie(const String& trame) {
    const int finId = trame.indexOf('|', 4);
    if (finId < 5 || finId > 4 + MAX_ID) return;
    const int positionCopie = finId + 1;
    const int debutCrc = positionCopie + 2;
    const int finCrc = debutCrc + 8;
    if (trame.length() <= static_cast<unsigned int>(finCrc) ||
        trame[positionCopie + 1] != '|' || trame[finCrc] != '|') return;

    const char numero = trame[positionCopie];
    if (numero < '1' || numero > '3') return;
    const uint8_t index = numero - '1';
    for (int i = 4; i < finId; ++i) {
        if (trame[i] < '0' || trame[i] > '9') return;
    }
    const String id = trame.substring(4, finId);
    if (id == dernierLotTraite) return;
    uint32_t crc = 0;
    for (int i = debutCrc; i < finCrc; ++i) {
        const char chiffre = trame[i];
        crc <<= 4;
        if (chiffre >= '0' && chiffre <= '9') crc |= chiffre - '0';
        else if (chiffre >= 'A' && chiffre <= 'F') crc |= chiffre - 'A' + 10;
        else return;
    }

    if (id != lot.id) {
        viderLot();
        lot.id = id;
        lot.crc = crc;
        lot.debut = millis();
        lot.duree = (NOMBRE_COPIES - 1 - index) * INTERVALLE_COPIES_MS + MARGE_RECEPTION_MS;
    }
    const uint8_t masque = 1 << index;
    if (crc != lot.crc || (lot.copiesRecues & masque)) return;

    unsigned int fin = trame.length();
    if (trame[fin - 1] == FIN_TRAME) --fin;
    if (fin - (finCrc + 1) > MAX_LIGNE) return;
    lot.copies[index] = trame.substring(finCrc + 1, fin);
    lot.copiesRecues |= masque;

    // Un arrêt intact passe immédiatement. Les deux répétitions sont ensuite ignorées.
    const String& copie = lot.copies[index];
    if (copie.endsWith("|EMERGENCY_STOP") &&
        copie == String("CMD|") + id + "|EMERGENCY_STOP" && calculerCrc(copie) == crc) {
        const String arret = copie;
        terminerLot(arret);
    } else if (lot.copiesRecues == (1 << NOMBRE_COPIES) - 1) {
        comparerCopies();
    }
}
// FIN RÉCEPTION BLUETOOTH EN TROIS COPIES.
}

// Ouvre le port utilisé par le HC-05.
void initialiserBluetooth() {
    portBluetooth.begin(DEBIT);
    reception.reserve(MAX_TRAME);
}

// Envoie une ligne de texte dans la console Bluetooth de la manette.
void envoyerTexteBluetooth(const String& texte) {
    portBluetooth.println(texte);
}

// Un bouton local passe par les mêmes validations qu'une ligne du PC.
void commandeLocale(const char* ligne) {
    traiterLigne(ligne);
}

// Lit les octets disponibles. Attend la fin de ligne avant de lancer une action.
void lireBluetooth() {
    while (portBluetooth.available()) {
        char c = portBluetooth.read();
        if (c == '\r') continue;
        if (c == '\n') {
            if (ligneTropLongue) portBluetooth.println(F("ERROR|LIGNE_TROP_LONGUE"));
            else if (reception.startsWith("TRI|")) recevoirCopie(reception);
            else if (reception.length() && reception[reception.length() - 1] != FIN_TRAME) {
                if (reception.length() <= MAX_LIGNE) traiterLigne(reception);
                else portBluetooth.println(F("ERROR|LIGNE_TROP_LONGUE"));
            }
            ligneTropLongue = false;
            reception = "";
        } else if (!ligneTropLongue) {
            if (reception.length() >= MAX_TRAME || !reception.concat(c)) ligneTropLongue = true;
        }
    }
    if (lot.id.length() && millis() - lot.debut >= lot.duree) comparerCopies();
}
