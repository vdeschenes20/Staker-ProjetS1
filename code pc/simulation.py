# Simulation PC avec sauvegarde dans le CSV local.
import csv
from pathlib import Path
from tempfile import NamedTemporaryFile


class Simulation:
    # Charge un CSV de simulation facultatif dans le dossier de la manette.
    def __init__(self):
        self.pieces = []
        self.avertissements = []
        self.arret = False
        self.chemin = Path(__file__).resolve().with_name("inventaire_simulation.csv")
        self.contenu_charge = None
        self.entete = []
        try:
            contenu = self.chemin.read_bytes()
            try:
                texte = contenu.decode("utf-8-sig")
            except UnicodeDecodeError:
                # Certains CSV Windows utilisent des accents en Windows-1252.
                texte = contenu.decode("cp1252")
            lignes = csv.reader(texte.splitlines(), delimiter=";")
            self.entete = next(lignes, [])
            if len(self.entete) not in (4, 5):
                raise ValueError("Entête CSV invalide")
            for ligne in lignes:
                if not ligne:
                    continue
                if len(ligne) not in (4, 5):
                    raise ValueError(f"Ligne CSV invalide : {lignes.line_num}")
                piece = [champ.strip() for champ in ligne]
                # Ancien CSV : colonne nom absente.
                if len(piece) == 4:
                    piece.append("")
                self.pieces.append(piece)
            if len(self.entete) == 4:
                self.entete.append("Nom")
            self.contenu_charge = contenu
            self.avertissements.append(f"Sauvegarde simulation · {self.chemin}")
        except FileNotFoundError:
            self.avertissements.append("CSV absent. Simulation temporaire.")
            for colonne in range(1, 6):
                for rang in range(1, 6):
                    for hauteur in range(1, 3):
                        self.pieces.append(["---", "-", f"{colonne},{rang},{hauteur}", "-", ""])
        except (OSError, ValueError, csv.Error) as erreur:
            raise ValueError(f"Impossible de charger {self.chemin} : {erreur}") from erreur

    # Écrit un fichier temporaire, puis remplace le CSV d'un coup.
    def sauvegarder(self):
        if self.contenu_charge is None:
            return
        if self.chemin.read_bytes() != self.contenu_charge:
            raise ValueError("CSV modifié ailleurs. Déconnecte puis reconnecte la simulation.")
        temporaire = None
        try:
            with NamedTemporaryFile(mode="w", encoding="utf-8-sig", newline="",
                                    dir=self.chemin.parent, suffix=".tmp", delete=False) as fichier:
                temporaire = Path(fichier.name)
                ecriture = csv.writer(fichier, delimiter=";")
                ecriture.writerow(self.entete)
                ecriture.writerows(self.pieces)
            contenu = temporaire.read_bytes()
            temporaire.replace(self.chemin)
            self.contenu_charge = contenu
        finally:
            if temporaire is not None:
                temporaire.unlink(missing_ok=True)

    # Confirme la modification après sauvegarde. Rétablit les données si elle échoue.
    def modifier(self, fonction, ok, erreur, *arguments):
        anciennes_pieces = [piece.copy() for piece in self.pieces]
        reponses = fonction(*arguments, ok, erreur)
        if reponses[0] != ok:
            return reponses
        try:
            self.sauvegarder()
        except (OSError, ValueError, csv.Error) as probleme:
            self.pieces = anciennes_pieces
            return [erreur + "SAUVEGARDE_CSV", f"ERROR|{probleme}"]
        return reponses

    # Compte les lignes qui partagent une position.
    def compter_position(self, position):
        compte = 0
        for piece in self.pieces:
            if piece[2] == position:
                compte += 1
        return compte

    # Convertit la liste de pièces en messages série.
    def inventaire(self):
        lignes = ["INV_BEGIN"]
        for piece in self.pieces:
            lignes.append("PIECE|" + "|".join(piece))
        lignes.append("INV_END")
        return lignes

    # Traite une commande comme le ferait le robot.
    def repondre(self, identifiant, action, champs):
        ok = f"ACK|{identifiant}|OK"
        erreur = f"ACK|{identifiant}|ERROR|"
        if action == "SYNC":
            etat = "ARRET" if self.arret else "PRET"
            return [ok, f"ETAT|{etat}"] + self.inventaire()
        if action == "EMERGENCY_STOP":
            self.arret = True
            return [ok, "ETAT|ARRET"]
        if action == "RESET_ESTOP":
            self.arret = False
            return [ok, "ETAT|PRET"]
        if self.arret:
            return [erreur + "ARRET_ACTIF"]
        if action == "RESET_INVENTAIRE":
            return self.modifier(self.vider_inventaire, ok, erreur)
        if action == "AJOUTER_EMPLACEMENT":
            return self.modifier(self.ajouter_emplacement, ok, erreur, champs[0])
        if action == "RETIRER_EMPLACEMENT":
            return self.modifier(self.retirer_emplacement, ok, erreur, champs[0])
        if action == "CHERCHER":
            critere, valeur = champs
            liste = [ok, "MATCH_BEGIN"]
            for numero, type_piece, position, etat, nom in self.pieces:
                correspond = False
                if critere == "NUMERO":
                    correspond = numero == valeur
                elif critere == "TYPE":
                    correspond = type_piece == chr(ord("A") + int(valeur) - 1)
                elif critere == "TYPE_TEXTE":
                    correspond = type_piece.casefold() == valeur.casefold()
                elif critere == "NOM":
                    correspond = valeur.casefold() in nom.casefold()
                elif critere == "POSITION":
                    correspond = position == valeur
                if etat == "1" and correspond and self.compter_position(position) == 1:
                    liste.append(f"MATCH|{numero}|{type_piece}|{position}|{etat}|{nom}")
            return liste + ["MATCH_END"]
        if action == "STOCKER":
            return self.modifier(self.stocker, ok, erreur, champs)
        if action == "RECUPERER":
            return self.modifier(self.recuperer_demande, ok, erreur, champs)
        return [erreur + "COMMANDE_INCONNUE"]

    # Ajoute une case vide en fin d'inventaire.
    def ajouter_emplacement(self, position, ok, erreur):
        if self.compter_position(position):
            return [erreur + "POSITION_DEJA_UTILISEE"]
        self.pieces.append(["---", "-", position, "-", ""])
        return [ok] + self.inventaire()

    # Vérifie que la position est unique et libre avant de la retirer.
    def retirer_emplacement(self, position, ok, erreur):
        if self.compter_position(position) != 1:
            return [erreur + "POSITION_INCONNUE_OU_AMBIGUE"]
        for piece in self.pieces:
            if piece[2] == position:
                if piece[3] != "-":
                    return [erreur + "POSITION_OCCUPEE"]
                self.pieces.remove(piece)
                return [ok] + self.inventaire()
        return [erreur + "POSITION_INCONNUE"]

    # Efface les objets et garde les positions du CSV.
    def vider_inventaire(self, ok, erreur):
        for piece in self.pieces:
            if piece[3] == "2":
                return [erreur + "PIECE_EN_TRAITEMENT"]
        for piece in self.pieces:
            position = piece[2]
            piece[:] = ["---", "-", position, "-", ""]
        return [ok] + self.inventaire()

    # Vérifie traitement, numéro et case avant de ranger en mémoire.
    def stocker(self, champs, ok, erreur):
        if len(champs) not in (3, 4):
            return [erreur + "ARGUMENTS_INVALIDES"]
        numero, type_piece, position = champs[:3]
        if not type_piece or type_piece == "-":
            return [erreur + "OBJET_INVALIDE"]
        for piece in self.pieces:
            if piece[3] == "2":
                return [erreur + "PIECE_EN_TRAITEMENT"]
            if numero != "-" and piece[0] == numero:
                return [erreur + "NUMERO_DEJA_UTILISE"]
        for piece in self.pieces:
            if position != "-" and piece[2] != position:
                continue
            if self.compter_position(piece[2]) != 1 or piece[3] != "-":
                if position != "-":
                    return [erreur + "POSITION_OCCUPEE_OU_AMBIGUE"]
                continue
            piece[0] = "---" if numero == "-" else numero
            piece[1] = type_piece
            piece[3] = "1"
            piece[4] = ""
            return [ok] + self.inventaire()
        return [erreur + "AUCUNE_POSITION_LIBRE"]

    # Choisit le premier type disponible ou vérifie le numéro exact.
    def recuperer_demande(self, champs, ok, erreur):
        if len(champs) == 1:
            return self.recuperer(champs[0], ok, erreur)
        if len(champs) != 2 or champs[0] not in ("NUMERO", "TYPE_TEXTE"):
            return [erreur + "CRITERE_INVALIDE"]
        critere, valeur = champs
        if critere == "NUMERO":
            objets = [piece for piece in self.pieces if piece[0] == valeur and piece[3] != "-"]
            if len(objets) > 1:
                return [erreur + "NUMERO_AMBIGU"]
            if objets:
                return self.recuperer(objets[0][2], ok, erreur)
        else:
            for _, type_piece, position, etat, _ in self.pieces:
                if etat == "1" and type_piece.casefold() == valeur.casefold():
                    if self.compter_position(position) == 1:
                        return self.recuperer(position, ok, erreur)
        return [erreur + "PIECE_NON_DISPONIBLE"]

    # Libère la case après un retrait simulé.
    def recuperer(self, position, ok, erreur):
        if self.compter_position(position) != 1:
            return [erreur + "POSITION_INCONNUE_OU_AMBIGUE"]
        for piece in self.pieces:
            if piece[2] == position and piece[3] == "1":
                piece[:] = ["---", "-", position, "-", ""]
                return [ok] + self.inventaire()
        return [erreur + "PIECE_NON_DISPONIBLE"]
