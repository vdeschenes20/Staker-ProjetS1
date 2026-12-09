# Interface PC Robus. Voir Documentation.txt pour les messages Bluetooth.
import queue
import threading
import time
import zlib
from collections import deque
from tkinter import messagebox

import customtkinter as ctk
import serial
from serial.tools import list_ports

from simulation import Simulation

CASES_PAR_PAGE = 24
NOMBRE_COPIES = 3
INTERVALLE_COPIES_MS = 1000


# Lit les lignes Bluetooth hors de la boucle graphique.
def lire_port(port, messages, arret):
    morceau = bytearray()
    try:
        while not arret.is_set():
            # readline peut rendre un bout de ligne après son délai.
            bloc = port.readline(256)
            morceau.extend(bloc)
            if morceau.endswith(b"\n"):
                messages.put(("ligne", morceau.decode("utf-8", errors="replace").strip()))
                morceau.clear()
            elif len(morceau) > 1024:
                raise ValueError("Ligne série trop longue")
    except (OSError, ValueError) as erreur:
        if not arret.is_set():
            messages.put(("erreur", str(erreur)))


class Application(ctk.CTk):
    # Prépare fenêtre, connexion et données affichées.
    def __init__(self):
        super().__init__()
        self.title("Robus · Inventaire")
        self.geometry("1050x750")
        self.minsize(860, 630)
        self.port = None
        self.arret_lecture = None
        self.messages = queue.Queue()
        self.simulation = None
        self.connecte = False
        self.liaison_confirmee = False
        self.arret_actif = False
        self.attente = {}
        # Évite de réutiliser le dernier identifiant du robot après un redémarrage du PC.
        self.numero_commande = time.time_ns()
        self.file_envoi = deque()
        self.rappel_envoi = None
        self.dernier_lot_envoye = None
        self.transport_triple = True
        self.pieces = []
        self.page_cases = 0
        self.cartes_cases = []
        self.dernier_etat_boutons = None
        self.derniere_seconde = None
        self.positions_ambigues = set()
        self.reception_inventaire = None
        self.protocole_direct = False
        self.recherche_ancien = None
        self.resultats_ancien = None
        self.dernier_inventaire = None
        self.debut_connexion = None
        self.construire()
        self.rafraichir_ports()
        self.actualiser_boutons()
        self.protocol("WM_DELETE_WINDOW", self.fermer)
        # after rappelle cette fonction dans le thread graphique.
        self.after(80, self.traiter_messages)

    # Crée en-tête, onglets et console.
    def construire(self):
        haut = ctk.CTkFrame(self)
        haut.pack(fill="x", padx=14, pady=12)
        self.choix_port = ctk.CTkComboBox(haut, width=145, values=["Simulation"])
        self.choix_port.pack(side="left", padx=8, pady=10)
        self.choix_port.set("Simulation")
        ctk.CTkButton(haut, text="Rafraîchir", width=85, command=self.rafraichir_ports).pack(side="left")
        self.debit = ctk.CTkComboBox(haut, width=100, values=["9600", "115200"], state="readonly")
        self.debit.pack(side="left", padx=8)
        self.debit.set("9600")
        self.connexion = ctk.CTkButton(haut, text="Connecter", width=100, command=self.changer_connexion)
        self.connexion.pack(side="left")
        self.etat = ctk.CTkLabel(haut, text="Déconnecté")
        self.etat.pack(side="left", padx=8)
        self.rearmer = ctk.CTkButton(haut, text="Réarmer", width=84, hover=False, command=self.rearmer_robot)
        self.rearmer.pack(side="right", padx=(4, 8))
        ctk.CTkButton(haut, text="ARRÊT D’URGENCE", fg_color="#b4232c", hover_color="#861b22",
                      command=self.arreter_robot).pack(side="right")

        onglets = ctk.CTkTabview(self)
        onglets.pack(fill="both", expand=True, padx=14, pady=(0, 14))
        commandes = onglets.add("Commandes")
        inventaire = onglets.add("Inventaire")
        telemetrie = onglets.add("Télémétrie")
        self.creer_commandes(commandes)
        self.resume = ctk.CTkLabel(inventaire, text="Inventaire en attente")
        self.resume.pack(anchor="w", padx=10, pady=8)
        outils = ctk.CTkFrame(inventaire)
        outils.pack(fill="x", padx=10, pady=(0, 8))
        self.position_case = ctk.CTkEntry(outils, placeholder_text="Ex. XYZ (111)", width=140)
        self.position_case.pack(side="left", padx=6, pady=6)
        self.bouton_ajouter_case = ctk.CTkButton(
            outils, text="Ajouter un emplacement", command=self.ajouter_emplacement
        )
        self.bouton_ajouter_case.pack(side="left", padx=4)
        self.bouton_retirer_case = ctk.CTkButton(
            outils, text="Retirer un emplacement", command=self.retirer_emplacement
        )
        self.bouton_retirer_case.pack(side="left", padx=4)
        self.bouton_vider = ctk.CTkButton(
            outils, text="Réinitialiser l’inventaire", fg_color="#b4232c",
            hover_color="#861b22", command=self.confirmer_reinitialisation
        )
        self.bouton_vider.pack(side="right", padx=6)
        navigation = ctk.CTkFrame(inventaire, fg_color="transparent")
        navigation.pack(side="bottom", pady=6)
        self.page_precedente = ctk.CTkButton(navigation, text="Précédente", width=90,
                                             command=lambda: self.changer_page(-1))
        self.page_precedente.pack(side="left")
        self.indicateur_page = ctk.CTkLabel(navigation, text="", width=110)
        self.indicateur_page.pack(side="left")
        self.page_suivante = ctk.CTkButton(navigation, text="Suivante", width=90,
                                           command=lambda: self.changer_page(1))
        self.page_suivante.pack(side="left")
        self.grille_cases = ctk.CTkScrollableFrame(inventaire)
        self.grille_cases.pack(fill="both", expand=True, padx=10)
        for colonne in range(4):
            self.grille_cases.grid_columnconfigure(colonne, weight=1, uniform="cases")
        self.afficher_grille()
        self.creer_telemetrie(telemetrie)

    # Crée les cartes de télémétrie.
    def creer_telemetrie(self, parent):
        for colonne in range(3):
            parent.grid_columnconfigure(colonne, weight=1, uniform="telemetrie")
        _, self.etat_robot = self.carte_telemetrie(parent, 0, "État robot")
        _, self.temps_connexion = self.carte_telemetrie(parent, 1, "Temps connecté")
        carte, self.batterie = self.carte_telemetrie(parent, 2, "Batterie")
        self.barre_batterie = ctk.CTkProgressBar(carte, progress_color="#37916a")
        self.barre_batterie.pack(fill="x", padx=16, pady=(0, 18))
        self.barre_batterie.set(0)

    # Ajoute un titre et une valeur dans une carte.
    def carte_telemetrie(self, parent, colonne, titre):
        carte = ctk.CTkFrame(parent, corner_radius=14, fg_color="#202a36")
        carte.grid(row=0, column=colonne, sticky="nsew", padx=8, pady=14)
        ctk.CTkLabel(carte, text=titre, text_color="#a8bbd0").pack(anchor="w", padx=16, pady=(14, 3))
        valeur = ctk.CTkLabel(carte, text="—", font=ctk.CTkFont(size=23, weight="bold"))
        valeur.pack(anchor="w", padx=16, pady=(0, 12))
        return carte, valeur

    # Crée champs stockage, recherche et choix pièce.
    def creer_commandes(self, parent):
        stockage = ctk.CTkFrame(parent)
        stockage.pack(fill="x", padx=8, pady=6)
        ctk.CTkLabel(stockage, text="Placer en entrepôt").grid(row=0, column=0, padx=10, sticky="w")
        self.type_piece = ctk.CTkEntry(stockage, width=195, placeholder_text="Type obligatoire · ex. Canette")
        self.type_piece.grid(row=1, column=0, padx=10, pady=8)
        self.position = ctk.CTkEntry(stockage, width=185, placeholder_text="Position · ex. XYZ (111)")
        self.position.grid(row=1, column=1, padx=6)
        self.no = ctk.CTkEntry(stockage, placeholder_text="Numéro (facultatif)")
        self.no.grid(row=2, column=0, padx=10, pady=(0, 8))
        ctk.CTkLabel(stockage, text="Position vide = première place libre").grid(
            row=2, column=1, columnspan=2, sticky="w", padx=6
        )
        self.placer = ctk.CTkButton(stockage, text="Placer en entrepôt", command=self.stocker)
        self.placer.grid(row=1, column=2, padx=8)

        recherche = ctk.CTkFrame(parent)
        recherche.pack(fill="x", padx=8, pady=6)
        ctk.CTkLabel(recherche, text="Récupération dans l’entrepôt").grid(row=0, column=0, columnspan=3, padx=10, sticky="w")
        self.type_retrait = ctk.CTkEntry(recherche, width=195, placeholder_text="Type · ex. Canette")
        self.type_retrait.grid(row=1, column=0, padx=10, pady=8)
        self.numero_retrait = ctk.CTkEntry(recherche, width=185, placeholder_text="Numéro précis · ex. 001")
        self.numero_retrait.grid(row=1, column=1, padx=6, pady=8)
        self.bouton_chercher = ctk.CTkButton(recherche, text="Chercher", command=self.demander_retrait)
        self.bouton_chercher.grid(row=1, column=2, padx=8, pady=8)
        ctk.CTkLabel(
            recherche, text="Type : premier objet disponible · Numéro : objet précis"
        ).grid(row=2, column=0, columnspan=3, sticky="w", padx=10, pady=(0, 8))

        self.console = ctk.CTkTextbox(parent, state="disabled")
        self.console.pack(fill="both", expand=True, padx=8, pady=6)

    # Ajoute une ligne dans la console en lecture seule.
    def journal(self, texte):
        self.console.configure(state="normal")
        self.console.insert("end", f"[{time.strftime('%H:%M:%S')}] {texte}\n")
        if int(self.console.index("end-1c").split(".")[0]) > 500:
            self.console.delete("1.0", "101.0")
        self.console.see("end")
        self.console.configure(state="disabled")

    # Liste des ports COM détectés par Windows.
    def rafraichir_ports(self):
        ports = ["Simulation"]
        try:
            for port in list_ports.comports():
                ports.append(port.device)
        except OSError as erreur:
            self.journal(str(erreur))
        self.choix_port.configure(values=ports)

    # Ouvre simulation ou port réel, puis demande état et inventaire.
    def changer_connexion(self):
        if self.connecte:
            self.deconnecter()
            return
        choix = self.choix_port.get().strip()
        self.messages = queue.Queue()
        try:
            if choix == "Simulation":
                self.simulation = Simulation()
                for avertissement in self.simulation.avertissements:
                    self.journal(avertissement)
            else:
                self.port = serial.Serial(choix, int(self.debit.get()), timeout=0.1, write_timeout=0.3)
                self.arret_lecture = threading.Event()
                threading.Thread(target=lire_port, args=(self.port, self.messages, self.arret_lecture),
                                 daemon=True).start()
        except (OSError, ValueError) as erreur:
            self.journal(f"Connexion impossible · {erreur}")
            return
        self.connecte = True
        self.debut_connexion = time.monotonic()
        self.connexion.configure(text="Déconnecter")
        self.etat.configure(text="Simulation" if self.simulation else "COM ouvert")
        self.envoyer("SYNC")
        self.actualiser_boutons()

    # Ferme la liaison et efface les données de la session.
    def deconnecter(self):
        self.connecte = False
        self.liaison_confirmee = False
        if self.arret_lecture is not None:
            self.arret_lecture.set()
        if self.port is not None:
            self.port.close()
        self.port = None
        self.arret_lecture = None
        self.simulation = None
        self.arret_actif = False
        self.annuler_envois()
        self.transport_triple = True
        self.attente.clear()
        self.reception_inventaire = None
        self.protocole_direct = False
        self.recherche_ancien = None
        self.resultats_ancien = None
        self.dernier_inventaire = None
        self.pieces = []
        self.debut_connexion = None
        self.derniere_seconde = None
        self.temps_connexion.configure(text="—")
        self.etat_robot.configure(text="—")
        self.batterie.configure(text="—")
        self.barre_batterie.set(0)
        self.afficher_inventaire()
        self.connexion.configure(text="Connecter")
        self.etat.configure(text="Déconnecté")
        self.actualiser_boutons()

    # Une commande logique produit un seul ACK, même après trois envois.
    def envoyer(self, action, *champs):
        if not self.connecte:
            self.journal("Ouvre une connexion.")
            return
        self.numero_commande += 1
        identifiant = str(self.numero_commande)
        ligne = "|".join(("CMD", identifiant, action, *champs))
        self.journal("PC > " + ligne)
        if self.simulation is not None:
            self.attente[identifiant] = (action, time.monotonic() + 5)
            for reponse in self.simulation.repondre(identifiant, action, champs):
                self.messages.put(("ligne", reponse))
        elif not self.transport_triple:
            self.attente[identifiant] = (action, time.monotonic() + 5)
            self.ecrire_port((ligne + "\n").encode("utf-8"))
        else:
            if action == "EMERGENCY_STOP":
                # Le premier exemplaire part tout de suite, avant les commandes en file.
                self.annuler_envois()
                for id_attendu, (action_attendue, _) in list(self.attente.items()):
                    if action_attendue == "RESET_ESTOP":
                        del self.attente[id_attendu]
                self.recherche_ancien = None
                self.resultats_ancien = None
            self.attente[identifiant] = (action, float("inf"))
            contenu = ligne.encode("utf-8")
            crc = zlib.crc32(contenu)
            for copie in range(1, NOMBRE_COPIES + 1):
                entete = f"\nTRI|{identifiant}|{copie}|{crc:08X}|".encode("ascii")
                self.file_envoi.append((identifiant, copie, entete + contenu + b"\x03\n"))
            if self.rappel_envoi is None:
                self.envoyer_copie()
        self.actualiser_boutons()

    def annuler_envois(self):
        if self.rappel_envoi is not None:
            self.after_cancel(self.rappel_envoi)
            self.rappel_envoi = None
        for identifiant, _, _ in self.file_envoi:
            self.attente.pop(identifiant, None)
        self.file_envoi.clear()
        self.dernier_lot_envoye = None

    def ecrire_port(self, trame):
        try:
            self.port.write(trame)
            return True
        except OSError as erreur:
            self.journal(f"Erreur d’envoi · {erreur}")
            self.deconnecter()
            return False

    def envoyer_copie(self):
        self.rappel_envoi = None
        if not self.file_envoi:
            return
        if self.dernier_lot_envoye in self.attente:
            self.rappel_envoi = self.after(100, self.envoyer_copie)
            return

        identifiant, copie, trame = self.file_envoi.popleft()
        if not self.ecrire_port(trame):
            return
        if copie == NOMBRE_COPIES:
            self.dernier_lot_envoye = identifiant
            if identifiant in self.attente:
                action, _ = self.attente[identifiant]
                self.attente[identifiant] = (action, time.monotonic() + 5)
        self.rappel_envoi = self.after(INTERVALLE_COPIES_MS, self.envoyer_copie)

    # Convertit XYZ ou trois nombres au format CSV colonne,rang,hauteur.
    def normaliser_position(self, texte):
        texte = texte.strip()
        if len(texte) == 3 and texte.isascii() and texte.isdecimal():
            coordonnees = list(texte)
        elif "," in texte:
            coordonnees = texte.split(",")
        else:
            coordonnees = texte.split()
        if len(coordonnees) != 3:
            raise ValueError("Position attendue en x,y,z.")
        nombres = []
        for coordonnee in coordonnees:
            numero = int(coordonnee)
            if numero < 1:
                raise ValueError("Coordonnées positives requises.")
            nombres.append(str(numero))
        return ",".join(nombres)

    # Valide les champs et laisse le robot choisir ou vérifier la case.
    def stocker(self):
        numero = self.no.get().strip()
        type_piece = self.type_piece.get().strip()
        position = self.position.get().strip()
        if not self.texte_objet_valide(type_piece):
            self.journal("Entre un type valide (48 octets maximum, sans | ni ;).")
            return
        if numero and (not numero.isascii() or not numero.isdecimal()):
            self.journal("Numéro invalide. Exemple : 001.")
            return
        try:
            if position:
                position = self.normaliser_position(position)
        except ValueError:
            self.journal("Position invalide. Exemple : 121 ou 1 2 1.")
            return
        if self.protocole_direct or self.simulation is not None:
            self.envoyer("STOCKER", numero or "-", type_piece, position or "-")
        else:
            # L'ancien firmware attend un quatrième champ, remplacé par le type.
            self.envoyer("STOCKER", numero or "-", type_piece, position or "-", type_piece)

    # Garde du texte libre sans séparateurs CSV ou Bluetooth.
    def texte_objet_valide(self, texte):
        return bool(texte) and texte != "-" and len(texte.encode("utf-8")) <= 48 and all(
            caractere not in texte for caractere in ("|", ";", "\r", "\n")
        )

    # Envoie un critère. Le robot choisit la pièce dans l'inventaire de la SD.
    def demander_retrait(self):
        if not self.liaison_confirmee or self.dernier_inventaire is None or self.reception_inventaire is not None:
            self.journal("Connecte le robot et attends son inventaire.")
            return
        if self.arret_actif or self.recherche_ancien is not None:
            return
        if any(action == "RECUPERER" for action, _ in self.attente.values()):
            return
        numero = self.numero_retrait.get().strip()
        type_piece = self.type_retrait.get().strip()
        if numero:
            if not numero.isascii() or not numero.isdecimal() or len(numero) > 20:
                self.journal("Entre un numéro. Exemple : 001.")
                return
            critere, valeur = "NUMERO", numero
        elif self.texte_objet_valide(type_piece):
            critere, valeur = "TYPE_TEXTE", type_piece
        else:
            self.journal("Entre un type valide ou le numéro de l’objet.")
            return

        if self.protocole_direct or self.simulation is not None:
            self.envoyer("RECUPERER", critere, valeur)
        else:
            # Ancien protocole : demander la liste, puis envoyer la position.
            self.recherche_ancien = (critere, valeur, time.monotonic() + 10)
            self.resultats_ancien = None
            self.envoyer("CHERCHER", critere, valeur)

    # Termine la recherche de l'ancien firmware et choisit une case exploitable.
    def terminer_retrait_ancien(self):
        critere, valeur, _ = self.recherche_ancien
        cases = self.resultats_ancien
        self.recherche_ancien = None
        self.resultats_ancien = None
        if self.arret_actif:
            return
        if critere == "NUMERO":
            # Un même numéro peut figurer sur différentes lignes du CSV.
            trouvees = [piece for piece in self.pieces if piece[0] == valeur and piece[3] != "-"]
            if len(trouvees) > 1:
                self.journal("Numéro en double. Retrait annulé.")
                return
            cases = [piece for piece in cases if piece[0] == valeur]
        else:
            cases = [piece for piece in cases if piece[1].casefold() == valeur.casefold()]
        for _, _, position, etat in cases:
            if etat == "1" and position not in self.positions_ambigues:
                self.envoyer("RECUPERER", position)
                return
        self.journal("Aucun objet disponible pour ce critère.")

    # Ajoute une position libre choisie par l'utilisateur.
    def ajouter_emplacement(self):
        position = self.lire_position_case()
        if position is None:
            return
        if any(piece[2] == position for piece in self.pieces):
            self.journal(f"La position {position} existe déjà.")
            messagebox.showwarning("Position existante", f"La position {position} existe déjà.", parent=self)
            return
        self.envoyer("AJOUTER_EMPLACEMENT", position)

    # Retire seulement une position libre et sans doublon.
    def retirer_emplacement(self):
        position = self.lire_position_case()
        if position is None:
            return
        cases = [piece for piece in self.pieces if piece[2] == position]
        if len(cases) != 1 or cases[0][3] != "-":
            messagebox.showwarning("Retrait impossible",
                                   "Choisis un emplacement libre, présent une seule fois.", parent=self)
            return
        confirme = messagebox.askyesno("Retirer un emplacement",
                                      f"Retirer l’emplacement {position} de l’inventaire ?",
                                      icon="warning", default="no", parent=self)
        if confirme:
            self.envoyer("RETIRER_EMPLACEMENT", position)

    # Lit le champ commun aux boutons Ajouter et Retirer.
    def lire_position_case(self):
        try:
            return self.normaliser_position(self.position_case.get())
        except ValueError:
            messagebox.showwarning("Position invalide", "Entre une position comme 341 ou 3 4 1.", parent=self)
            return None

    # Demande confirmation avant d'effacer les objets.
    def confirmer_reinitialisation(self):
        if self.simulation is not None:
            if self.simulation.contenu_charge is None:
                cible = "l’inventaire simulé"
            else:
                cible = f"l’inventaire du fichier local\n{self.simulation.chemin}"
        else:
            cible = "le fichier data.csv sur la carte SD du robot"
        confirme = messagebox.askyesno(
            "Réinitialiser l’inventaire",
            f"Effacer tous les objets de {cible} ?\n\n"
            "Les emplacements seront conservés. Aucun objet physique ne sera déplacé.\n"
            "Cette opération ne peut pas être annulée dans l’application.",
            icon="warning", default="no", parent=self,
        )
        if confirme and self.liaison_confirmee and not self.arret_actif:
            self.envoyer("RESET_INVENTAIRE")

    # Bloque les actions PC dès le clic sur arrêt.
    def arreter_robot(self):
        reprendre_sync = self.connecte and not self.liaison_confirmee and self.simulation is None
        if self.connecte:
            self.arret_actif = True
        self.envoyer("EMERGENCY_STOP")
        if reprendre_sync and self.connecte:
            self.envoyer("SYNC")

    # Demande le réarmement. Attend ACK avant de débloquer.
    def rearmer_robot(self):
        self.envoyer("RESET_ESTOP")

    # Active les boutons selon la liaison et l'arrêt.
    def actualiser_boutons(self):
        active = (self.liaison_confirmee and self.dernier_inventaire is not None
                  and self.reception_inventaire is None and not self.arret_actif)
        type_valide = self.texte_objet_valide(self.type_piece.get().strip())
        recherche_en_cours = self.recherche_ancien is not None or any(
            action == "RECUPERER" for action, _ in self.attente.values()
        )
        # Évite de redessiner les boutons à chaque passage de after().
        signature = (active, type_valide, recherche_en_cours, self.dernier_inventaire is not None,
                     self.liaison_confirmee, self.arret_actif, tuple(self.attente))
        if signature == self.dernier_etat_boutons:
            return
        self.dernier_etat_boutons = signature
        self.placer.configure(state="normal" if active and type_valide else "disabled")
        self.bouton_chercher.configure(state="normal" if active and not recherche_en_cours else "disabled")
        vidage_en_attente = any(action == "RESET_INVENTAIRE" for action, _ in self.attente.values())
        self.bouton_vider.configure(state="normal" if active and not vidage_en_attente else "disabled")
        gestion_en_attente = any(action in ("AJOUTER_EMPLACEMENT", "RETIRER_EMPLACEMENT", "RESET_INVENTAIRE")
                                 for action, _ in self.attente.values())
        etat_gestion = "normal" if active and self.dernier_inventaire is not None and not gestion_en_attente else "disabled"
        self.bouton_ajouter_case.configure(state=etat_gestion)
        self.bouton_retirer_case.configure(state=etat_gestion)
        rearmement = any(action == "RESET_ESTOP" for action, _ in self.attente.values())
        possible = self.liaison_confirmee and self.arret_actif and not rearmement
        self.rearmer.configure(state="normal" if possible else "disabled",
                               fg_color="#23653e" if possible else "#173323")

    # Vide la file par petits lots pour garder la fenêtre réactive.
    def traiter_messages(self):
        for _ in range(100):
            try:
                genre, texte = self.messages.get_nowait()
            except queue.Empty:
                break
            if genre == "erreur":
                self.journal(texte)
                self.deconnecter()
                break
            self.traiter_ligne(texte)
        # Copie les clés car la boucle retire des entrées.
        for identifiant, (action, limite) in list(self.attente.items()):
            if time.monotonic() >= limite:
                if action == "CHERCHER" and self.recherche_ancien is not None:
                    continue  # L'ancien robot peut envoyer l'accusé avant ou après la liste.
                del self.attente[identifiant]
                self.journal(f"Aucune réponse pour {action}.")
                if action == "SYNC" and not self.liaison_confirmee:
                    if self.simulation is None and self.transport_triple:
                        self.annuler_envois()
                        self.transport_triple = False
                        self.envoyer("SYNC")
                        break
                    self.etat.configure(text="COM ouvert · Robot sans réponse")
                    self.journal("Vérifie le COM Bluetooth, le câblage et le programme téléversé sur le robot.")
        if self.recherche_ancien is not None and time.monotonic() >= self.recherche_ancien[2]:
            self.recherche_ancien = None
            self.resultats_ancien = None
            self.journal("Recherche interrompue : aucune liste complète reçue du robot.")
        self.actualiser_boutons()
        if self.debut_connexion is not None:
            secondes = int(time.monotonic() - self.debut_connexion)
            if secondes != self.derniere_seconde:
                self.derniere_seconde = secondes
                heures, reste = divmod(secondes, 3600)
                minutes, secondes = divmod(reste, 60)
                self.temps_connexion.configure(text=f"{heures:02d}:{minutes:02d}:{secondes:02d}")
        self.after(80, self.traiter_messages)

    # Lit accusés, inventaire, résultats de recherche et état robot.
    def traiter_ligne(self, texte):
        champs = texte.split("|")
        genre = champs[0]
        if texte == "INFO|TRANSPORT_TRIPLE":
            self.transport_triple = True
        elif texte == "INFO|PROTOCOLE_INVENTAIRE_2":
            self.protocole_direct = True
        elif texte == "INFO|MODE_INVENTAIRE_SD":
            self.journal("Mode robot · inventaire sur carte SD.")
        elif texte == "INFO|MODE_TEST_REPONSES_SIMULEES":
            self.journal("Mode test Bluetooth · inventaire temporaire.")
        elif genre == "ACK" and len(champs) >= 3:
            commande = self.attente.pop(champs[1], None)
            self.journal("Robot > " + texte)
            if commande and champs[2] == "OK":
                if commande[0] == "SYNC":
                    self.liaison_confirmee = True
                    if self.simulation is None:
                        self.etat.configure(text="Robot répond")
                        if self.arret_actif and not self.transport_triple:
                            self.envoyer("EMERGENCY_STOP")
                elif commande[0] == "RESET_ESTOP":
                    self.arret_actif = False
            elif commande and commande[0] == "CHERCHER":
                self.recherche_ancien = None
                self.resultats_ancien = None
        elif genre == "INV_BEGIN":
            self.reception_inventaire = []
        elif genre == "PIECE" and len(champs) in (5, 6) and self.reception_inventaire is not None:
            self.reception_inventaire.append(self.lire_piece(champs))
        elif genre == "INV_END" and self.reception_inventaire is not None:
            self.pieces = self.reception_inventaire
            self.reception_inventaire = None
            self.dernier_inventaire = time.monotonic()
            self.afficher_inventaire()
        elif genre == "INV_ABORT":
            # N'affiche jamais une copie incomplète ni des résultats périmés.
            self.reception_inventaire = None
            self.dernier_inventaire = None
            self.pieces = []
            self.afficher_inventaire()
            self.journal("Inventaire indisponible. Vérifie la carte SD et reconnecte.")
        elif genre == "MATCH_BEGIN" and self.recherche_ancien is not None:
            self.resultats_ancien = []
        elif genre == "MATCH" and len(champs) in (5, 6) and self.resultats_ancien is not None:
            self.resultats_ancien.append(self.lire_piece(champs))
        elif genre == "MATCH_END" and self.resultats_ancien is not None:
            self.terminer_retrait_ancien()
        elif genre == "MATCH_ABORT" and self.recherche_ancien is not None:
            self.recherche_ancien = None
            self.resultats_ancien = None
            self.journal("Recherche interrompue par le robot.")
        elif genre == "ETAT" and len(champs) == 2:
            if champs[1] == "ARRET":
                self.arret_actif = True
            noms = {"PRET": "Prêt", "ARRET": "Arrêt d’urgence"}
            self.etat_robot.configure(text=noms.get(champs[1], champs[1].replace("_", " ").capitalize()))
            self.journal("État robot · " + champs[1])
        elif genre == "BATTERIE" and len(champs) == 3:
            try:
                niveau = float(champs[1])
            except ValueError:
                return
            if 0 <= niveau <= 100:
                self.batterie.configure(text=f"{niveau:g} % · {champs[2]} V")
                self.barre_batterie.configure(progress_color="#b4232c" if niveau < 20 else "#37916a")
                self.barre_batterie.set(niveau / 100)
        else:
            self.journal("Robot > " + texte)

    # Compte les cases et signale les positions ambiguës.
    def afficher_inventaire(self):
        positions = set()
        doublons = set()
        libres = 0
        for _, _, position, etat in self.pieces:
            if position in positions:
                doublons.add(position)
            positions.add(position)
            if etat == "-":
                libres += 1
        self.positions_ambigues = doublons
        texte = "Inventaire en attente"
        if self.dernier_inventaire is not None:
            texte = f"{libres} libres · {len(self.pieces) - libres} occupés ou réservés"
            if doublons:
                texte += " · Positions en double : " + ", ".join(sorted(doublons))
        self.resume.configure(text=texte)
        self.afficher_grille()

    # Réutilise les cartes pour garder la grille stable pendant les mises à jour.
    def afficher_grille(self):
        total_pages = max(1, (len(self.pieces) + CASES_PAR_PAGE - 1) // CASES_PAR_PAGE)
        self.page_cases = min(max(0, self.page_cases), total_pages - 1)
        debut = self.page_cases * CASES_PAR_PAGE
        page = self.pieces[debut:debut + CASES_PAR_PAGE]
        couleurs = {"-": "#22543b", "1": "#254975", "0": "#775320", "2": "#775320"}
        etats = {"-": "Libre", "1": "Occupé", "0": "En attente", "2": "En traitement"}
        for index, (numero, type_piece, position, etat) in enumerate(page):
            texte = f"{position}\n{etats.get(etat, etat)}"
            if position in self.positions_ambigues:
                texte += " · Doublon"
            if etat != "-":
                texte += f"\nType : {type_piece[:22]}"
                if numero not in ("---", "-"):
                    texte += f"\nNº {numero}"
            couleur = couleurs.get(etat, "#444444")
            # pos=position garde la position propre à cette carte.
            action = lambda pos=position: self.choisir_position_case(pos)
            if index < len(self.cartes_cases):
                carte = self.cartes_cases[index]
                if carte.cget("text") != texte or carte.cget("fg_color") != couleur:
                    carte.configure(text=texte, fg_color=couleur, command=action)
                if not carte.winfo_manager():
                    carte.grid(row=index // 4, column=index % 4, padx=5, pady=5, sticky="ew")
            else:
                carte = ctk.CTkButton(self.grille_cases, text=texte, width=150, height=78,
                                      fg_color=couleur, command=action)
                carte.grid(row=index // 4, column=index % 4, padx=5, pady=5, sticky="ew")
                self.cartes_cases.append(carte)
        for carte in self.cartes_cases[len(page):]:
            carte.grid_remove()
        self.indicateur_page.configure(text=f"{self.page_cases + 1} / {total_pages}")
        self.page_precedente.configure(state="normal" if self.page_cases > 0 else "disabled")
        self.page_suivante.configure(state="normal" if self.page_cases + 1 < total_pages else "disabled")

    # Passe à la page précédente ou suivante.
    def changer_page(self, direction):
        self.page_cases += direction
        self.afficher_grille()

    # Copie la position de la carte dans le champ de gestion.
    def choisir_position_case(self, position):
        self.position_case.delete(0, "end")
        self.position_case.insert(0, position)

    # Garde seulement numéro, type, position et état dans la manette.
    def lire_piece(self, champs):
        return champs[1:5]

    # Ferme le port avant de détruire la fenêtre.
    def fermer(self):
        self.deconnecter()
        self.destroy()


if __name__ == "__main__":
    ctk.set_appearance_mode("dark")
    application = Application()
    application.mainloop()
