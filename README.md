
# Stack3r

Le programme du robot est dans `src` et `include`. La manette Python est
dans [code pc](code%20pc/).

## Lancer la manette

Dans le terminal, depuis la racine du dépôt, installe les bibliothèques une fois :

```powershell
python -m pip install -r "code pc/requirements.txt"
```

Sous Windows, double-clique sur **Lancer Robus.cmd** dans `code pc`. Tu peux
aussi ouvrir **Controle_Inventaire.py** dans VS Code et cliquer sur ▶.

Choisis **Simulation** pour essayer sans robot. Pour utiliser le Mega,
choisis le COM Bluetooth sortant et 9600 bauds.

## Inventaire

En Bluetooth, le Mega lit et écrit `/data.csv` sur sa carte SD. La manette
n'a besoin d'aucun CSV local.  Les essais en mode Simulation
fonctionnent avec une grille temporaire.

Voir le (Inventaire%20Bluetooth.txt) et 
(code%20pc/Documentation.txt).
