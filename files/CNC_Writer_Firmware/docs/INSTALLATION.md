# Guide d'installation

## 1. Câblage

### Axe X — driver ULN2003 n°1

| ULN2003 | Arduino Uno |
|---------|-------------|
| IN1     | D8          |
| IN2     | D9          |
| IN3     | D10         |
| IN4     | D11         |
| +       | 5V (ou alimentation externe 5V dédiée, voir note) |
| -       | GND         |

### Axe Y — driver ULN2003 n°2

| ULN2003 | Arduino Uno |
|---------|-------------|
| IN1     | D4          |
| IN2     | D5          |
| IN3     | D6          |
| IN4     | D7          |
| +       | 5V          |
| -       | GND         |

### Servo SG90

| Servo    | Arduino Uno |
|----------|-------------|
| Signal   | D3          |
| +5V      | 5V          |
| GND      | GND         |

> **Note alimentation** : les deux 28BYJ-48 + le SG90 peuvent dépasser le
> courant que le régulateur 5V de l'Uno peut fournir en simultané.
> Il est fortement recommandé d'alimenter les ULN2003 (broches "+"/"-"
> des bornes moteur) et le servo par une alimentation externe 5V
> (au moins 1A), en reliant impérativement le **GND** de cette
> alimentation au **GND** de l'Arduino.

## 2. Dépendances logicielles

- **Arduino IDE** 1.8.x ou 2.x
- Carte **Arduino Uno** sélectionnée dans Outils > Type de carte
- Librairies (Gestionnaire de bibliothèques Arduino IDE) :
  - `AccelStepper` (Mike McCauley) — pilotage des moteurs pas à pas
  - `Servo` — normalement livrée avec l'IDE Arduino, sinon l'installer

## 3. Compilation et téléversement

1. Copier l'intégralité du dossier `CNC_Writer_Firmware/CNC_Writer_Firmware/`
   (celui contenant `CNC_Writer_Firmware.ino`) dans votre dossier de
   sketches Arduino, ou ouvrir directement `CNC_Writer_Firmware.ino`
   depuis Arduino IDE (tous les fichiers `.h`/`.cpp` du dossier
   apparaîtront dans des onglets séparés).
2. Vérifier/Compiler (Ctrl+R) : le projet ne doit générer aucune erreur.
3. Sélectionner le bon port série (Linux : généralement `/dev/ttyUSB0`
   ou `/dev/ttyACM0`).
4. Téléverser (Ctrl+U).

## 4. Premier démarrage

1. Ouvrir le Moniteur Série (ou `screen /dev/ttyACM0 115200` sous Linux)
   à **115200 bauds**, terminaison de ligne "Nouvelle ligne" (`\n`).
2. Le firmware affiche sa bannière de démarrage et un `ok` : il est prêt.
3. Vérifier la configuration active avec `INFO`.
4. Procéder à la calibration complète (steps/mm, servo, vitesses) —
   voir [`CALIBRATION.md`](CALIBRATION.md) — **avant** tout usage réel,
   car les valeurs par défaut (120 pas/mm en X, 118 en Y, etc.) sont des
   estimations génériques qui dépendent de la mécanique exacte de votre
   machine (poulies, courroies, vis, etc.).
5. Sauvegarder la calibration en EEPROM (`CAL` > `5`), afin qu'elle soit
   automatiquement restaurée à chaque redémarrage.

## 5. Connexion depuis un PC Linux

N'importe quel émetteur G-code compatible port série peut être utilisé :

- Un script Python maison (ouvrir le port à 115200 bauds, envoyer une
  ligne, attendre `ok` avant d'envoyer la suivante).
- `bCNC` (nécessite une adaptation, ce firmware n'étant pas GRBL —
  seul le sous-ensemble de commandes listé dans `GCODE_EXAMPLES.md`
  est supporté).
- Un simple terminal série (`screen`, `minicom`, `picocom`) pour des
  tests manuels commande par commande.

Exemple minimal en Python :

```python
import serial, time

ser = serial.Serial('/dev/ttyACM0', 115200, timeout=2)
time.sleep(2)  # laisser le temps au firmware de démarrer

lines = ["G21", "G90", "M3", "G1 X50 Y30 F600", "M5", "G1 X0 Y0 F800"]
for line in lines:
    ser.write((line + "\n").encode())
    while True:
        resp = ser.readline().decode().strip()
        if resp:
            print(resp)
        if resp == "ok" or resp.startswith("error"):
            break
```
