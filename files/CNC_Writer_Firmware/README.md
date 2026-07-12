# CNC Writer Firmware

Firmware CNC **complet, open source, sans GRBL**, écrit en C++ pour Arduino IDE,
destiné à une CNC Writer (traceur à stylo 2 axes) construite avec :

- 1x Arduino Uno (ATmega328P)
- 2x moteur pas à pas 28BYJ-48 + driver ULN2003 (axes X et Y)
- 1x servo SG90 (levage/descente du stylo)
- Liaison USB série à 115200 bauds, compatible Linux
- Pilotage depuis n'importe quel émetteur G-code (script Python, bCNC adapté, `screen`, etc.)

## Contenu du dépôt

```
CNC_Writer_Firmware/
└── CNC_Writer_Firmware/       <- Sketch Arduino IDE (à ouvrir tel quel)
    ├── CNC_Writer_Firmware.ino
    ├── Config.h / Config.cpp
    ├── GCodeParser.h / GCodeParser.cpp
    ├── MotionPlanner.h / MotionPlanner.cpp
    ├── StepperController.h / StepperController.cpp
    ├── ServoController.h / ServoController.cpp
    ├── EEPROMManager.h / EEPROMManager.cpp
    └── SerialProtocol.h / SerialProtocol.cpp
docs/
├── ARCHITECTURE.md   <- UML simplifié, rôle de chaque classe, flux de données
├── INSTALLATION.md   <- câblage, dépendances, compilation, premier démarrage
├── CALIBRATION.md    <- guide pas à pas du menu CAL et des commandes SET/PENUP/PENDOWN
├── GCODE_EXAMPLES.md <- exemples de G-code prêts à l'emploi
└── TESTS.md          <- procédure de test complète (unitaire -> intégration)
```

## Caractéristiques principales

- **Aucune dépendance à GRBL** : interpréteur G-code et planificateur de
  mouvement développés spécifiquement pour ce matériel.
- **G-code supporté** : `G0 G1 G4 G20 G21 G28 G90 G91 G92`, `M3 M5`,
  paramètres `F X Y S`, commentaires, lignes vides, numéros de ligne (`N`),
  checksum (`*nn`).
- **Synchronisation parfaite X/Y** : un planificateur de mouvement calcule
  une rampe trapézoïdale (accélération / plateau / décélération) sur la
  distance vectorielle du déplacement, puis répartit la vitesse
  instantanée sur X et Y au prorata de leurs distances respectives
  (principe équivalent à un DDA/Bresenham "continu") : les deux moteurs
  partent et arrivent **toujours** exactement ensemble.
- **100% non bloquant** : aucun `delay()` n'est utilisé dans le code de
  pilotage ; tout repose sur des machines à états pilotées par `millis()`
  / `micros()`, mises à jour à chaque tour de `loop()`.
- **Calibration complète** via la commande série `CAL` (menu interactif)
  et les raccourcis `SET`, `PENUP`, `PENDOWN`.
- **Persistance EEPROM** : steps/mm, vitesses, accélérations, servo,
  dernière position, offsets.
- **Protocole série proche de GRBL** : réponses `ok` / `error: ...`,
  commande de statut `?`, `HELP`, `VERSION`, `RESET`, `INFO`, `$H`.
- **Optimisé mémoire** : pas d'objets `String`, uniquement des `char[]`,
  pour éviter la fragmentation de la SRAM limitée de l'Uno.

## Démarrage rapide

1. Câbler la machine selon [`docs/INSTALLATION.md`](docs/INSTALLATION.md).
2. Installer la librairie **AccelStepper** (Arduino Library Manager).
3. Ouvrir `CNC_Writer_Firmware/CNC_Writer_Firmware.ino` dans Arduino IDE,
   sélectionner "Arduino Uno", compiler et téléverser.
4. Ouvrir un moniteur série à 115200 bauds (ou `screen`/`minicom` sous Linux).
5. Calibrer la machine avec `CAL` (voir [`docs/CALIBRATION.md`](docs/CALIBRATION.md)).
6. Envoyer du G-code, par exemple `G1 X50 Y30 F600` (voir
   [`docs/GCODE_EXAMPLES.md`](docs/GCODE_EXAMPLES.md)).

## Licence

Projet destiné à un usage libre / open source par l'auteur du projet.
Aucune licence tierce n'est imposée par ce livrable ; ajoutez le fichier
`LICENSE` de votre choix (MIT, GPLv3, etc.) selon vos besoins.
