# Architecture du firmware

## 1. Flux de traitement global

```
   ┌──────────────┐      ligne texte       ┌────────────────┐
   │   Serial     │ ─────────────────────▶ │ SerialProtocol │
   │ (USB 115200) │ ◀───────────────────── │  (non bloquant)│
   └──────────────┘   "ok" / "error: ..."   └────────┬───────┘
                                                       │ ligne G-code
                                                       │ (hors commandes
                                                       │  utilitaires)
                                                       ▼
                                             ┌────────────────┐
                                             │  GCodeParser   │
                                             │ (tokenizer +   │
                                             │  dispatch G/M) │
                                             └────────┬───────┘
                                                       │ moveTo(x,y,F,rel)
                                                       │ dwell(ms) / homeAxis()
                                                       ▼
                                             ┌────────────────┐
                                             │ MotionPlanner  │
                                             │ (rampe trapèze │
                                             │  + DDA continu)│
                                             └───┬────────┬───┘
                                    setSpeeds()  │        │ penUp()/penDown()
                                                 ▼        ▼
                                   ┌──────────────────┐ ┌──────────────────┐
                                   │StepperController │ │ ServoController  │
                                   │ (2x AccelStepper) │ │   (SG90)         │
                                   └──────────────────┘ └──────────────────┘

   EEPROMManager <──────────────────────────────────────────┘
   (lecture au démarrage, sauvegarde après chaque mouvement / calibration)
```

Chaque flèche descendante représente un appel de fonction ; il n'y a
**aucune boucle bloquante** nulle part dans ce flux. Le fichier
`CNC_Writer_Firmware.ino` se contente d'appeler, à chaque tour de
`loop()` :

```cpp
SerialProtocol::update();   // lit les caractères disponibles, sans attendre
MotionPlanner::update();    // fait avancer le mouvement en cours d'un pas
ServoController::update();  // réservé pour extension future
```

## 2. Rôle de chaque module (équivalent "classe")

| Module (namespace)   | Responsabilité                                                                 |
|-----------------------|---------------------------------------------------------------------------------|
| `Config`              | Constantes de brochage, valeurs par défaut, structure `MachineSettings` (image EEPROM). Aucune logique, uniquement des données. |
| `EEPROMManager`       | Sérialisation/désérialisation de `MachineSettings` vers/depuis l'EEPROM interne, avec octet de validation ("magic byte"). |
| `ServoController`     | Pilotage du SG90 (angles PENUP/PENDOWN calibrables), état "stylo levé/baissé". |
| `StepperController`   | Encapsule 2 objets `AccelStepper` (mode `HALF4WIRE`). N'a aucune notion de "trajectoire" : reçoit juste une consigne de vitesse signée par axe et exécute `runSpeed()` (pas de `delay()`, timing géré par `micros()` en interne à AccelStepper). |
| `MotionPlanner`       | Le cœur temps réel. Convertit mm → pas, calcule la rampe trapézoïdale sur la distance vectorielle du déplacement, répartit la vitesse instantanée sur X/Y au prorata des distances (voir §3), gère G90/G91/G92, les limites logicielles, le dwell (G4) et le homing simulé. |
| `GCodeParser`         | Tokenizer + dispatcher G-code : extrait les mots (lettre + valeur), gère commentaires/checksum/numéros de ligne, traduit chaque commande reconnue en appel à `MotionPlanner` / `ServoController`, écrit `ok`/`error` sur le port série. |
| `SerialProtocol`      | Réception non bloquante caractère par caractère, découpage en lignes, routage vers les commandes utilitaires (`CAL`, `SET`, `PENUP`, `PENDOWN`, `HOME`, `HELP`, `VERSION`, `RESET`, `INFO`, `$H`, `?`) ou vers `GCodeParser` pour le G-code standard. Contient la machine à états du menu de calibration interactif. |

## 3. Algorithme de synchronisation X/Y (équivalent DDA/Bresenham)

Pour une commande `G1 X100 Y40 F600` :

1. `MotionPlanner` calcule le vecteur déplacement `(dx, dy)` en mm et sa
   norme `D = sqrt(dx² + dy²)`.
2. Un profil de vitesse **trapézoïdal** est calculé sur cette distance `D`
   (accélération → plateau → décélération), borné par les vitesses et
   accélérations maximales calibrées de chaque axe (converties en
   contrainte sur la vitesse vectorielle via les ratios `|dx|/D` et
   `|dy|/D`).
3. À chaque appel de `MotionPlanner::update()` (donc à chaque tour de
   `loop()`), la vitesse instantanée `v` est recalculée **à partir de la
   distance déjà parcourue** (et non du temps écoulé), ce qui rend le
   profil insensible à la gigue de la boucle principale.
4. Cette vitesse scalaire est projetée sur chaque axe :
   `vx = v * dx/D`, `vy = v * dy/D`, puis convertie en pas/seconde via
   `steps_per_mm` et envoyée à `StepperController::setSpeeds()`.

Comme `vx` et `vy` sont **toujours** dans le même rapport `dx/dy` que la
distance restante, les deux moteurs démarrent ensemble, accélèrent
ensemble, et atteignent leur cible au même instant — exactement le
comportement recherché par un algorithme de Bresenham/DDA, mais formulé
en continu (vitesses) plutôt qu'en pas discrets, ce qui s'adapte
naturellement à la rampe d'accélération demandée.

## 4. Pourquoi pas `MultiStepper` d'AccelStepper ?

La librairie AccelStepper fournit une classe `MultiStepper` qui
synchronise plusieurs axes, mais **uniquement à vitesse constante**
(pas de rampe d'accélération/décélération pour les mouvements
synchronisés). Comme le cahier des charges impose une gestion complète
de l'accélération/décélération, `MotionPlanner` implémente son propre
calcul de rampe et pilote directement chaque `AccelStepper` en mode
"vitesse" (`setSpeed()` + `runSpeed()`), en recalculant la vitesse cible
de chaque axe à chaque itération. `AccelStepper` reste utilisé (comme
demandé) pour la génération des impulsions de pas elle-même.
