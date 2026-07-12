# Exemples de G-code

## Commandes de base

```gcode
G21             ; unités en millimètres
G90             ; coordonnées absolues
M5              ; stylo levé (sécurité)
G1 X0 Y0 F600   ; retour à l'origine
```

## Tracer un carré 50x50 mm

```gcode
G21
G90
M5
G1 X0 Y0 F800     ; positionnement, stylo levé
M3                ; stylo baissé
G1 X50 Y0  F600
G1 X50 Y50 F600
G1 X0  Y50 F600
G1 X0  Y0  F600
M5                ; stylo levé en fin de tracé
```

## Déplacement relatif (G91)

```gcode
G21
G91               ; passe en coordonnées relatives
M3
G1 X10 Y0  F500   ; +10 mm en X
G1 X0  Y10 F500   ; +10 mm en Y
G1 X-10 Y0 F500   ; -10 mm en X
M5
G90               ; repasse en absolu
```

## Pause (G4) entre deux traits

```gcode
M3
G1 X20 Y20 F500
G4 P500           ; pause de 500 ms (P en millisecondes)
G1 X40 Y40 F500
M5
```

## Redéfinir l'origine courante (G92)

```gcode
G1 X10 Y10 F600   ; déplacement physique
G92 X0 Y0         ; la position actuelle DEVIENT l'origine (0,0)
                  ; aucun mouvement moteur n'est effectué par G92
```

## Ligne avec numéro et checksum (compatibilité générateurs standards)

```gcode
N10 G1 X10 Y10 F600*57
```
Le firmware vérifie le checksum (XOR de tous les octets avant `*`) et
répond `error: CHECKSUM` s'il ne correspond pas.

## Commentaires et lignes vides

```gcode
; ceci est un commentaire de fin de ligne, ignoré
G1 X10 Y10 F600 (ceci est un commentaire inline, ignoré)

G1 X20 Y20 F600
```

## Unités en pouces (G20)

```gcode
G20               ; unités en pouces pour les lignes suivantes
G1 X1 Y1 F5       ; déplacement de 1 pouce en X et Y (converti en mm en interne)
G21               ; retour aux millimètres
```

## Commandes utilitaires (hors G-code, envoyées telles quelles)

```
?                 -> affiche le statut machine
HELP              -> liste des commandes
VERSION           -> version du firmware
INFO              -> configuration complète
CAL               -> menu de calibration interactif
SET X_STEPS_MM 120
PENUP 65
PENDOWN 115
HOME ALL
```
