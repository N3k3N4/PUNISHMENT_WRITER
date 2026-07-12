# Procédure de tests

## 1. Tests de mise en service (sans mouvement)

| # | Test | Commande | Résultat attendu |
|---|------|----------|-------------------|
| 1 | Démarrage | (mise sous tension) | Bannière firmware + `ok` affichés |
| 2 | Version | `VERSION` | Nom, version, date de build, RAM libre |
| 3 | Config par défaut | `INFO` | Valeurs cohérentes avec `Config.h` |
| 4 | Statut initial | `?` | `<Idle,X:0.000,Y:0.000,...>` |
| 5 | Aide | `HELP` | Liste des commandes |

## 2. Tests du parser G-code

| # | Commande envoyée | Résultat attendu |
|---|--------------------|---------------------|
| 1 | (ligne vide) | `ok` |
| 2 | `; commentaire seul` | `ok` |
| 3 | `G1 X10 Y10 F600 (inline)` | `ok`, déplacement effectué |
| 4 | `N5 G1 X10 Y10 F600*XX` (checksum correct) | `ok` |
| 5 | `N5 G1 X10 Y10 F600*00` (checksum faux) | `error: CHECKSUM` |
| 6 | `G999` | `error: UNKNOWN COMMAND` |
| 7 | `M999` | `error: UNKNOWN COMMAND` |
| 8 | `G1 X99999 Y0 F600` (hors limites) | `error: LIMIT` |
| 9 | `G1 X10 Y10 F0` | `error: INVALID PARAMETER` (F doit être > 0) |

## 3. Tests de mouvement et de synchronisation

1. **Déplacement diagonal** : `G1 X100 Y40 F600`.
   - Observer visuellement : les deux moteurs doivent démarrer et
     s'arrêter **en même temps** (le stylo suit une ligne droite nette,
     sans "coude" ni décalage entre X et Y).
2. **Accélération/décélération** : envoyer un déplacement long
   (`G1 X200 Y0 F1000`) et vérifier à l'oreille/à l'œil une montée en
   vitesse progressive puis un ralentissement avant l'arrêt (pas de
   à-coup ni de décrochage moteur).
3. **Mode relatif** : séquence `G91` puis plusieurs `G1 X10 Y0 F500` :
   le stylo doit avancer par pas de 10 mm cumulés.
4. **G92** : déplacer puis `G92 X0 Y0`, puis `?` : la position affichée
   doit être `X:0.000 Y:0.000` sans qu'aucun mouteur n'ait bougé.
5. **Limites logicielles** : tenter un déplacement au-delà de
   `X_MAX`/`Y_MAX` : la commande doit être **refusée** (`error: LIMIT`)
   et **aucun mouvement** ne doit avoir lieu.
6. **G4 (dwell)** : `G4 P1000` doit introduire une pause d'environ 1
   seconde avant le prochain `ok`, sans bloquer la réception d'un `?`
   entretemps (le statut doit rester interrogeable pendant la pause).

## 4. Tests du servo (stylo)

1. `M3` doit abaisser le stylo à l'angle `settings.servoDown`.
2. `M5` doit lever le stylo à l'angle `settings.servoUp`.
3. `?` doit refléter l'état courant (`Pen:UP` / `Pen:DOWN`).

## 5. Tests de calibration

1. `SET X_STEPS_MM 125` puis `INFO` : la nouvelle valeur doit apparaître
   immédiatement.
2. `CAL` > `1` > entrer une nouvelle valeur : vérifier le retour au menu
   racine et la prise en compte de la valeur.
3. `CAL` > `5` (sauvegarde), couper puis rallumer l'alimentation,
   `INFO` : les valeurs modifiées doivent avoir survécu au redémarrage.
4. `CAL` > `6` (restauration usine) : les valeurs doivent revenir à
   celles de `Config.h`.

## 6. Tests de robustesse

1. Envoyer une ligne de plus de `SERIAL_BUFFER_SIZE` (96) caractères :
   le firmware ne doit ni planter ni corrompre la ligne suivante.
2. Envoyer plusieurs commandes très rapidement sans attendre `ok` :
   le firmware doit répondre `error: INVALID PARAMETER` aux commandes de
   mouvement reçues pendant qu'un mouvement est déjà en cours (voir
   `MotionPlanner::moveTo`), sans jamais planter.
3. `RESET` : le firmware doit redémarrer proprement (nouvelle bannière
   affichée) sans intervention physique.
4. Test d'endurance : enchaîner un programme G-code de plusieurs
   centaines de lignes (ex : dessin complexe) et vérifier l'absence de
   dérive de position cumulée (comparer position attendue vs mesurée en
   fin de programme).

## 7. Test de non-régression mémoire

- Vérifier avec `VERSION` (champ `FREE_RAM`) que la mémoire libre reste
  stable (ne décroît pas au fil du temps/des commandes), ce qui
  confirmerait l'absence de fuite mémoire ou de fragmentation
  (rappel : le firmware n'utilise volontairement aucun objet `String`).
