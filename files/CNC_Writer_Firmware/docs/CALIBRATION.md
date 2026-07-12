# Guide de calibration

Toute la calibration se fait via le port série, à 115200 bauds.

## 1. Menu interactif `CAL`

Envoyer `CAL` affiche :

```
----- MENU DE CALIBRATION -----
1 - Calibration axe X (steps/mm)
2 - Calibration axe Y (steps/mm)
3 - Calibration servo (PENUP/PENDOWN)
4 - Calibration vitesse (vmax/accel/microdelai/attente)
5 - Sauvegarder EEPROM
6 - Restaurer parametres d'usine
7 - Quitter
>
```

Il suffit d'envoyer le chiffre du sous-menu souhaité, puis de répondre
aux invites qui s'affichent (une valeur par ligne). Le menu revient
automatiquement à la racine après chaque sous-réglage, sauf l'option
`7` qui referme le mode calibration (retour au mode G-code normal).

### 1 — Steps/mm axe X

Détermine combien de demi-pas moteur correspondent à 1 mm de déplacement
réel du stylo sur l'axe X. Méthode recommandée :

1. Tracer un déplacement connu, par ex. `G1 X100 F400` (avec la valeur
   par défaut ou une estimation).
2. Mesurer la distance réellement parcourue par le stylo (ex : 96 mm).
3. Nouvelle valeur = ancienne valeur × (100 / distance mesurée).
   Exemple : `120 × (100/96) ≈ 125`.
4. Répéter jusqu'à convergence (typiquement 2-3 itérations suffisent).

### 2 — Steps/mm axe Y

Identique à l'axe X, sur l'axe Y.

### 3 — Servo (PENUP / PENDOWN)

Le menu demande successivement l'angle "stylo levé" puis l'angle
"stylo baissé" (0-180°). Ajuster jusqu'à ce que :
- PENUP lève franchement la pointe du papier,
- PENDOWN pose le stylo avec une pression suffisante mais sans forcer
  sur le servo ni déformer le papier.

### 4 — Vitesse (vmax / accel / micro délai / temps d'attente)

Demande successivement :
1. Vitesse max X (demi-pas/s, plafonnée à 1000 par sécurité moteur)
2. Vitesse max Y
3. Accélération X (demi-pas/s²)
4. Accélération Y
5. Micro délai (µs) — délai supplémentaire injecté entre deux pas,
   utile pour ralentir finement un moteur proche de son décrochage
6. Temps d'attente (ms) — pause automatique après chaque mouvement
   terminé (utile pour laisser le stylo se stabiliser avant le prochain
   déplacement)

### 5 — Sauvegarder EEPROM

Écrit l'intégralité des paramètres courants (steps/mm, vitesses,
accélérations, servo, limites, offsets) en EEPROM. **Sans cette étape,
les réglages sont perdus au prochain redémarrage.**

### 6 — Restaurer les paramètres d'usine

Réinitialise tous les paramètres aux valeurs par défaut du firmware
(voir `Config.h`) et les sauvegarde immédiatement en EEPROM.

### 7 — Quitter

Referme le menu de calibration ; les lignes suivantes sont de nouveau
interprétées comme du G-code standard.

## 2. Raccourcis rapides (sans passer par `CAL`)

| Commande                  | Effet                                                        |
|----------------------------|---------------------------------------------------------------|
| `SET X_STEPS_MM 120`       | Règle et sauvegarde immédiatement les steps/mm de l'axe X    |
| `SET Y_STEPS_MM 118`       | Règle et sauvegarde immédiatement les steps/mm de l'axe Y    |
| `PENUP 65`                 | Règle et sauvegarde l'angle "stylo levé"                     |
| `PENDOWN 115`              | Règle et sauvegarde l'angle "stylo baissé"                   |
| `PENUP` (sans valeur)      | Lève le stylo immédiatement (sans changer la calibration)    |
| `PENDOWN` (sans valeur)    | Baisse le stylo immédiatement                                |
| `HOME X` / `HOME Y` / `HOME ALL` / `$H` | Définit l'origine machine (voir ci-dessous) |

## 3. Homing (`$H` / `HOME ...`)

Cette CNC Writer ne nécessite pas de capteurs de fin de course pour
fonctionner : le homing est **simulé** — la position courante de l'axe
concerné est simplement redéfinie comme étant l'origine (0). Positionnez
manuellement le stylo à l'endroit voulu avant d'envoyer `$H` ou
`HOME ALL`.

Le code est volontairement structuré pour accueillir de vrais capteurs
de fin de course plus tard : voir le commentaire dans
`MotionPlanner.cpp`, fonction `update()`, cas `HOMING`, qui indique
précisément où insérer la détection matérielle (une boucle de
déplacement lent avec lecture de `digitalRead()` sur la broche du
capteur, avant de figer la position à 0).

## 4. Vérification après calibration

- `INFO` : affiche l'intégralité de la configuration active.
- `?` : affiche la position courante, le mode (G90/G91), la vitesse et
  l'état du stylo — pratique pour vérifier en temps réel pendant un test.
