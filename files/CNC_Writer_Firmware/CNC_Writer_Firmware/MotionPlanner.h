/*
 * ============================================================================
 *  MotionPlanner.h
 * ----------------------------------------------------------------------------
 *  Coeur temps réel du firmware. Responsable :
 *   - de la conversion mm -> pas (steps/mm),
 *   - du calcul d'une rampe trapézoïdale (accélération / plateau /
 *     décélération) sur la DISTANCE VECTORIELLE du déplacement,
 *   - de la répartition proportionnelle de cette vitesse sur X et Y afin
 *     que les deux moteurs partent et arrivent EXACTEMENT ensemble
 *     (équivalent DDA : à chaque instant, vx = v(t)*dx/d, vy = v(t)*dy/d),
 *   - de la gestion des modes absolu (G90) / relatif (G91), de l'origine
 *     (G92), des limites logicielles, du homing simulé et du dwell (G4).
 *
 *  Aucune fonction ici ne bloque : tout est piloté par MotionPlanner::update(),
 *  appelée en boucle depuis loop(), qui avance l'état du mouvement en cours
 *  d'un pas de temps à chaque appel (machine à états + millis()/micros()).
 * ============================================================================
 */

#ifndef MOTION_PLANNER_H
#define MOTION_PLANNER_H

#include <Arduino.h>

enum class ErrorCode : uint8_t {
  OK = 0,
  ERROR_LIMIT,
  ERROR_HOMING,
  ERROR_INVALID_PARAMETER,
  ERROR_OUT_OF_RANGE
};

enum class PlannerState : uint8_t {
  IDLE,
  MOVING,
  DWELLING,
  HOMING
};

namespace MotionPlanner {

  void begin();

  // A appeler à chaque itération de loop(). Fait avancer le mouvement
  // en cours (ou ne fait rien si IDLE).
  void update();

  bool isMoving();
  bool isIdle();
  PlannerState getState();

  // Démarre un déplacement interpolé vers (xTargetMm, yTargetMm) à la
  // vitesse feedMmPerMin (F). Si relative == true, les coordonnées sont
  // des DELTAS par rapport à la position courante (G91), sinon ce sont
  // des coordonnées absolues (G90). Retourne immédiatement (non bloquant) ;
  // le mouvement progresse ensuite via update().
  ErrorCode moveTo(float xTargetMm, float yTargetMm, float feedMmPerMin, bool relative);

  // Démarre une temporisation non bloquante de "ms" millisecondes (G4).
  void dwell(unsigned long ms);

  // Homing simulé (aucun capteur de fin de course requis). Définit
  // simplement la position courante comme étant (0,0) pour les axes
  // demandés, après une temporisation symbolique représentant la
  // recherche du zéro machine. Le code est prévu pour être étendu
  // facilement avec de vrais capteurs (voir commentaires dans le .cpp).
  ErrorCode homeAxis(char axis); // 'X', 'Y' ou 'A' (ALL)

  // G90 / G91
  void setAbsoluteMode(bool absolute);
  bool isAbsoluteMode();

  // Position courante en mm (repère machine, offsets appliqués)
  float getX();
  float getY();

  // G92 : redéfinit la position courante SANS déplacer les moteurs.
  void setPosition(float xMm, float yMm);

  // Vérifie que (x,y) est dans les limites logicielles [0, xMaxLimit] /
  // [0, yMaxLimit]. Ne modifie rien, sert de garde-fou avant tout mouvement.
  ErrorCode checkLimits(float xMm, float yMm);

  // Vitesse d'avance courante réellement utilisée (mm/min), utile pour
  // la commande STATUS ("?").
  float getCurrentFeedRate();
}

#endif // MOTION_PLANNER_H
