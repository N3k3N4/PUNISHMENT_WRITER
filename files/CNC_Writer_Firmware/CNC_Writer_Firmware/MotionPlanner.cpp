/*
 * ============================================================================
 *  MotionPlanner.cpp
 * ----------------------------------------------------------------------------
 *  Voir MotionPlanner.h pour la description générale de l'algorithme.
 *
 *  Principe résumé (équivalent DDA / Bresenham "continu") :
 *    1) A chaque nouveau G1, on calcule la distance vectorielle D du
 *       déplacement (sqrt(dx^2+dy^2)) et un profil de vitesse trapézoïdal
 *       (accélération -> plateau -> décélération) le long de CETTE distance.
 *    2) A chaque tick de update(), on calcule la vitesse instantanée v(t)
 *       à partir de la distance déjà parcourue (formulation par distance,
 *       donc insensible à la gigue de la boucle loop()).
 *    3) Cette vitesse scalaire est projetée sur X et Y au prorata de
 *       dx/D et dy/D : vx = v*dx/D, vy = v*dy/D.
 *    4) Les deux moteurs reçoivent donc TOUJOURS un couple de vitesses
 *       cohérent qui les fait arriver EXACTEMENT au même instant, quelle
 *       que soit la diagonale, sans jamais se désynchroniser.
 * ============================================================================
 */

#include "MotionPlanner.h"
#include "Config.h"
#include "StepperController.h"
#include "EEPROMManager.h"
#include <math.h>

namespace {
  PlannerState state = PlannerState::IDLE;

  bool absoluteMode = true; // G90 par défaut

  // --- Mouvement en cours -----------------------------------------------
  float dxMm = 0, dyMm = 0;      // vecteur déplacement (mm)
  float distMm = 0;               // distance vectorielle (mm)
  float traveledMm = 0;           // distance déjà parcourue (mm)

  float peakVel = 0;              // vitesse de plateau (mm/s)
  float accelMmS2 = 0;            // accélération utilisée (mm/s^2)
  float accelDist = 0;            // distance de la phase d'accélération
  float decelStartDist = 0;       // distance à partir de laquelle on décélère

  long  startXsteps = 0, startYsteps = 0;
  long  targetXsteps = 0, targetYsteps = 0;

  unsigned long lastTickMicros = 0;
  float currentFeedRateMmMin = 0;

  const float MIN_VELOCITY_MM_S = 2.0f; // évite un plateau à vitesse quasi nulle

  // --- Dwell (G4 et pause post-mouvement) --------------------------------
  unsigned long dwellStart = 0;
  unsigned long dwellDurationMs = 0;

  // --- Homing simulé ------------------------------------------------------
  char homingAxis = 'A';
  unsigned long homingStart = 0;
  const unsigned long HOMING_DURATION_MS = 400; // délai symbolique de "recherche de zéro"

  // Position "brute" en mm d'un axe = position moteur (pas) / steps_per_mm
  float rawXmm() { return (float)StepperController::getXPositionSteps() / settings.xStepsPerMm; }
  float rawYmm() { return (float)StepperController::getYPositionSteps() / settings.yStepsPerMm; }

  // Vitesse max effective d'un axe (mm/s), en tenant compte du micro délai
  // additionnel de calibration fine (settings.microDelayUs).
  float effectiveMaxAxisSpeedMmS(float maxStepsPerSec, float stepsPerMm) {
    float stepsPerSec = maxStepsPerSec;
    if (settings.microDelayUs > 0) {
      float periodUs = 1000000.0f / maxStepsPerSec + settings.microDelayUs;
      stepsPerSec = 1000000.0f / periodUs;
    }
    return stepsPerSec / stepsPerMm;
  }

  void startDwell(unsigned long ms) {
    dwellStart = millis();
    dwellDurationMs = ms;
    state = PlannerState::DWELLING;
  }

  void finishMove() {
    // On force la position exacte (élimine toute dérive d'arrondi
    // accumulée pendant l'interpolation en virgule flottante).
    StepperController::setSpeeds(0, 0);
    StepperController::setPositionSteps(targetXsteps, targetYsteps);
    EEPROMManager::savePosition(rawXmm() + settings.offsetX, rawYmm() + settings.offsetY);

    if (settings.waitTimeMs > 0) {
      startDwell(settings.waitTimeMs);
    } else {
      state = PlannerState::IDLE;
    }
  }
}

namespace MotionPlanner {

void begin() {
  state = PlannerState::IDLE;
  absoluteMode = true;
}

bool isMoving() { return state == PlannerState::MOVING; }
bool isIdle()   { return state == PlannerState::IDLE; }
PlannerState getState() { return state; }

ErrorCode checkLimits(float xMm, float yMm) {
  if (xMm < 0 || xMm > settings.xMaxLimit) return ErrorCode::ERROR_LIMIT;
  if (yMm < 0 || yMm > settings.yMaxLimit) return ErrorCode::ERROR_LIMIT;
  return ErrorCode::OK;
}

ErrorCode moveTo(float xTargetMm, float yTargetMm, float feedMmPerMin, bool relative) {
  if (state != PlannerState::IDLE) {
    // Un G-code correctement séquencé attend le "ok" avant d'envoyer la
    // ligne suivante ; on protège quand même contre un envoi en rafale.
    return ErrorCode::ERROR_INVALID_PARAMETER;
  }

  float curX = getX();
  float curY = getY();

  float destX = relative ? (curX + xTargetMm) : xTargetMm;
  float destY = relative ? (curY + yTargetMm) : yTargetMm;

  ErrorCode limitCheck = checkLimits(destX, destY);
  if (limitCheck != ErrorCode::OK) return limitCheck;

  if (feedMmPerMin <= 0) return ErrorCode::ERROR_INVALID_PARAMETER;

  dxMm = destX - curX;
  dyMm = destY - curY;
  distMm = sqrt(dxMm * dxMm + dyMm * dyMm);

  startXsteps = StepperController::getXPositionSteps();
  startYsteps = StepperController::getYPositionSteps();
  targetXsteps = lround((destX - settings.offsetX) * settings.xStepsPerMm);
  targetYsteps = lround((destY - settings.offsetY) * settings.yStepsPerMm);

  if (distMm < 0.0005f) {
    // Déplacement nul (ex : G1 F600 sans X/Y, ou arrondi négligeable) :
    // on considère la commande terminée instantanément.
    return ErrorCode::OK;
  }

  // Ratios directionnels, utilisés pour répartir la vitesse scalaire
  // sur chaque axe (coeur de la synchronisation façon DDA).
  float ratioX = fabs(dxMm) / distMm;
  float ratioY = fabs(dyMm) / distMm;

  float xMaxMmS = effectiveMaxAxisSpeedMmS(settings.xMaxSpeed, settings.xStepsPerMm);
  float yMaxMmS = effectiveMaxAxisSpeedMmS(settings.yMaxSpeed, settings.yStepsPerMm);

  // Vitesse vectorielle max compatible avec les deux axes simultanément :
  // v tel que v*ratioX <= xMaxMmS ET v*ratioY <= yMaxMmS.
  float maxVelForMove = MOTOR_MAX_STEP_SPEED; // grande valeur initiale
  if (ratioX > 0.0001f) maxVelForMove = min(maxVelForMove, xMaxMmS / ratioX);
  if (ratioY > 0.0001f) maxVelForMove = min(maxVelForMove, yMaxMmS / ratioY);

  float xAccelMmS2 = settings.xAccel / settings.xStepsPerMm;
  float yAccelMmS2 = settings.yAccel / settings.yStepsPerMm;
  float maxAccelForMove = MOTOR_MAX_ACCEL;
  if (ratioX > 0.0001f) maxAccelForMove = min(maxAccelForMove, xAccelMmS2 / ratioX);
  if (ratioY > 0.0001f) maxAccelForMove = min(maxAccelForMove, yAccelMmS2 / ratioY);

  float requestedVel = feedMmPerMin / 60.0f;
  peakVel = min(requestedVel, maxVelForMove);
  accelMmS2 = maxAccelForMove;
  if (accelMmS2 < 1.0f) accelMmS2 = 1.0f; // garde-fou anti division par zéro

  currentFeedRateMmMin = peakVel * 60.0f;

  // Profil trapézoïdal : si la distance est trop courte pour atteindre
  // peakVel, on bascule en profil triangulaire (pic de vitesse plus bas).
  accelDist = (peakVel * peakVel) / (2.0f * accelMmS2);
  if (2.0f * accelDist >= distMm) {
    peakVel = sqrt(distMm * accelMmS2);
    accelDist = distMm / 2.0f;
    decelStartDist = distMm / 2.0f;
  } else {
    decelStartDist = distMm - accelDist;
  }

  traveledMm = 0;
  lastTickMicros = micros();
  state = PlannerState::MOVING;
  return ErrorCode::OK;
}

void dwell(unsigned long ms) {
  startDwell(ms);
}

ErrorCode homeAxis(char axis) {
  if (state != PlannerState::IDLE) return ErrorCode::ERROR_HOMING;
  axis = toupper(axis);
  if (axis != 'X' && axis != 'Y' && axis != 'A') return ErrorCode::ERROR_INVALID_PARAMETER;

  homingAxis = axis;
  homingStart = millis();
  state = PlannerState::HOMING;
  return ErrorCode::OK;
}

void setAbsoluteMode(bool absolute) { absoluteMode = absolute; }
bool isAbsoluteMode() { return absoluteMode; }

float getX() { return rawXmm() + settings.offsetX; }
float getY() { return rawYmm() + settings.offsetY; }

void setPosition(float xMm, float yMm) {
  // G92 : redéfinit la position logique SANS déplacer les moteurs.
  settings.offsetX = xMm - rawXmm();
  settings.offsetY = yMm - rawYmm();
}

float getCurrentFeedRate() { return currentFeedRateMmMin; }

void update() {
  switch (state) {

    case PlannerState::IDLE:
      return;

    case PlannerState::DWELLING:
      if (millis() - dwellStart >= dwellDurationMs) {
        state = PlannerState::IDLE;
      }
      return;

    case PlannerState::HOMING:
      if (millis() - homingStart >= HOMING_DURATION_MS) {
        // Homing simulé : aucun capteur de fin de course requis par défaut.
        // Pour brancher de vrais capteurs (interrupteurs), il suffit de
        // remplacer cette temporisation par une boucle qui avance l'axe
        // à vitesse lente via StepperController::setSpeeds() jusqu'à ce
        // que digitalRead(pinFinCourse) passe actif, puis d'appeler le
        // code ci-dessous pour définir le zéro.
        if (homingAxis == 'X' || homingAxis == 'A') {
          StepperController::setPositionSteps(0, StepperController::getYPositionSteps());
          settings.offsetX = 0;
        }
        if (homingAxis == 'Y' || homingAxis == 'A') {
          StepperController::setPositionSteps(StepperController::getXPositionSteps(), 0);
          settings.offsetY = 0;
        }
        state = PlannerState::IDLE;
      }
      return;

    case PlannerState::MOVING: {
      unsigned long now = micros();
      float dt = (now - lastTickMicros) / 1000000.0f;
      lastTickMicros = now;
      if (dt <= 0) return;
      if (dt > 0.05f) dt = 0.05f; // anti-saut si loop() a été retardée

      // Vitesse cible calculée à partir de la distance déjà parcourue
      // (formulation par distance : robuste face à la gigue de boucle).
      float v;
      if (traveledMm < accelDist) {
        v = sqrt(2.0f * accelMmS2 * traveledMm);
      } else if (traveledMm < decelStartDist) {
        v = peakVel;
      } else {
        float remaining = distMm - traveledMm;
        if (remaining < 0) remaining = 0;
        v = sqrt(2.0f * accelMmS2 * remaining);
      }
      if (v > peakVel) v = peakVel;
      if (v < MIN_VELOCITY_MM_S) v = MIN_VELOCITY_MM_S;

      traveledMm += v * dt;

      if (traveledMm >= distMm) {
        finishMove();
        return;
      }

      float vx = v * (dxMm / distMm);
      float vy = v * (dyMm / distMm);

      float xStepsPerSec = vx * settings.xStepsPerMm;
      float yStepsPerSec = vy * settings.yStepsPerMm;

      StepperController::setSpeeds(xStepsPerSec, yStepsPerSec);
      StepperController::runSpeed();
      return;
    }
  }
}

} // namespace MotionPlanner
