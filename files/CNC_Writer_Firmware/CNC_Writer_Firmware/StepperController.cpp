/*
 * ============================================================================
 *  StepperController.cpp
 * ============================================================================
 */

#include "StepperController.h"
#include "Config.h"
#include <AccelStepper.h>

namespace {

  // Mode HALF4WIRE : pilotage en demi-pas des moteurs 28BYJ-48.
  // ATTENTION à l'ordre des broches : AccelStepper attend la séquence
  // physique des bobines (1-3-2-4), qui NE correspond PAS à l'ordre
  // IN1/IN2/IN3/IN4 sérigraphié sur le driver ULN2003. On câble donc
  // ici (IN1, IN3, IN2, IN4).
  AccelStepper motorX(AccelStepper::HALF4WIRE, X_PIN_IN1, X_PIN_IN3, X_PIN_IN2, X_PIN_IN4);
  AccelStepper motorY(AccelStepper::HALF4WIRE, Y_PIN_IN1, Y_PIN_IN3, Y_PIN_IN2, Y_PIN_IN4);

  float currentSpeedX = 0.0f;
  float currentSpeedY = 0.0f;
}

namespace StepperController {

void begin() {
  reloadLimitsFromSettings();
  motorX.setCurrentPosition(0);
  motorY.setCurrentPosition(0);
}

void reloadLimitsFromSettings() {
  // On borne toujours aux capacités physiques absolues du moteur,
  // même si une valeur EEPROM corrompue/erronée dépassait ces limites.
  float maxX = min(settings.xMaxSpeed, (float)MOTOR_MAX_STEP_SPEED);
  float maxY = min(settings.yMaxSpeed, (float)MOTOR_MAX_STEP_SPEED);
  motorX.setMaxSpeed(maxX);
  motorY.setMaxSpeed(maxY);
}

void setSpeeds(float xStepsPerSec, float yStepsPerSec) {
  float maxX = min(settings.xMaxSpeed, (float)MOTOR_MAX_STEP_SPEED);
  float maxY = min(settings.yMaxSpeed, (float)MOTOR_MAX_STEP_SPEED);

  xStepsPerSec = constrain(xStepsPerSec, -maxX, maxX);
  yStepsPerSec = constrain(yStepsPerSec, -maxY, maxY);

  currentSpeedX = xStepsPerSec;
  currentSpeedY = yStepsPerSec;

  motorX.setSpeed(xStepsPerSec);
  motorY.setSpeed(yStepsPerSec);
}

bool runSpeed() {
  // AccelStepper::runSpeed() est NON-BLOQUANT : il regarde en interne
  // (via micros()) si le délai correspondant à la vitesse réglée est
  // écoulé, et émet au plus UN pas si c'est le cas. Aucun delay() n'est
  // utilisé nulle part dans ce module.
  bool movedX = motorX.runSpeed();
  bool movedY = motorY.runSpeed();

  // Micro délai additionnel de calibration fine (settings.microDelayUs),
  // appliqué de façon non bloquante en réduisant simplement la vitesse
  // effective déjà bornée ci-dessus : on ne fait rien de plus ici pour
  // ne jamais introduire de delay() ; le micro délai est pris en compte
  // en amont, dans MotionPlanner, lors du calcul de la vitesse cible.

  return movedX || movedY;
}

void stop() {
  setSpeeds(0.0f, 0.0f);
}

long getXPositionSteps() { return motorX.currentPosition(); }
long getYPositionSteps() { return motorY.currentPosition(); }

void setPositionSteps(long xSteps, long ySteps) {
  motorX.setCurrentPosition(xSteps);
  motorY.setCurrentPosition(ySteps);
}

float getXSpeed() { return currentSpeedX; }
float getYSpeed() { return currentSpeedY; }

} // namespace StepperController
