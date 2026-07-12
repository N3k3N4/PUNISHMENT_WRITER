/*
 * ============================================================================
 *  StepperController.h
 * ----------------------------------------------------------------------------
 *  Encapsule les deux moteurs 28BYJ-48 (pilotés via drivers ULN2003) à
 *  l'aide de la librairie AccelStepper, en mode HALF4WIRE (demi-pas,
 *  2048 demi-pas/tour avec le réducteur interne).
 *
 *  Ce module NE CONNAIT PAS le concept de "mouvement G-code" : il expose
 *  uniquement une interface bas niveau "vitesse signée par axe", et c'est
 *  MotionPlanner qui, à chaque itération, calcule et impose ces vitesses
 *  pour obtenir un déplacement interpolé et synchronisé (algorithme DDA
 *  + rampe trapézoïdale, voir MotionPlanner.cpp).
 * ============================================================================
 */

#ifndef STEPPER_CONTROLLER_H
#define STEPPER_CONTROLLER_H

#include <Arduino.h>

namespace StepperController {

  // Initialise les deux AccelStepper (broches, mode HALF4WIRE, vitesses/
  // accélérations issues de "settings").
  void begin();

  // Recharge les limites de vitesse/accélération courantes depuis "settings"
  // (à appeler après une calibration qui modifie xMaxSpeed/yMaxSpeed/etc.).
  void reloadLimitsFromSettings();

  // Impose une vitesse signée (demi-pas/s, signe = sens) à chaque axe.
  // Les valeurs sont bornées à settings.xMaxSpeed / settings.yMaxSpeed.
  void setSpeeds(float xStepsPerSec, float yStepsPerSec);

  // A appeler à CHAQUE itération de loop() (aucun delay() interne).
  // Fait avancer chaque moteur d'un pas si le temps imparti par la
  // vitesse courante (setSpeeds) est écoulé. Retourne true si au moins
  // un pas a été émis sur un des deux axes.
  bool runSpeed();

  // Arrêt immédiat (vitesse = 0 sur les deux axes).
  void stop();

  // Position courante, en demi-pas, depuis l'origine machine.
  long getXPositionSteps();
  long getYPositionSteps();

  // Force la position courante (utilisé pour G92, homing, restauration EEPROM).
  void setPositionSteps(long xSteps, long ySteps);

  // Vitesse instantanée courante de chaque axe (demi-pas/s, signée).
  float getXSpeed();
  float getYSpeed();
}

#endif // STEPPER_CONTROLLER_H
