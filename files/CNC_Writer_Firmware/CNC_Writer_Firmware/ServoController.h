/*
 * ============================================================================
 *  ServoController.h
 * ----------------------------------------------------------------------------
 *  Pilotage du servo SG90 qui lève/baisse le stylo.
 *  Les angles PENUP / PENDOWN sont calibrables et stockés en EEPROM
 *  via Config::settings.servoUp / settings.servoDown.
 * ============================================================================
 */

#ifndef SERVO_CONTROLLER_H
#define SERVO_CONTROLLER_H

#include <Arduino.h>

namespace ServoController {

  // Initialise (attach) le servo et le place en position "stylo levé".
  void begin();

  // Lève le stylo (position settings.servoUp).
  void penUp();

  // Baisse le stylo (position settings.servoDown).
  void penDown();

  // true si le stylo est actuellement baissé.
  bool isDown();

  // Modifie les angles de calibration (utilisé par CAL / PENUP / PENDOWN).
  // Les valeurs sont bornées à [0, 180].
  void setUpAngle(uint8_t angle);
  void setDownAngle(uint8_t angle);

  // A appeler régulièrement depuis loop(). Le SG90 étant piloté en PWM
  // matériel par la librairie Servo, ce mouvement est déjà non bloquant ;
  // cette fonction est prévue pour une évolution future (mouvement
  // progressif amorti) et ne fait rien de coûteux aujourd'hui.
  void update();
}

#endif // SERVO_CONTROLLER_H
