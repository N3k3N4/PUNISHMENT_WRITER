/*
 * ============================================================================
 *  ServoController.cpp
 * ============================================================================
 */

#include "ServoController.h"
#include "Config.h"
#include <Servo.h>

namespace {
  Servo penServo;
  bool  penIsDown = false;
}

namespace ServoController {

void begin() {
  penServo.attach(SERVO_PIN);
  penUp(); // sécurité : on démarre toujours stylo levé
}

void penUp() {
  penServo.write(settings.servoUp);
  penIsDown = false;
}

void penDown() {
  penServo.write(settings.servoDown);
  penIsDown = true;
}

bool isDown() {
  return penIsDown;
}

void setUpAngle(uint8_t angle) {
  if (angle > 180) angle = 180;
  settings.servoUp = angle;
}

void setDownAngle(uint8_t angle) {
  if (angle > 180) angle = 180;
  settings.servoDown = angle;
}

void update() {
  // Réservé pour une future rampe de mouvement progressive.
  // Le SG90 via la librairie Servo ne bloque jamais le loop() : rien à faire ici.
}

} // namespace ServoController
