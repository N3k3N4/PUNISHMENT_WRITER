/*
 * ============================================================================
 *  CNC_Writer_Firmware.ino
 * ----------------------------------------------------------------------------
 *  Firmware CNC complet, open source, pour une CNC Writer (traceur à stylo)
 *  basée sur Arduino Uno, 2x 28BYJ-48 / ULN2003 et un servo SG90.
 *  N'utilise PAS GRBL : interpréteur G-code et planificateur de mouvement
 *  développés spécifiquement pour ce matériel (voir MotionPlanner.cpp).
 *
 *  Flux de traitement :
 *    Serial (SerialProtocol) -> Parser (GCodeParser)
 *        -> Planificateur (MotionPlanner) -> Contrôleurs (Stepper/Servo)
 *
 *  Architecture 100% non bloquante : setup() initialise tout, loop()
 *  appelle uniquement des fonctions "update()" qui avancent chacune leur
 *  propre machine à états sans jamais utiliser delay().
 * ============================================================================
 */

#include "Config.h"
#include "EEPROMManager.h"
#include "StepperController.h"
#include "ServoController.h"
#include "MotionPlanner.h"
#include "SerialProtocol.h"
#include <math.h>

void setup() {
  // 1) Configuration : chargement des paramètres (EEPROM ou valeurs d'usine).
  EEPROMManager::begin();

  // 2) Communication série.
  SerialProtocol::begin();

  // 3) Actionneurs.
  StepperController::begin();
  ServoController::begin();

  // 4) Planificateur de mouvement.
  MotionPlanner::begin();

  // 5) Reprise de la dernière position connue (persistance EEPROM).
  long xSteps = lround(settings.lastX * settings.xStepsPerMm);
  long ySteps = lround(settings.lastY * settings.yStepsPerMm);
  StepperController::setPositionSteps(xSteps, ySteps);

  Serial.println(F("========================================"));
  Serial.print(F("  ")); Serial.print(F(FIRMWARE_NAME));
  Serial.print(F(" v")); Serial.println(F(FIRMWARE_VERSION));
  Serial.println(F("  Pret. Tapez HELP pour la liste des commandes."));
  Serial.println(F("========================================"));
  Serial.println(F("ok"));
}

void loop() {
  // Chaque module avance sa propre machine à états d'un pas, sans jamais
  // bloquer l'exécution (aucun delay() dans tout le firmware).
  SerialProtocol::update();
  MotionPlanner::update();
  ServoController::update();
}
