/*
 * ============================================================================
 *  Config.cpp
 * ----------------------------------------------------------------------------
 *  Définit l'instance globale "settings" et la fonction de restauration
 *  des valeurs d'usine.
 * ============================================================================
 */

#include "Config.h"

// Instance globale (RAM) de la configuration machine active.
// Elle est chargée depuis l'EEPROM au démarrage par EEPROMManager::begin().
MachineSettings settings;

void Config_LoadDefaults() {
  settings.magic         = EEPROM_MAGIC_BYTE;

  settings.xStepsPerMm   = DEFAULT_X_STEPS_PER_MM;
  settings.yStepsPerMm   = DEFAULT_Y_STEPS_PER_MM;

  settings.xMaxSpeed     = DEFAULT_MAX_SPEED_X;
  settings.yMaxSpeed     = DEFAULT_MAX_SPEED_Y;
  settings.xAccel        = DEFAULT_ACCEL_X;
  settings.yAccel        = DEFAULT_ACCEL_Y;

  settings.servoUp       = DEFAULT_SERVO_UP;
  settings.servoDown     = DEFAULT_SERVO_DOWN;

  settings.xMaxLimit     = DEFAULT_X_MAX_MM;
  settings.yMaxLimit     = DEFAULT_Y_MAX_MM;

  settings.lastX         = 0.0f;
  settings.lastY         = 0.0f;

  settings.offsetX       = 0.0f;
  settings.offsetY       = 0.0f;

  settings.microDelayUs  = 0;
  settings.waitTimeMs    = 0;
}
