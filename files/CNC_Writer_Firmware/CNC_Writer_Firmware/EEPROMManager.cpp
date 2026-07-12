/*
 * ============================================================================
 *  EEPROMManager.cpp
 * ============================================================================
 */

#include "EEPROMManager.h"
#include <EEPROM.h>

namespace {
  const int SETTINGS_ADDRESS = 0; // adresse de base dans l'EEPROM
}

namespace EEPROMManager {

void begin() {
  if (!load()) {
    // EEPROM vierge ou incompatible : on repart sur des bases saines.
    Config_LoadDefaults();
    save();
  }
}

bool load() {
  MachineSettings tmp;
  EEPROM.get(SETTINGS_ADDRESS, tmp);

  if (tmp.magic != EEPROM_MAGIC_BYTE) {
    return false; // rien de valide en mémoire
  }

  settings = tmp;
  return true;
}

bool save() {
  settings.magic = EEPROM_MAGIC_BYTE;
  EEPROM.put(SETTINGS_ADDRESS, settings);
  return true;
}

void restoreDefaults() {
  Config_LoadDefaults();
  save();
}

void savePosition(float x, float y) {
  settings.lastX = x;
  settings.lastY = y;
  // EEPROM.put() n'écrit réellement que les octets qui ont changé
  // (comportement natif d'EEPROM.update() utilisé en interne par .put()),
  // donc cet appel est peu coûteux en usure de l'EEPROM.
  EEPROM.put(SETTINGS_ADDRESS, settings);
}

} // namespace EEPROMManager
