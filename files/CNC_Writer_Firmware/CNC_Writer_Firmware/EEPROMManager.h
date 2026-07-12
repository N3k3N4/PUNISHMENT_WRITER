/*
 * ============================================================================
 *  EEPROMManager.h
 * ----------------------------------------------------------------------------
 *  Sauvegarde / restauration de la structure MachineSettings dans l'EEPROM
 *  interne de l'ATmega328P (1024 octets).
 *
 *  Principe de validation : un octet "magic" (EEPROM_MAGIC_BYTE) est écrit
 *  en tête de la structure. Si, à la lecture, ce champ ne correspond pas
 *  (EEPROM vierge ou structure d'une version différente du firmware),
 *  les valeurs par défaut sont utilisées et sauvegardées immédiatement.
 * ============================================================================
 */

#ifndef EEPROM_MANAGER_H
#define EEPROM_MANAGER_H

#include "Config.h"

namespace EEPROMManager {

  // A appeler une fois dans setup(). Charge "settings" depuis l'EEPROM,
  // ou initialise + sauvegarde les valeurs par défaut si l'EEPROM est
  // vierge / invalide.
  void begin();

  // Sauvegarde l'intégralité de "settings" en EEPROM. Retourne true si OK.
  bool save();

  // Recharge "settings" depuis l'EEPROM. Retourne false si le magic byte
  // est invalide (dans ce cas "settings" n'est PAS modifié).
  bool load();

  // Réinitialise "settings" aux valeurs d'usine ET les sauvegarde en EEPROM.
  void restoreDefaults();

  // Sauvegarde rapide de la seule dernière position connue (appelée après
  // chaque mouvement terminé, pour reprise après coupure de courant).
  // Évite de réécrire toute la structure à chaque déplacement.
  void savePosition(float x, float y);
}

#endif // EEPROM_MANAGER_H
