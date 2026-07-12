/*
 * ============================================================================
 *  SerialProtocol.h
 * ----------------------------------------------------------------------------
 *  Couche de communication série. Responsabilités :
 *   - lecture NON BLOQUANTE de Serial, caractère par caractère, avec
 *     accumulation dans un buffer jusqu'à une fin de ligne ;
 *   - traitement immédiat de la commande STATUS "?" (style GRBL, sans
 *     attendre de fin de ligne) ;
 *   - routage des lignes complètes soit vers GCodeParser (G-code standard),
 *     soit vers le gestionnaire de commandes "utilitaires" (CAL, SET,
 *     PENUP, PENDOWN, HOME, HELP, VERSION, RESET, INFO, $H) ;
 *   - le menu de calibration interactif (CAL) est lui-même une petite
 *     machine à états, pour rester non bloquant.
 * ============================================================================
 */

#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include <Arduino.h>

namespace SerialProtocol {

  void begin();

  // A appeler à chaque itération de loop(). Lit les caractères disponibles
  // sur Serial (sans attendre / sans delay) et traite les lignes complètes.
  void update();
}

#endif // SERIAL_PROTOCOL_H
