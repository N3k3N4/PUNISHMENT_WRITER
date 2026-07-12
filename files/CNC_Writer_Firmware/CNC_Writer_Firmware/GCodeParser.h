/*
 * ============================================================================
 *  GCodeParser.h
 * ----------------------------------------------------------------------------
 *  Interpréteur G-code minimaliste mais complet pour les besoins d'une
 *  CNC Writer 2 axes + stylo.
 *
 *  Codes supportés : G0 G1 G4 G20 G21 G28 G90 G91 G92, M3 M5,
 *  paramètres F X Y S, numéros de ligne (Nxx), checksum (*nn),
 *  commentaires ';' et '(...)', lignes vides.
 *
 *  Ce module NE FAIT AUCUN accès Serial lui-même : on lui passe une ligne
 *  déjà extraite (char*) par SerialProtocol, et il retourne un statut à
 *  écrire sur le port série ("ok" / "error ...").
 * ============================================================================
 */

#ifndef GCODE_PARSER_H
#define GCODE_PARSER_H

#include <Arduino.h>

namespace GCodeParser {

  // Traite une ligne de G-code déjà reçue (terminée par '\0', SANS le
  // retour à la ligne). Ecrit directement la réponse ("ok"/"error ...")
  // sur Serial. Retourne false si la commande a été refusée (checksum
  // invalide, machine occupée, paramètre invalide, hors limites...).
  bool processLine(char* line);
}

#endif // GCODE_PARSER_H
