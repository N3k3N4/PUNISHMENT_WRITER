/*
 * ============================================================================
 *  GCodeParser.cpp
 * ============================================================================
 */

#include "GCodeParser.h"
#include "Config.h"
#include "MotionPlanner.h"
#include "ServoController.h"
#include <string.h>
#include <stdlib.h>

namespace {
  bool inchMode = false; // G20 (pouces) / G21 (mm, défaut)

  // Retire les commentaires ';...' et '(...)' en les remplaçant par des
  // terminateurs / espaces, directement dans le buffer (modification en place).
  void stripComments(char* line) {
    bool inParens = false;
    for (char* p = line; *p; p++) {
      if (*p == '(') { inParens = true; *p = ' '; continue; }
      if (*p == ')') { inParens = false; *p = ' '; continue; }
      if (inParens) { *p = ' '; continue; }
      if (*p == ';') { *p = '\0'; break; }
    }
  }

  // Valide et retire le checksum "*nn" en fin de ligne (protocole proche
  // de GRBL). Retourne false si un checksum est présent mais invalide.
  bool validateAndStripChecksum(char* line) {
    char* star = strchr(line, '*');
    if (!star) return true; // pas de checksum : accepté (checksum optionnel)

    int expected = atoi(star + 1);
    uint8_t computed = 0;
    for (char* p = line; p < star; p++) {
      computed ^= (uint8_t)(*p);
    }
    *star = '\0'; // on tronque le checksum du buffer utile

    return (computed == expected);
  }

  // Retire un numéro de ligne "Nxx" en tête (après suppression des
  // espaces initiaux). Il est simplement ignoré : le firmware ne
  // vérifie pas la continuité de séquence, mais l'accepte pour la
  // compatibilité avec les générateurs de G-code standards.
  void stripLineNumber(char*& p) {
    while (*p == ' ') p++;
    if (*p == 'N' || *p == 'n') {
      p++;
      while (isDigit(*p)) p++;
    }
  }

  // Cherche un mot "LETTRE valeur" (ex: X100.5) dans la ligne et renvoie
  // sa valeur numérique. Retourne true si trouvé.
  bool findValue(const char* line, char letter, float* outValue) {
    for (const char* p = line; *p; p++) {
      if (toupper(*p) == letter) {
        // Vérifie que ce n'est pas une lettre isolée sans valeur (ex: un
        // mot G/M déjà consommé) : on exige un chiffre, un point ou un
        // signe juste après.
        const char* v = p + 1;
        if (isDigit(*v) || *v == '-' || *v == '+' || *v == '.') {
          *outValue = atof(v);
          return true;
        }
      }
    }
    return false;
  }

  float toMm(float value) {
    return inchMode ? (value * 25.4f) : value;
  }

  void sendOk() {
    Serial.println(F("ok"));
  }

  void sendError(const __FlashStringHelper* msg) {
    Serial.print(F("error: "));
    Serial.println(msg);
  }
}

namespace GCodeParser {

bool processLine(char* line) {
  // Ligne vide : simplement acquittée (comportement standard GRBL-like).
  char* trimmed = line;
  while (*trimmed == ' ' || *trimmed == '\t') trimmed++;
  if (*trimmed == '\0') {
    sendOk();
    return true;
  }

  if (!validateAndStripChecksum(line)) {
    sendError(F("CHECKSUM"));
    return false;
  }

  stripComments(line);
  stripLineNumber(trimmed);

  // Ligne devenue vide après suppression du numéro de ligne / commentaire.
  while (*trimmed == ' ') trimmed++;
  if (*trimmed == '\0') {
    sendOk();
    return true;
  }

  float value;

  // ---------------------------------------------------------------------
  //  Codes M (actionneurs)
  // ---------------------------------------------------------------------
  if (findValue(trimmed, 'M', &value)) {
    int code = (int)value;
    switch (code) {
      case 3: // M3 : abaisse le stylo (équivalent "outil actif")
        ServoController::penDown();
        sendOk();
        return true;
      case 5: // M5 : lève le stylo (équivalent "outil arrêté")
        ServoController::penUp();
        sendOk();
        return true;
      default:
        sendError(F("UNKNOWN COMMAND"));
        return false;
    }
  }

  // ---------------------------------------------------------------------
  //  Codes G (déplacements et modes)
  // ---------------------------------------------------------------------
  if (findValue(trimmed, 'G', &value)) {
    int code = (int)value;

    switch (code) {

      case 0: // G0 : déplacement rapide -> traité comme G1 à vitesse max
      case 1: { // G1 : interpolation linéaire
        float xVal, yVal, fVal;
        bool hasX = findValue(trimmed, 'X', &xVal);
        bool hasY = findValue(trimmed, 'Y', &yVal);
        bool hasF = findValue(trimmed, 'F', &fVal);

        static float lastFeed = 600.0f; // mm/min, mémorisé entre lignes (G1)
        if (hasF) lastFeed = fVal;

        // G0 (rapide) : le firmware ne connaît pas de vitesse "rapide"
        // matérielle distincte sur des 28BYJ-48 ; on utilise une vitesse
        // généreuse qui sera de toute façon bornée par MotionPlanner aux
        // capacités réelles des moteurs (settings.xMaxSpeed/yMaxSpeed).
        const float RAPID_FEED_MM_MIN = 6000.0f;
        float feed = (code == 0) ? RAPID_FEED_MM_MIN : lastFeed;

        if (!hasX && !hasY) {
          // G1/G0 sans X ni Y : on considère juste que la vitesse F est
          // mémorisée pour la prochaine commande de déplacement.
          sendOk();
          return true;
        }

        float xMm = hasX ? toMm(xVal) : 0.0f;
        float yMm = hasY ? toMm(yVal) : 0.0f;

        bool relative = !MotionPlanner::isAbsoluteMode();

        // En mode absolu, un axe non spécifié doit rester à sa position
        // courante : on le fixe donc explicitement à la position actuelle.
        if (!relative) {
          if (!hasX) xMm = MotionPlanner::getX();
          if (!hasY) yMm = MotionPlanner::getY();
        } else {
          // En relatif, un axe non spécifié correspond à un delta nul.
          if (!hasX) xMm = 0.0f;
          if (!hasY) yMm = 0.0f;
        }

        ErrorCode err = MotionPlanner::moveTo(xMm, yMm, feed, relative);
        switch (err) {
          case ErrorCode::OK: sendOk(); return true;
          case ErrorCode::ERROR_LIMIT: sendError(F("LIMIT")); return false;
          case ErrorCode::ERROR_INVALID_PARAMETER: sendError(F("INVALID PARAMETER")); return false;
          default: sendError(F("OUT OF RANGE")); return false;
        }
      }

      case 4: { // G4 : pause (dwell). Paramètre P en millisecondes ou S en secondes.
        float pVal, sVal;
        unsigned long ms = 0;
        if (findValue(trimmed, 'P', &pVal)) ms = (unsigned long)pVal;
        else if (findValue(trimmed, 'S', &sVal)) ms = (unsigned long)(sVal * 1000.0f);
        MotionPlanner::dwell(ms);
        sendOk();
        return true;
      }

      case 20: // G20 : unités en pouces
        inchMode = true;
        sendOk();
        return true;

      case 21: // G21 : unités en millimètres (défaut)
        inchMode = false;
        sendOk();
        return true;

      case 28: // G28 : retour à l'origine machine (équivalent HOME ALL)
        MotionPlanner::homeAxis('A');
        sendOk();
        return true;

      case 90: // G90 : coordonnées absolues
        MotionPlanner::setAbsoluteMode(true);
        sendOk();
        return true;

      case 91: // G91 : coordonnées relatives
        MotionPlanner::setAbsoluteMode(false);
        sendOk();
        return true;

      case 92: { // G92 : redéfinit l'origine courante sans déplacement
        float xVal, yVal;
        bool hasX = findValue(trimmed, 'X', &xVal);
        bool hasY = findValue(trimmed, 'Y', &yVal);
        float xMm = hasX ? toMm(xVal) : MotionPlanner::getX();
        float yMm = hasY ? toMm(yVal) : MotionPlanner::getY();
        MotionPlanner::setPosition(xMm, yMm);
        sendOk();
        return true;
      }

      default:
        // Le parser ignore proprement toute commande G inconnue.
        sendError(F("UNKNOWN COMMAND"));
        return false;
    }
  }

  // Aucune lettre G ou M reconnue sur la ligne.
  sendError(F("UNKNOWN COMMAND"));
  return false;
}

} // namespace GCodeParser
