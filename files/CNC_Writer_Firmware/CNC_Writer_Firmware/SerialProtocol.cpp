/*
 * ============================================================================
 *  SerialProtocol.cpp
 * ============================================================================
 */

#include "SerialProtocol.h"
#include "Config.h"
#include "GCodeParser.h"
#include "MotionPlanner.h"
#include "StepperController.h"
#include "ServoController.h"
#include "EEPROMManager.h"
#include <avr/wdt.h>
#include <string.h>
#include <stdlib.h>

namespace {

  // --------------------------------------------------------------------
  //  Réception de ligne non bloquante
  // --------------------------------------------------------------------
  char    lineBuffer[SERIAL_BUFFER_SIZE];
  uint8_t lineIndex = 0;

  enum class Mode : uint8_t { NORMAL, CALIBRATION };
  Mode mode = Mode::NORMAL;

  enum class CalState : uint8_t {
    ROOT,
    X_STEPS, Y_STEPS,
    SERVO_UP, SERVO_DOWN,
    SPEED_XMAX, SPEED_YMAX, ACCEL_X, ACCEL_Y, MICRODELAY, WAITTIME
  };
  CalState calState = CalState::ROOT;

  // Déclaration anticipée (définie plus bas) : estimation de la SRAM libre.
  int freeMemory();

  // ---------------------------------------------------------------------
  //  Utilitaires d'impression
  // ---------------------------------------------------------------------
  void printCalMenu() {
    Serial.println(F("----- MENU DE CALIBRATION -----"));
    Serial.println(F("1 - Calibration axe X (steps/mm)"));
    Serial.println(F("2 - Calibration axe Y (steps/mm)"));
    Serial.println(F("3 - Calibration servo (PENUP/PENDOWN)"));
    Serial.println(F("4 - Calibration vitesse (vmax/accel/microdelai/attente)"));
    Serial.println(F("5 - Sauvegarder EEPROM"));
    Serial.println(F("6 - Restaurer parametres d'usine"));
    Serial.println(F("7 - Quitter"));
    Serial.print(F("> "));
  }

  void printStatus() {
    // Format inspiré de GRBL : <Etat,X,Y,Vitesse,Mode,Stylo>
    Serial.print(F("<"));
    Serial.print(MotionPlanner::isMoving() ? F("Run") : F("Idle"));
    Serial.print(F(",X:"));
    Serial.print(MotionPlanner::getX(), 3);
    Serial.print(F(",Y:"));
    Serial.print(MotionPlanner::getY(), 3);
    Serial.print(F(",F:"));
    Serial.print(MotionPlanner::getCurrentFeedRate(), 1);
    Serial.print(F(",Mode:"));
    Serial.print(MotionPlanner::isAbsoluteMode() ? F("G90") : F("G91"));
    Serial.print(F(",Pen:"));
    Serial.print(ServoController::isDown() ? F("DOWN") : F("UP"));
    Serial.println(F(">"));
  }

  void printHelp() {
    Serial.println(F("=== Commandes disponibles ==="));
    Serial.println(F("G-code : G0 G1 G4 G20 G21 G28 G90 G91 G92, M3 M5, X Y F S"));
    Serial.println(F("?            Statut machine"));
    Serial.println(F("HELP         Cette aide"));
    Serial.println(F("VERSION      Version du firmware"));
    Serial.println(F("RESET        Reinitialise le firmware"));
    Serial.println(F("INFO         Configuration complete"));
    Serial.println(F("CAL          Menu de calibration interactif"));
    Serial.println(F("SET X_STEPS_MM <val>   Regle les steps/mm de X"));
    Serial.println(F("SET Y_STEPS_MM <val>   Regle les steps/mm de Y"));
    Serial.println(F("PENUP <angle>          Regle l'angle stylo leve"));
    Serial.println(F("PENDOWN <angle>        Regle l'angle stylo baisse"));
    Serial.println(F("HOME X | HOME Y | HOME ALL | $H   Origine machine"));
  }

  void printVersion() {
    Serial.print(F("FIRMWARE:")); Serial.println(F(FIRMWARE_NAME));
    Serial.print(F("VERSION:"));  Serial.println(F(FIRMWARE_VERSION));
    Serial.print(F("BUILD:"));    Serial.println(F(FIRMWARE_BUILD_DATE));
    Serial.print(F("FREE_RAM:")); Serial.println(freeMemory());
  }

  void printInfo() {
    Serial.println(F("=== Configuration machine ==="));
    Serial.print(F("X steps/mm: ")); Serial.println(settings.xStepsPerMm, 2);
    Serial.print(F("Y steps/mm: ")); Serial.println(settings.yStepsPerMm, 2);
    Serial.print(F("X vitesse max: ")); Serial.print(settings.xMaxSpeed, 1); Serial.println(F(" steps/s"));
    Serial.print(F("Y vitesse max: ")); Serial.print(settings.yMaxSpeed, 1); Serial.println(F(" steps/s"));
    Serial.print(F("X acceleration: ")); Serial.print(settings.xAccel, 1); Serial.println(F(" steps/s^2"));
    Serial.print(F("Y acceleration: ")); Serial.print(settings.yAccel, 1); Serial.println(F(" steps/s^2"));
    Serial.print(F("Dimensions machine: ")); Serial.print(settings.xMaxLimit, 1);
    Serial.print(F(" x ")); Serial.print(settings.yMaxLimit, 1); Serial.println(F(" mm"));
    Serial.print(F("Servo UP: ")); Serial.println(settings.servoUp);
    Serial.print(F("Servo DOWN: ")); Serial.println(settings.servoDown);
    Serial.print(F("Micro delai: ")); Serial.print(settings.microDelayUs); Serial.println(F(" us"));
    Serial.print(F("Temps d'attente post-mouvement: ")); Serial.print(settings.waitTimeMs); Serial.println(F(" ms"));
    Serial.print(F("Position: X=")); Serial.print(MotionPlanner::getX(), 2);
    Serial.print(F(" Y=")); Serial.println(MotionPlanner::getY(), 2);
    Serial.print(F("Mode: ")); Serial.println(MotionPlanner::isAbsoluteMode() ? F("G90 (absolu)") : F("G91 (relatif)"));
    Serial.print(F("Stylo: ")); Serial.println(ServoController::isDown() ? F("BAISSE") : F("LEVE"));
  }

  // Estimation grossière de la mémoire SRAM libre (utile pour VERSION).
  int freeMemory() {
    extern int __heap_start, *__brkval;
    int v;
    return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
  }

  void doSoftwareReset() {
    Serial.println(F("Reinitialisation..."));
    Serial.flush();
    wdt_enable(WDTO_15MS);
    for (;;) { /* attend le reset matériel par le watchdog */ }
  }

  // ---------------------------------------------------------------------
  //  Traitement des commandes "utilitaires" (hors G-code standard)
  // ---------------------------------------------------------------------

  // Retourne true si la ligne a été reconnue et traitée comme commande
  // utilitaire (donc ne doit PAS être transmise au parser G-code).
  bool handleUtilityCommand(char* line) {
    // Normalisation : on travaille sur une version majuscule pour la
    // reconnaissance des mots-clés, mais on garde "line" original pour
    // les valeurs numériques (les nombres ne sont pas sensibles à la casse).
    char upper[SERIAL_BUFFER_SIZE];
    strncpy(upper, line, SERIAL_BUFFER_SIZE - 1);
    upper[SERIAL_BUFFER_SIZE - 1] = '\0';
    for (char* p = upper; *p; p++) *p = toupper(*p);

    // Retire les espaces de tête pour les comparaisons.
    char* u = upper;
    while (*u == ' ') u++;

    if (strcmp(u, "CAL") == 0) {
      mode = Mode::CALIBRATION;
      calState = CalState::ROOT;
      printCalMenu();
      return true;
    }

    if (strcmp(u, "HELP") == 0) { printHelp(); return true; }
    if (strcmp(u, "VERSION") == 0) { printVersion(); return true; }
    if (strcmp(u, "RESET") == 0) { doSoftwareReset(); return true; }
    if (strcmp(u, "INFO") == 0) { printInfo(); return true; }

    if (strcmp(u, "$H") == 0 || strcmp(u, "HOME ALL") == 0) {
      MotionPlanner::homeAxis('A');
      Serial.println(F("ok"));
      return true;
    }
    if (strcmp(u, "HOME X") == 0) { MotionPlanner::homeAxis('X'); Serial.println(F("ok")); return true; }
    if (strcmp(u, "HOME Y") == 0) { MotionPlanner::homeAxis('Y'); Serial.println(F("ok")); return true; }

    if (strncmp(u, "SET X_STEPS_MM", 14) == 0) {
      // Extraction robuste : on cherche directement le dernier nombre de la ligne.
      char* p = line + strlen(line);
      while (p > line && !(isDigit(*(p - 1)) || *(p - 1) == '.')) p--;
      char* start = p;
      while (start > line && (isDigit(*(start - 1)) || *(start - 1) == '.' || *(start - 1) == '-')) start--;
      float val = atof(start);
      if (val > 0) {
        settings.xStepsPerMm = val;
        Serial.print(F("X_STEPS_MM = ")); Serial.println(val, 3);
        EEPROMManager::save();
        Serial.println(F("ok"));
      } else {
        Serial.println(F("error: INVALID PARAMETER"));
      }
      return true;
    }

    if (strncmp(u, "SET Y_STEPS_MM", 14) == 0) {
      char* p = line + strlen(line);
      while (p > line && !(isDigit(*(p - 1)) || *(p - 1) == '.')) p--;
      char* start = p;
      while (start > line && (isDigit(*(start - 1)) || *(start - 1) == '.' || *(start - 1) == '-')) start--;
      float val = atof(start);
      if (val > 0) {
        settings.yStepsPerMm = val;
        Serial.print(F("Y_STEPS_MM = ")); Serial.println(val, 3);
        EEPROMManager::save();
        Serial.println(F("ok"));
      } else {
        Serial.println(F("error: INVALID PARAMETER"));
      }
      return true;
    }

    if (strncmp(u, "PENUP", 5) == 0) {
      char* p = u + 5;
      while (*p == ' ') p++;
      if (isDigit(*p)) {
        int angle = atoi(p);
        ServoController::setUpAngle(angle);
        EEPROMManager::save();
        Serial.print(F("PENUP = ")); Serial.println(angle);
      } else {
        ServoController::penUp();
      }
      Serial.println(F("ok"));
      return true;
    }

    if (strncmp(u, "PENDOWN", 7) == 0) {
      char* p = u + 7;
      while (*p == ' ') p++;
      if (isDigit(*p)) {
        int angle = atoi(p);
        ServoController::setDownAngle(angle);
        EEPROMManager::save();
        Serial.print(F("PENDOWN = ")); Serial.println(angle);
      } else {
        ServoController::penDown();
      }
      Serial.println(F("ok"));
      return true;
    }

    return false; // pas une commande utilitaire : sera transmise au GCodeParser
  }

  // ---------------------------------------------------------------------
  //  Machine à états du menu de calibration
  // ---------------------------------------------------------------------
  void handleCalibrationLine(char* line) {
    while (*line == ' ') line++;

    switch (calState) {

      case CalState::ROOT: {
        int choice = atoi(line);
        switch (choice) {
          case 1:
            Serial.print(F("Valeur actuelle X steps/mm = ")); Serial.println(settings.xStepsPerMm, 2);
            Serial.print(F("Nouvelle valeur X steps/mm : "));
            calState = CalState::X_STEPS;
            break;
          case 2:
            Serial.print(F("Valeur actuelle Y steps/mm = ")); Serial.println(settings.yStepsPerMm, 2);
            Serial.print(F("Nouvelle valeur Y steps/mm : "));
            calState = CalState::Y_STEPS;
            break;
          case 3:
            Serial.print(F("Angle PENUP actuel = ")); Serial.println(settings.servoUp);
            Serial.print(F("Nouvel angle PENUP (0-180) : "));
            calState = CalState::SERVO_UP;
            break;
          case 4:
            Serial.print(F("Vitesse max X actuelle = ")); Serial.print(settings.xMaxSpeed, 1); Serial.println(F(" steps/s"));
            Serial.print(F("Nouvelle vitesse max X : "));
            calState = CalState::SPEED_XMAX;
            break;
          case 5:
            EEPROMManager::save();
            Serial.println(F("Parametres sauvegardes en EEPROM."));
            printCalMenu();
            calState = CalState::ROOT;
            break;
          case 6:
            EEPROMManager::restoreDefaults();
            StepperController::reloadLimitsFromSettings();
            Serial.println(F("Parametres d'usine restaures."));
            printCalMenu();
            calState = CalState::ROOT;
            break;
          case 7:
            Serial.println(F("Sortie du menu de calibration."));
            mode = Mode::NORMAL;
            break;
          default:
            Serial.println(F("Choix invalide."));
            printCalMenu();
            break;
        }
        return;
      }

      case CalState::X_STEPS: {
        float val = atof(line);
        if (val > 0) { settings.xStepsPerMm = val; Serial.print(F("OK -> ")); Serial.println(val, 3); }
        else Serial.println(F("Valeur invalide."));
        printCalMenu();
        calState = CalState::ROOT;
        return;
      }

      case CalState::Y_STEPS: {
        float val = atof(line);
        if (val > 0) { settings.yStepsPerMm = val; Serial.print(F("OK -> ")); Serial.println(val, 3); }
        else Serial.println(F("Valeur invalide."));
        printCalMenu();
        calState = CalState::ROOT;
        return;
      }

      case CalState::SERVO_UP: {
        int val = atoi(line);
        ServoController::setUpAngle(val);
        Serial.print(F("PENUP = ")); Serial.println(val);
        Serial.print(F("Angle PENDOWN actuel = ")); Serial.println(settings.servoDown);
        Serial.print(F("Nouvel angle PENDOWN (0-180) : "));
        calState = CalState::SERVO_DOWN;
        return;
      }

      case CalState::SERVO_DOWN: {
        int val = atoi(line);
        ServoController::setDownAngle(val);
        Serial.print(F("PENDOWN = ")); Serial.println(val);
        printCalMenu();
        calState = CalState::ROOT;
        return;
      }

      case CalState::SPEED_XMAX: {
        float val = atof(line);
        if (val > 0) settings.xMaxSpeed = min(val, (float)MOTOR_MAX_STEP_SPEED);
        Serial.print(F("X max speed = ")); Serial.print(settings.xMaxSpeed, 1); Serial.println(F(" steps/s"));
        Serial.print(F("Vitesse max Y actuelle = ")); Serial.print(settings.yMaxSpeed, 1); Serial.println(F(" steps/s"));
        Serial.print(F("Nouvelle vitesse max Y : "));
        calState = CalState::SPEED_YMAX;
        return;
      }

      case CalState::SPEED_YMAX: {
        float val = atof(line);
        if (val > 0) settings.yMaxSpeed = min(val, (float)MOTOR_MAX_STEP_SPEED);
        Serial.print(F("Y max speed = ")); Serial.print(settings.yMaxSpeed, 1); Serial.println(F(" steps/s"));
        Serial.print(F("Acceleration X actuelle = ")); Serial.print(settings.xAccel, 1); Serial.println(F(" steps/s^2"));
        Serial.print(F("Nouvelle acceleration X : "));
        calState = CalState::ACCEL_X;
        return;
      }

      case CalState::ACCEL_X: {
        float val = atof(line);
        if (val > 0) settings.xAccel = min(val, (float)MOTOR_MAX_ACCEL);
        Serial.print(F("X accel = ")); Serial.print(settings.xAccel, 1); Serial.println(F(" steps/s^2"));
        Serial.print(F("Acceleration Y actuelle = ")); Serial.print(settings.yAccel, 1); Serial.println(F(" steps/s^2"));
        Serial.print(F("Nouvelle acceleration Y : "));
        calState = CalState::ACCEL_Y;
        return;
      }

      case CalState::ACCEL_Y: {
        float val = atof(line);
        if (val > 0) settings.yAccel = min(val, (float)MOTOR_MAX_ACCEL);
        Serial.print(F("Y accel = ")); Serial.print(settings.yAccel, 1); Serial.println(F(" steps/s^2"));
        Serial.print(F("Micro delai actuel = ")); Serial.print(settings.microDelayUs); Serial.println(F(" us"));
        Serial.print(F("Nouveau micro delai (us) : "));
        calState = CalState::MICRODELAY;
        return;
      }

      case CalState::MICRODELAY: {
        int val = atoi(line);
        if (val >= 0) settings.microDelayUs = val;
        Serial.print(F("Micro delai = ")); Serial.print(settings.microDelayUs); Serial.println(F(" us"));
        Serial.print(F("Temps d'attente actuel = ")); Serial.print(settings.waitTimeMs); Serial.println(F(" ms"));
        Serial.print(F("Nouveau temps d'attente (ms) : "));
        calState = CalState::WAITTIME;
        return;
      }

      case CalState::WAITTIME: {
        int val = atoi(line);
        if (val >= 0) settings.waitTimeMs = val;
        Serial.print(F("Temps d'attente = ")); Serial.print(settings.waitTimeMs); Serial.println(F(" ms"));
        StepperController::reloadLimitsFromSettings();
        printCalMenu();
        calState = CalState::ROOT;
        return;
      }
    }
  }

  // ---------------------------------------------------------------------
  //  Traitement d'une ligne complète reçue
  // ---------------------------------------------------------------------
  void processCompleteLine() {
    lineBuffer[lineIndex] = '\0';

    if (mode == Mode::CALIBRATION) {
      handleCalibrationLine(lineBuffer);
    } else {
      if (!handleUtilityCommand(lineBuffer)) {
        GCodeParser::processLine(lineBuffer);
      }
    }

    lineIndex = 0;
  }
}

namespace SerialProtocol {

void begin() {
  Serial.begin(SERIAL_BAUDRATE);
  lineIndex = 0;
  mode = Mode::NORMAL;
}

void update() {
  // Boucle NON BLOQUANTE : on ne consomme que les caractères déjà
  // disponibles dans le tampon UART, sans jamais attendre.
  while (Serial.available() > 0) {
    char c = Serial.read();

    // Commande STATUS immédiate, façon GRBL : traitée sans attendre de
    // fin de ligne, et sans perturber une ligne de G-code en cours de
    // saisie (elle n'est reconnue que si le buffer est vide).
    if (c == '?' && lineIndex == 0) {
      printStatus();
      continue;
    }

    if (c == '\n' || c == '\r') {
      if (lineIndex > 0) {
        processCompleteLine();
      }
      continue;
    }

    if (lineIndex < SERIAL_BUFFER_SIZE - 1) {
      lineBuffer[lineIndex++] = c;
    }
    // Si le buffer est plein, les caractères excédentaires sont ignorés
    // jusqu'à la prochaine fin de ligne (protection anti-débordement).
  }
}

} // namespace SerialProtocol
