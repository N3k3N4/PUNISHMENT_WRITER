/*
 * ============================================================================
 *  Config.h
 * ----------------------------------------------------------------------------
 *  Centralise TOUTE la configuration matérielle et logicielle du firmware :
 *   - brochage des drivers ULN2003 et du servo,
 *   - paramètres de communication série,
 *   - valeurs par défaut (steps/mm, vitesses, accélérations, limites),
 *   - la structure MachineSettings qui est l'IMAGE EXACTE de ce qui est
 *     sauvegardé/restauré depuis l'EEPROM (voir EEPROMManager).
 *
 *  Toutes les autres unités du projet incluent ce fichier pour partager
 *  la même vision de la machine.
 * ============================================================================
 */

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
//  INFORMATIONS FIRMWARE
// ============================================================================
#define FIRMWARE_NAME    "CNCWriterFirmware"
#define FIRMWARE_VERSION "1.0.0"
#define FIRMWARE_BUILD_DATE __DATE__ " " __TIME__

// ============================================================================
//  BROCHAGE MATERIEL
// ============================================================================

// --- Axe X : driver ULN2003, moteur 28BYJ-48 -------------------------------
// IMPORTANT : l'ordre de câblage IN1/IN2/IN3/IN4 du ULN2003 ne correspond
// PAS à l'ordre attendu par AccelStepper en mode HALF4WIRE (qui veut
// la séquence physique des bobines : 1-3-2-4). C'est pourquoi
// StepperController instancie les objets AccelStepper avec l'ordre
// (IN1, IN3, IN2, IN4) et NON (IN1, IN2, IN3, IN4).
#define X_PIN_IN1 8
#define X_PIN_IN2 9
#define X_PIN_IN3 10
#define X_PIN_IN4 11

// --- Axe Y : driver ULN2003, moteur 28BYJ-48 -------------------------------
#define Y_PIN_IN1 4
#define Y_PIN_IN2 5
#define Y_PIN_IN3 6
#define Y_PIN_IN4 7

// --- Servo (levage / descente du stylo) ------------------------------------
#define SERVO_PIN 3

// ============================================================================
//  COMMUNICATION SERIE
// ============================================================================
#define SERIAL_BAUDRATE      115200
#define SERIAL_BUFFER_SIZE   96      // taille max d'une ligne de G-code
#define SERIAL_LINE_TIMEOUT_MS 5000  // sécurité anti-blocage réception

// ============================================================================
//  MOTEUR 28BYJ-48 : CARACTERISTIQUES PHYSIQUES
// ============================================================================
// Le 28BYJ-48 possède 2048 demi-pas par tour de sortie (avec réducteur).
// AccelStepper en mode HALF4WIRE pilote directement en demi-pas.
#define MOTOR_STEPS_PER_REV       2048.0f

// Vitesse et accélération maximales ABSOLUES tolérées par le moteur
// (au-delà, le 28BYJ-48 décroche / perd le synchronisme). Ces valeurs
// bornent tout ce que l'utilisateur peut régler en calibration.
#define MOTOR_MAX_STEP_SPEED   1000.0f   // demi-pas / seconde
#define MOTOR_MAX_ACCEL         800.0f   // demi-pas / seconde^2

// ============================================================================
//  VALEURS PAR DEFAUT (utilisées au tout premier démarrage, avant toute
//  calibration, et restaurées par la commande CAL > 6)
// ============================================================================
#define DEFAULT_X_STEPS_PER_MM   120.0f
#define DEFAULT_Y_STEPS_PER_MM   118.0f

#define DEFAULT_MAX_SPEED_X      600.0f  // demi-pas/s
#define DEFAULT_MAX_SPEED_Y      600.0f
#define DEFAULT_ACCEL_X          300.0f  // demi-pas/s^2
#define DEFAULT_ACCEL_Y          300.0f

#define DEFAULT_SERVO_UP          65     // angle stylo levé
#define DEFAULT_SERVO_DOWN       115     // angle stylo baissé

#define DEFAULT_X_MAX_MM         220.0f  // largeur utile machine
#define DEFAULT_Y_MAX_MM         180.0f  // hauteur utile machine

#define DEFAULT_MIN_SEGMENT_TIME_MS 2    // micro délai mini entre recalculs planificateur

// ============================================================================
//  STRUCTURE DE CONFIGURATION PERSISTANTE (image EEPROM)
// ============================================================================
// NE JAMAIS réordonner/insérer un champ au milieu sans changer EEPROM_MAGIC_BYTE,
// sous peine de lire des données EEPROM corrompues/périmées comme valides.
struct MachineSettings {
  uint8_t magic;          // octet de validation (voir EEPROMManager)

  float xStepsPerMm;
  float yStepsPerMm;

  float xMaxSpeed;         // demi-pas/s
  float yMaxSpeed;
  float xAccel;            // demi-pas/s^2
  float yAccel;

  uint8_t servoUp;
  uint8_t servoDown;

  float xMaxLimit;         // mm
  float yMaxLimit;         // mm

  float lastX;             // dernière position connue (mm)
  float lastY;

  float offsetX;           // décalage d'origine (mm)
  float offsetY;

  uint16_t microDelayUs;   // micro délai additionnel entre pas (calibration vitesse)
  uint16_t waitTimeMs;     // temporisation additionnelle après un mouvement
};

#define EEPROM_MAGIC_BYTE 0xA5

// Instance globale unique de la configuration active (définie dans Config.cpp)
extern MachineSettings settings;

// Réinitialise "settings" (en RAM uniquement) aux valeurs par défaut d'usine.
void Config_LoadDefaults();

#endif // CONFIG_H
