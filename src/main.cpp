#include <Arduino.h>
#include <Servo.h>
#include <EEPROM.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <stdlib.h>
#include "tipi_movimento.h"
#include "coreografia.h"

constexpr uint8_t NUM_SERVI = 3;

// --- Pin I/O digitali ---
constexpr uint8_t PIN_START_INPUT = 2; // Pulsante/contatto AVVIO verso GND (INPUT_PULLUP)
constexpr uint8_t PIN_STOP_INPUT  = 3; // Pulsante/contatto STOP/RESET verso GND (INPUT_PULLUP)
constexpr uint8_t PIN_DONE_OUTPUT = 4; // Uscita digitale attivata al termine della sequenza

// --- Parametri operativi ---
constexpr unsigned long DEBOUNCE_MS = 40;
constexpr unsigned long DONE_ACTIVE_MS = 1000;      // 0 = resta HIGH fino a nuovo avvio
constexpr float HOME_SPEED_DEG_PER_SEC = 35.0f;    // Velocita per rientro graduale a riposo
constexpr float JOG_DEFAULT_SPEED_DEG_S = 60.0f;    // Velocita predefinita per comando 'a'

// Limiti assoluti di sicurezza per impulsi PWM e angoli logici
constexpr int ABS_MIN_US = 450;
constexpr int ABS_MAX_US = 2550;
constexpr float ABS_MIN_ANGLE = 0.0f;
constexpr float ABS_MAX_ANGLE = 180.0f;

// --- Configurazione EEPROM ---
constexpr int EEPROM_ADDR = 0;
constexpr uint32_t EEPROM_MAGIC = 0x414E4932UL; // 'ANI2'

struct ChannelCalData {
  uint16_t minUs;
  uint16_t maxUs;
  float minAngle;
  float maxAngle;
  float homeAngle;
};

struct EepromCalibrationBlock {
  uint32_t magic;
  ChannelCalData channels[NUM_SERVI];
};

enum ChannelMode : uint8_t {
  MODE_IDLE,          // Fermo in attesa di comandi o avvio
  MODE_HOMING_BOOT,   // Allineamento graduale a homeAngle all'accensione
  MODE_SEQUENCE,      // Esecuzione step della coreografia
  MODE_RETURNING_HOME, // Ritorno graduale a homeAngle (fine sequenza o stop/reset)
  MODE_MANUAL_MOVE    // Movimento singolo verso un angolo richiesto via seriale ('a')
};

enum MotionPhase : uint8_t {
  PHASE_MOVING,
  PHASE_HOLDING
};

struct ServoConfig {
  uint8_t pin;
  float minAngle;
  float maxAngle;
  float homeAngle;
  uint16_t minUs;
  uint16_t maxUs;
};

struct ServoChannel {
  Servo servo;
  ServoConfig cfg;

  const MoveStep* sequenceProgmem;
  size_t sequenceLength;
  size_t currentStep;
  MoveStep activeStep;

  ChannelMode mode;
  MotionPhase phase;
  bool sequenceDone;

  float startPos;
  float currentPos;
  float targetPos;
  float holdAnchorPos;
  int lastPulseUs;

  unsigned long stateStartTime;
  unsigned long durationMs;
};

struct DebouncedButton {
  uint8_t pin;
  uint8_t lastRawState;
  uint8_t stableState;
  unsigned long lastDebounceTime;
};

struct UsSweepState {
  bool active;
  uint8_t channelIdx;
  int currentUs;
  int endUs;
  int stepUs;
  unsigned long stepIntervalMs;
  unsigned long lastStepTime;
};

// [0] Testa, [1] Braccio sinistro, [2] Braccio destro
constexpr ServoConfig SERVO_CONFIGS[NUM_SERVI] = {
  {  9,  35.0f, 145.0f, 90.0f, 600, 2400 },
  { 10,  15.0f, 155.0f, 45.0f, 550, 2450 },
  { 11,  25.0f, 165.0f, 45.0f, 580, 2420 }
};

ServoChannel canali[NUM_SERVI];

DebouncedButton btnStart = { PIN_START_INPUT, HIGH, HIGH, 0 };
DebouncedButton btnStop  = { PIN_STOP_INPUT,  HIGH, HIGH, 0 };
UsSweepState usSweep     = { false, 0, 1500, 1500, 10, 30, 0 };

bool sequenceActive = false;
bool doneOutputActive = false;
unsigned long doneActivatedTime = 0;

constexpr size_t SERIAL_BUF_LEN = 64;
char serialLine[SERIAL_BUF_LEN];
size_t serialPos = 0;

void loadStepFromFlash(ServoChannel& ch, size_t index) {
  memcpy_P(&ch.activeStep, &ch.sequenceProgmem[index], sizeof(MoveStep));
}

float clampToServoLimits(uint8_t idx, float angle) {
  return constrain(angle, canali[idx].cfg.minAngle, canali[idx].cfg.maxAngle);
}

void sanitizeChannelAngles(uint8_t idx) {
  ServoConfig& c = canali[idx].cfg;
  if (!isfinite(c.minAngle)) c.minAngle = SERVO_CONFIGS[idx].minAngle;
  if (!isfinite(c.maxAngle)) c.maxAngle = SERVO_CONFIGS[idx].maxAngle;
  if (!isfinite(c.homeAngle)) c.homeAngle = SERVO_CONFIGS[idx].homeAngle;

  c.minAngle = constrain(c.minAngle, ABS_MIN_ANGLE, ABS_MAX_ANGLE);
  c.maxAngle = constrain(c.maxAngle, ABS_MIN_ANGLE, ABS_MAX_ANGLE);

  if (c.maxAngle - c.minAngle < 1.0f) {
    float mid = 0.5f * (c.minAngle + c.maxAngle);
    c.minAngle = constrain(mid - 0.5f, ABS_MIN_ANGLE, ABS_MAX_ANGLE - 1.0f);
    c.maxAngle = constrain(mid + 0.5f, ABS_MIN_ANGLE + 1.0f, ABS_MAX_ANGLE);
  }

  c.homeAngle = constrain(c.homeAngle, c.minAngle, c.maxAngle);
}

int angleToMicroseconds(uint8_t idx, float angle) {
  const ServoConfig& cfg = canali[idx].cfg;
  float clampedAngle = clampToServoLimits(idx, angle);

  float spanAngle = cfg.maxAngle - cfg.minAngle;
  if (fabsf(spanAngle) < 0.001f) {
    return static_cast<int>(cfg.minUs);
  }

  float norm = (clampedAngle - cfg.minAngle) / spanAngle;
  norm = constrain(norm, 0.0f, 1.0f);

  float us = static_cast<float>(cfg.minUs) +
             norm * (static_cast<float>(cfg.maxUs) - static_cast<float>(cfg.minUs));

  uint16_t lowUs  = min(cfg.minUs, cfg.maxUs);
  uint16_t highUs = max(cfg.minUs, cfg.maxUs);
  long roundedUs  = lroundf(us);
  return static_cast<int>(constrain(roundedUs, static_cast<long>(lowUs), static_cast<long>(highUs)));
}

float microsecondsToApproxAngle(uint8_t idx, int pulseUs) {
  const ServoConfig& cfg = canali[idx].cfg;
  float denom = static_cast<float>(cfg.maxUs) - static_cast<float>(cfg.minUs);
  if (fabsf(denom) < 0.001f) {
    return cfg.homeAngle;
  }
  float norm = (static_cast<float>(pulseUs) - static_cast<float>(cfg.minUs)) / denom;
  float angle = cfg.minAngle + norm * (cfg.maxAngle - cfg.minAngle);
  return clampToServoLimits(idx, angle);
}

float applyCurve(float t, TrajectoryType curve) {
  t = constrain(t, 0.0f, 1.0f);
  switch (curve) {
    case CURVE_LINEAR:
      return t;
    case CURVE_EASE_IN_OUT:
      if (t < 0.5f) return 2.0f * t * t;
      {
        float inv = -2.0f * t + 2.0f;
        return 1.0f - (inv * inv) / 2.0f;
      }
    case CURVE_EASE_OUT: {
      float inv = 1.0f - t;
      return 1.0f - (inv * inv);
    }
    default:
      return t;
  }
}

void writeServoMicrosecondsRaw(uint8_t idx, int pulseUs) {
  if (idx >= NUM_SERVI) return;
  int safeUs = constrain(pulseUs, ABS_MIN_US, ABS_MAX_US);
  canali[idx].lastPulseUs = safeUs;
  canali[idx].servo.writeMicroseconds(safeUs);
}

void writeServoAngle(uint8_t idx, float angle) {
  int pulseUs = angleToMicroseconds(idx, angle);
  writeServoMicrosecondsRaw(idx, pulseUs);
}

uint16_t sanitizePulseUs(int us) {
  return static_cast<uint16_t>(constrain(us, ABS_MIN_US, ABS_MAX_US));
}

void saveCalibrationToEeprom() {
  EepromCalibrationBlock block;
  block.magic = EEPROM_MAGIC;
  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    sanitizeChannelAngles(i);
    block.channels[i].minUs     = sanitizePulseUs(canali[i].cfg.minUs);
    block.channels[i].maxUs     = sanitizePulseUs(canali[i].cfg.maxUs);
    block.channels[i].minAngle  = canali[i].cfg.minAngle;
    block.channels[i].maxAngle  = canali[i].cfg.maxAngle;
    block.channels[i].homeAngle = canali[i].cfg.homeAngle;
  }
  EEPROM.put(EEPROM_ADDR, block);
  Serial.println(F("[EEPROM] Calibrazione completa (us + angoli) salvata."));
}

bool loadCalibrationFromEeprom(bool writeDefaultsIfInvalid) {
  EepromCalibrationBlock block;
  EEPROM.get(EEPROM_ADDR, block);

  if (block.magic != EEPROM_MAGIC) {
    Serial.println(F("[EEPROM] Nessuna calibrazione valida trovata."));
    if (writeDefaultsIfInvalid) {
      saveCalibrationToEeprom();
    }
    return false;
  }

  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    canali[i].cfg.minUs     = sanitizePulseUs(block.channels[i].minUs);
    canali[i].cfg.maxUs     = sanitizePulseUs(block.channels[i].maxUs);
    canali[i].cfg.minAngle  = block.channels[i].minAngle;
    canali[i].cfg.maxAngle  = block.channels[i].maxAngle;
    canali[i].cfg.homeAngle = block.channels[i].homeAngle;
    sanitizeChannelAngles(i);
  }
  Serial.println(F("[EEPROM] Calibrazione completa (us + angoli) caricata."));
  return true;
}

void resetCalibrationToDefaults(bool persistToEeprom) {
  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    canali[i].cfg.minUs     = SERVO_CONFIGS[i].minUs;
    canali[i].cfg.maxUs     = SERVO_CONFIGS[i].maxUs;
    canali[i].cfg.minAngle  = SERVO_CONFIGS[i].minAngle;
    canali[i].cfg.maxAngle  = SERVO_CONFIGS[i].maxAngle;
    canali[i].cfg.homeAngle = SERVO_CONFIGS[i].homeAngle;
    sanitizeChannelAngles(i);
  }
  Serial.println(F("[CAL] Ripristinati valori us e angoli di default."));
  if (persistToEeprom) {
    saveCalibrationToEeprom();
  }
}

void setDoneOutput(bool active, unsigned long now) {
  doneOutputActive = active;
  doneActivatedTime = now;
  digitalWrite(PIN_DONE_OUTPUT, active ? HIGH : LOW);
}

void beginMove(uint8_t idx, float targetAngle, float speedDegPerSec, TrajectoryType curve, unsigned long now) {
  ServoChannel& ch = canali[idx];
  float clampedTarget = clampToServoLimits(idx, targetAngle);
  float speed = (speedDegPerSec <= 0.1f) ? 0.1f : speedDegPerSec;
  float distance = fabsf(clampedTarget - ch.currentPos);

  ch.startPos = ch.currentPos;
  ch.targetPos = clampedTarget;
  ch.activeStep.curve = curve;
  ch.stateStartTime = now;

  if (distance < 0.05f) {
    ch.currentPos = clampedTarget;
    ch.holdAnchorPos = clampedTarget;
    ch.durationMs = 0;
    ch.phase = PHASE_HOLDING;
    writeServoAngle(idx, ch.currentPos);
  } else {
    ch.durationMs = static_cast<unsigned long>((distance / speed) * 1000.0f);
    ch.phase = PHASE_MOVING;
  }
}

void startSequenceStep(uint8_t idx, size_t stepIdx, unsigned long now) {
  ServoChannel& ch = canali[idx];
  if (ch.sequenceProgmem == nullptr || ch.sequenceLength == 0) {
    ch.sequenceDone = true;
    ch.mode = MODE_IDLE;
    return;
  }

  ch.currentStep = stepIdx % ch.sequenceLength;
  loadStepFromFlash(ch, ch.currentStep);
  ch.mode = MODE_SEQUENCE;
  beginMove(idx, ch.activeStep.targetAngle, ch.activeStep.speedDegPerSec, ch.activeStep.curve, now);
}

void startReturnHome(uint8_t idx, unsigned long now) {
  ServoChannel& ch = canali[idx];
  ch.mode = MODE_RETURNING_HOME;
  ch.activeStep.holdMs = 0;
  ch.activeStep.idleAmpDeg = 0.0f;
  ch.activeStep.idleFreqHz = 0.0f;
  beginMove(idx, ch.cfg.homeAngle, HOME_SPEED_DEG_PER_SEC, CURVE_EASE_IN_OUT, now);
}

void triggerSequenceStart(unsigned long now) {
  usSweep.active = false;
  setDoneOutput(false, now);
  sequenceActive = true;

  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    canali[i].sequenceDone = false;
    startSequenceStep(i, 0, now);
  }
}

void triggerStopAndReturnHome(unsigned long now) {
  usSweep.active = false;
  sequenceActive = false;
  setDoneOutput(false, now);

  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    canali[i].sequenceDone = false;
    canali[i].currentStep = 0;
    startReturnHome(i, now);

    if (canali[i].phase == PHASE_HOLDING) {
      canali[i].mode = MODE_IDLE;
    }
  }
}

bool areAllChannelsFinished() {
  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    if (canali[i].sequenceProgmem != nullptr && canali[i].sequenceLength > 0) {
      if (!canali[i].sequenceDone) return false;
    }
  }
  return true;
}

bool readButtonPressed(DebouncedButton& btn, unsigned long now) {
  uint8_t reading = digitalRead(btn.pin);

  if (reading != btn.lastRawState) {
    btn.lastDebounceTime = now;
    btn.lastRawState = reading;
  }

  if ((now - btn.lastDebounceTime) >= DEBOUNCE_MS) {
    if (reading != btn.stableState) {
      btn.stableState = reading;
      if (btn.stableState == LOW) {
        return true;
      }
    }
  }
  return false;
}

void updateDoneOutput(unsigned long now) {
  if (doneOutputActive && DONE_ACTIVE_MS > 0) {
    if ((now - doneActivatedTime) >= DONE_ACTIVE_MS) {
      setDoneOutput(false, now);
    }
  }
}

void updateUsSweep(unsigned long now) {
  if (!usSweep.active) return;

  if ((now - usSweep.lastStepTime) < usSweep.stepIntervalMs) return;
  usSweep.lastStepTime = now;

  writeServoMicrosecondsRaw(usSweep.channelIdx, usSweep.currentUs);
  canali[usSweep.channelIdx].currentPos = microsecondsToApproxAngle(usSweep.channelIdx, usSweep.currentUs);
  canali[usSweep.channelIdx].holdAnchorPos = canali[usSweep.channelIdx].currentPos;

  Serial.print(F("[SWEEP] CH "));
  Serial.print(usSweep.channelIdx);
  Serial.print(F(" -> "));
  Serial.print(usSweep.currentUs);
  Serial.println(F(" us"));

  if (usSweep.currentUs == usSweep.endUs) {
    usSweep.active = false;
    Serial.println(F("[SWEEP] Completata."));
    return;
  }

  int diff = usSweep.endUs - usSweep.currentUs;
  int absStep = abs(usSweep.stepUs);
  if (absStep < 1) absStep = 1;

  if (abs(diff) <= absStep) {
    usSweep.currentUs = usSweep.endUs;
  } else {
    usSweep.currentUs += (diff > 0) ? absStep : -absStep;
  }
}

void updateChannel(uint8_t idx, unsigned long now) {
  ServoChannel& ch = canali[idx];
  if (ch.mode == MODE_IDLE) return;

  if (ch.phase == PHASE_MOVING) {
    unsigned long elapsed = now - ch.stateStartTime;

    if (elapsed >= ch.durationMs) {
      ch.currentPos = ch.targetPos;
      ch.holdAnchorPos = ch.targetPos;
      writeServoAngle(idx, ch.currentPos);
      ch.phase = PHASE_HOLDING;
      ch.stateStartTime = now;

      if (ch.mode == MODE_MANUAL_MOVE) {
        ch.mode = MODE_IDLE;
      }
    } else {
      float t = static_cast<float>(elapsed) / static_cast<float>(ch.durationMs);
      float shaped = applyCurve(t, ch.activeStep.curve);
      ch.currentPos = ch.startPos + (ch.targetPos - ch.startPos) * shaped;
      writeServoAngle(idx, ch.currentPos);
    }
  } else if (ch.phase == PHASE_HOLDING) {
    unsigned long holdElapsed = now - ch.stateStartTime;

    if (ch.mode == MODE_SEQUENCE && ch.activeStep.idleAmpDeg > 0.01f && ch.activeStep.idleFreqHz > 0.01f) {
      float phaseAngle = 2.0f * PI * ch.activeStep.idleFreqHz * (holdElapsed / 1000.0f);
      float microOffset = ch.activeStep.idleAmpDeg * sinf(phaseAngle);
      ch.currentPos = clampToServoLimits(idx, ch.holdAnchorPos + microOffset);
      writeServoAngle(idx, ch.currentPos);
    }

    uint16_t waitMs = (ch.mode == MODE_SEQUENCE) ? ch.activeStep.holdMs : 0;
    if (holdElapsed >= waitMs) {
      ch.currentPos = ch.holdAnchorPos;

      if (ch.mode == MODE_HOMING_BOOT || ch.mode == MODE_RETURNING_HOME || ch.mode == MODE_MANUAL_MOVE) {
        ch.mode = MODE_IDLE;
      } else if (ch.mode == MODE_SEQUENCE) {
        bool isLastStep = (ch.currentStep + 1 >= ch.sequenceLength);
        if (isLastStep) {
          startReturnHome(idx, now);
        } else {
          startSequenceStep(idx, ch.currentStep + 1, now);
        }
      }
    }
  }
}

void printHelp() {
  Serial.println(F("=== COMANDI CALIBRAZIONE, EEPROM E CONTROLLO ==="));
  Serial.println(F("a <ch> <deg> [vel] [curva]         : muove canale (0..2) in gradi"));
  Serial.println(F("u <ch> <us>                        : imposta microsecondi su canale (0..2)"));
  Serial.println(F("s <ch> <daUs> <aUs> <step> <ms>    : scansione graduale in us"));
  Serial.println(F("setmin <ch> [us]                   : imposta minUs (default: ultimo us)"));
  Serial.println(F("setmax <ch> [us]                   : imposta maxUs (default: ultimo us)"));
  Serial.println(F("setang <ch> <min> <max> <home>     : imposta minAngle, maxAngle, homeAngle"));
  Serial.println(F("sethome <ch> [deg]                 : imposta homeAngle (default: pos attuale)"));
  Serial.println(F("save                               : salva us e angoli in EEPROM"));
  Serial.println(F("load                               : carica us e angoli da EEPROM"));
  Serial.println(F("resetcal                           : ripristina valori default e salva"));
  Serial.println(F("x                                  : ferma scansione / rientra su home"));
  Serial.println(F("start                              : avvia coreografia"));
  Serial.println(F("stop                               : ferma coreografia e torna su home"));
  Serial.println(F("info                               : mostra configurazione, angolo e ultimo us"));
  Serial.println(F("help                               : mostra questo elenco"));
}

void printServoInfo() {
  Serial.println(F("=== STATO CANALI SERVO ==="));
  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    const ServoConfig& c = canali[i].cfg;
    Serial.print(F("CH "));
    Serial.print(i);
    Serial.print(F(" | pin="));
    Serial.print(c.pin);
    Serial.print(F(" | pos="));
    Serial.print(canali[i].currentPos, 1);
    Serial.print(F(" | ang=["));
    Serial.print(c.minAngle, 1);
    Serial.print(F(".."));
    Serial.print(c.maxAngle, 1);
    Serial.print(F("] home="));
    Serial.print(c.homeAngle, 1);
    Serial.print(F(" | us=["));
    Serial.print(c.minUs);
    Serial.print(F(".."));
    Serial.print(c.maxUs);
    Serial.print(F("] | lastUs="));
    Serial.println(canali[i].lastPulseUs);
  }
}

void handleMoveAngleCommand(const char* args, unsigned long now) {
  char* p = const_cast<char*>(args);
  char* endPtr = nullptr;

  int chIdx = static_cast<int>(strtol(p, &endPtr, 10));
  if (endPtr == p || chIdx < 0 || chIdx >= NUM_SERVI) {
    Serial.println(F("[ERR] Uso: a <ch 0..2> <angolo> [velDegS] [curva 0..2]"));
    return;
  }
  p = endPtr;

  float targetDeg = static_cast<float>(strtod(p, &endPtr));
  if (endPtr == p || !isfinite(targetDeg)) {
    Serial.println(F("[ERR] Angolo non valido. Uso: a <ch 0..2> <angolo> [velDegS] [curva 0..2]"));
    return;
  }
  p = endPtr;

  float speedDegS = JOG_DEFAULT_SPEED_DEG_S;
  char* optEnd = nullptr;
  float parsedSpeed = static_cast<float>(strtod(p, &optEnd));
  if (optEnd != p && isfinite(parsedSpeed) && parsedSpeed > 0.1f) {
    speedDegS = parsedSpeed;
    p = optEnd;
  }

  TrajectoryType curve = CURVE_EASE_IN_OUT;
  long parsedCurve = strtol(p, &optEnd, 10);
  if (optEnd != p && parsedCurve >= 0 && parsedCurve <= 2) {
    curve = static_cast<TrajectoryType>(parsedCurve);
  }

  sequenceActive = false;
  if (usSweep.active && usSweep.channelIdx == static_cast<uint8_t>(chIdx)) {
    usSweep.active = false;
  }

  uint8_t idx = static_cast<uint8_t>(chIdx);
  canali[idx].mode = MODE_MANUAL_MOVE;
  beginMove(idx, targetDeg, speedDegS, curve, now);
  if (canali[idx].phase == PHASE_HOLDING) {
    canali[idx].mode = MODE_IDLE;
  }

  int targetUs = angleToMicroseconds(idx, canali[idx].targetPos);
  Serial.print(F("[ANG] CH "));
  Serial.print(idx);
  Serial.print(F(" -> "));
  Serial.print(canali[idx].targetPos, 1);
  Serial.print(F(" deg ("));
  Serial.print(targetUs);
  Serial.print(F(" us) @ "));
  Serial.print(speedDegS, 1);
  Serial.println(F(" deg/s"));
}

void handleSetLimitCommand(const char* args, bool isMin) {
  char* endPtr = nullptr;
  int chIdx = static_cast<int>(strtol(args, &endPtr, 10));
  if (endPtr == args || chIdx < 0 || chIdx >= NUM_SERVI) {
    Serial.println(F("[ERR] Canale non valido (0..2)."));
    return;
  }

  int targetUs = canali[chIdx].lastPulseUs;
  char* secondEnd = nullptr;
  long parsedUs = strtol(endPtr, &secondEnd, 10);
  if (secondEnd != endPtr) {
    targetUs = static_cast<int>(parsedUs);
  }

  uint16_t safeUs = sanitizePulseUs(targetUs);
  if (isMin) {
    canali[chIdx].cfg.minUs = safeUs;
    Serial.print(F("[CAL] CH "));
    Serial.print(chIdx);
    Serial.print(F(" minUs = "));
    Serial.println(safeUs);
  } else {
    canali[chIdx].cfg.maxUs = safeUs;
    Serial.print(F("[CAL] CH "));
    Serial.print(chIdx);
    Serial.print(F(" maxUs = "));
    Serial.println(safeUs);
  }
}

void handleSetAnglesCommand(const char* args) {
  char* p = const_cast<char*>(args);
  char* endPtr = nullptr;

  int chIdx = static_cast<int>(strtol(p, &endPtr, 10));
  if (endPtr == p || chIdx < 0 || chIdx >= NUM_SERVI) {
    Serial.println(F("[ERR] Uso: setang <ch 0..2> <minDeg> <maxDeg> <homeDeg>"));
    return;
  }
  p = endPtr;

  float minDeg = static_cast<float>(strtod(p, &endPtr));
  if (endPtr == p) {
    Serial.println(F("[ERR] Uso: setang <ch 0..2> <minDeg> <maxDeg> <homeDeg>"));
    return;
  }
  p = endPtr;

  float maxDeg = static_cast<float>(strtod(p, &endPtr));
  if (endPtr == p) {
    Serial.println(F("[ERR] Uso: setang <ch 0..2> <minDeg> <maxDeg> <homeDeg>"));
    return;
  }
  p = endPtr;

  float homeDeg = static_cast<float>(strtod(p, &endPtr));
  if (endPtr == p) {
    Serial.println(F("[ERR] Uso: setang <ch 0..2> <minDeg> <maxDeg> <homeDeg>"));
    return;
  }

  uint8_t idx = static_cast<uint8_t>(chIdx);
  canali[idx].cfg.minAngle  = minDeg;
  canali[idx].cfg.maxAngle  = maxDeg;
  canali[idx].cfg.homeAngle = homeDeg;
  sanitizeChannelAngles(idx);
  canali[idx].currentPos = clampToServoLimits(idx, canali[idx].currentPos);

  Serial.print(F("[CAL] CH "));
  Serial.print(idx);
  Serial.print(F(" ang=["));
  Serial.print(canali[idx].cfg.minAngle, 1);
  Serial.print(F(".."));
  Serial.print(canali[idx].cfg.maxAngle, 1);
  Serial.print(F("] home="));
  Serial.println(canali[idx].cfg.homeAngle, 1);
}

void handleSetHomeCommand(const char* args) {
  char* endPtr = nullptr;
  int chIdx = static_cast<int>(strtol(args, &endPtr, 10));
  if (endPtr == args || chIdx < 0 || chIdx >= NUM_SERVI) {
    Serial.println(F("[ERR] Uso: sethome <ch 0..2> [deg]"));
    return;
  }

  uint8_t idx = static_cast<uint8_t>(chIdx);
  float targetHome = canali[idx].currentPos;
  char* secondEnd = nullptr;
  float parsedDeg = static_cast<float>(strtod(endPtr, &secondEnd));
  if (secondEnd != endPtr && isfinite(parsedDeg)) {
    targetHome = parsedDeg;
  }

  canali[idx].cfg.homeAngle = targetHome;
  sanitizeChannelAngles(idx);

  Serial.print(F("[CAL] CH "));
  Serial.print(idx);
  Serial.print(F(" homeAngle = "));
  Serial.println(canali[idx].cfg.homeAngle, 1);
}

void executeSerialCommand(char* line, unsigned long now) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == '\0') return;

  if (strcmp(line, "help") == 0) {
    printHelp();
    return;
  }
  if (strcmp(line, "info") == 0) {
    printServoInfo();
    return;
  }
  if (strcmp(line, "save") == 0) {
    saveCalibrationToEeprom();
    return;
  }
  if (strcmp(line, "load") == 0) {
    loadCalibrationFromEeprom(false);
    printServoInfo();
    return;
  }
  if (strcmp(line, "resetcal") == 0) {
    resetCalibrationToDefaults(true);
    printServoInfo();
    return;
  }
  if (strcmp(line, "start") == 0) {
    triggerSequenceStart(now);
    Serial.println(F("[CMD] Sequenza avviata."));
    return;
  }
  if (strcmp(line, "stop") == 0 || strcmp(line, "x") == 0) {
    triggerStopAndReturnHome(now);
    Serial.println(F("[CMD] Stop / rientro su homeAngle."));
    return;
  }

  if (line[0] == 'a' && (line[1] == ' ' || line[1] == '\0')) {
    handleMoveAngleCommand(line + 1, now);
    return;
  }
  if (strncmp(line, "setmin", 6) == 0 && (line[6] == ' ' || line[6] == '\0')) {
    handleSetLimitCommand(line + 6, true);
    return;
  }
  if (strncmp(line, "setmax", 6) == 0 && (line[6] == ' ' || line[6] == '\0')) {
    handleSetLimitCommand(line + 6, false);
    return;
  }
  if (strncmp(line, "setang", 6) == 0 && (line[6] == ' ' || line[6] == '\0')) {
    handleSetAnglesCommand(line + 6);
    return;
  }
  if (strncmp(line, "sethome", 7) == 0 && (line[7] == ' ' || line[7] == '\0')) {
    handleSetHomeCommand(line + 7);
    return;
  }

  if (line[0] == 'u' && (line[1] == ' ' || line[1] == '\0')) {
    char* p = line + 1;
    char* endPtr = nullptr;

    int chIdx = static_cast<int>(strtol(p, &endPtr, 10));
    if (endPtr == p) {
      Serial.println(F("[ERR] Uso: u <ch> <us>"));
      return;
    }
    p = endPtr;
    int pulseUs = static_cast<int>(strtol(p, &endPtr, 10));
    if (endPtr == p || chIdx < 0 || chIdx >= NUM_SERVI) {
      Serial.println(F("[ERR] Uso: u <ch 0..2> <us>"));
      return;
    }

    sequenceActive = false;
    usSweep.active = false;
    for (uint8_t i = 0; i < NUM_SERVI; i++) {
      canali[i].mode = MODE_IDLE;
    }

    int clampedUs = constrain(pulseUs, ABS_MIN_US, ABS_MAX_US);
    writeServoMicrosecondsRaw(static_cast<uint8_t>(chIdx), clampedUs);
    canali[chIdx].currentPos = microsecondsToApproxAngle(static_cast<uint8_t>(chIdx), clampedUs);
    canali[chIdx].holdAnchorPos = canali[chIdx].currentPos;

    Serial.print(F("[US] CH "));
    Serial.print(chIdx);
    Serial.print(F(" -> "));
    Serial.print(clampedUs);
    Serial.println(F(" us"));
    return;
  }

  if (line[0] == 's' && (line[1] == ' ' || line[1] == '\0')) {
    char* p = line + 1;
    char* endPtr = nullptr;
    int vals[5];

    for (int k = 0; k < 5; k++) {
      vals[k] = static_cast<int>(strtol(p, &endPtr, 10));
      if (endPtr == p) {
        Serial.println(F("[ERR] Uso: s <ch> <daUs> <aUs> <stepUs> <intervalMs>"));
        return;
      }
      p = endPtr;
    }

    int chIdx = vals[0];
    int startUs = constrain(vals[1], ABS_MIN_US, ABS_MAX_US);
    int endUs   = constrain(vals[2], ABS_MIN_US, ABS_MAX_US);
    int stepUs  = max(1, abs(vals[3]));
    int ms      = max(5, vals[4]);

    if (chIdx < 0 || chIdx >= NUM_SERVI) {
      Serial.println(F("[ERR] Canale non valido (0..2)."));
      return;
    }

    sequenceActive = false;
    for (uint8_t i = 0; i < NUM_SERVI; i++) {
      canali[i].mode = MODE_IDLE;
    }

    usSweep.active = true;
    usSweep.channelIdx = static_cast<uint8_t>(chIdx);
    usSweep.currentUs = startUs;
    usSweep.endUs = endUs;
    usSweep.stepUs = stepUs;
    usSweep.stepIntervalMs = static_cast<unsigned long>(ms);
    usSweep.lastStepTime = now - usSweep.stepIntervalMs;

    Serial.print(F("[SWEEP] Avvio su CH "));
    Serial.print(chIdx);
    Serial.print(F(" da "));
    Serial.print(startUs);
    Serial.print(F(" a "));
    Serial.println(endUs);
    return;
  }

  Serial.println(F("[ERR] Comando sconosciuto. Scrivi 'help'."));
}

void pollSerial(unsigned long now) {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;

    if (c == '\n') {
      serialLine[serialPos] = '\0';
      executeSerialCommand(serialLine, now);
      serialPos = 0;
    } else if (serialPos < SERIAL_BUF_LEN - 1) {
      serialLine[serialPos++] = c;
    } else {
      serialPos = 0;
      Serial.println(F("[ERR] Comando troppo lungo."));
    }
  }
}

void updateAnimatronics() {
  unsigned long now = millis();
  updateDoneOutput(now);
  pollSerial(now);

  if (readButtonPressed(btnStop, now)) {
    triggerStopAndReturnHome(now);
  } else if (!sequenceActive && readButtonPressed(btnStart, now)) {
    triggerSequenceStart(now);
  }

  updateUsSweep(now);

  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    updateChannel(i, now);
    if (sequenceActive && canali[i].mode == MODE_IDLE) {
      canali[i].sequenceDone = true;
    }
  }

  if (sequenceActive && areAllChannelsFinished()) {
    sequenceActive = false;
    setDoneOutput(true, now);
  }
}

void setup() {
  unsigned long now = millis();

  Serial.begin(115200);
  pinMode(PIN_START_INPUT, INPUT_PULLUP);
  pinMode(PIN_STOP_INPUT, INPUT_PULLUP);
  pinMode(PIN_DONE_OUTPUT, OUTPUT);
  setDoneOutput(false, now);

  const MoveStep* sequences[NUM_SERVI] = { listaTesta, listaBraccioSx, listaBraccioDx };
  const size_t lengths[NUM_SERVI] = {
    sizeof(listaTesta) / sizeof(listaTesta[0]),
    sizeof(listaBraccioSx) / sizeof(listaBraccioSx[0]),
    sizeof(listaBraccioDx) / sizeof(listaBraccioDx[0])
  };

  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    canali[i].cfg = SERVO_CONFIGS[i];
    canali[i].sequenceProgmem = sequences[i];
    canali[i].sequenceLength = lengths[i];
    canali[i].lastPulseUs = 1500;
  }

  loadCalibrationFromEeprom(true);

  for (uint8_t i = 0; i < NUM_SERVI; i++) {
    sanitizeChannelAngles(i);
    float home = clampToServoLimits(i, canali[i].cfg.homeAngle);
    canali[i].currentPos = home;
    canali[i].holdAnchorPos = home;
    canali[i].sequenceDone = true;

    writeServoAngle(i, home);
    canali[i].servo.attach(canali[i].cfg.pin, canali[i].cfg.minUs, canali[i].cfg.maxUs);
    writeServoAngle(i, home);

    canali[i].mode = MODE_HOMING_BOOT;
    beginMove(i, home, HOME_SPEED_DEG_PER_SEC, CURVE_EASE_IN_OUT, now);
    if (canali[i].phase == PHASE_HOLDING) {
      canali[i].mode = MODE_IDLE;
    }
  }

  printHelp();
  printServoInfo();
}

void loop() {
  updateAnimatronics();
}