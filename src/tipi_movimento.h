#pragma once
#include <Arduino.h>

typedef enum  {
  CURVE_LINEAR = 0,
  CURVE_EASE_IN_OUT = 1,
  CURVE_EASE_OUT = 2
} TrajectoryType;

typedef struct {
  float targetAngle;       // Angolo obiettivo in gradi
  float speedDegPerSec;    // Velocita in gradi al secondo
  TrajectoryType curve;    // Profilo di traiettoria
  uint16_t holdMs;         // Pausa a fine movimento (ms)
  float idleAmpDeg;        // Ampiezza micro-oscillazione durante la pausa (0 = disattivata)
  float idleFreqHz;        // Frequenza micro-oscillazione in Hz
} MoveStep;