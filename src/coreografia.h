// File generato automaticamente da genera_coreografia.py
// Non modificare manualmente se sovrascritto dall'editor esterno
#pragma once
#include <Arduino.h>
#include "tipi_movimento.h"

// Campi MoveStep: { targetAngle, speedDegPerSec, curve, holdMs, idleAmpDeg, idleFreqHz }

// Canale 0: TESTA
const MoveStep listaTesta[] PROGMEM = {
  {   55.0f,  85.0f, CURVE_EASE_OUT,   700, 1.50f, 0.50f },
  {  125.0f,  95.0f, CURVE_EASE_OUT,   900, 1.50f, 0.40f },
  {   90.0f,  65.0f, CURVE_EASE_IN_OUT,  1100, 1.00f, 0.30f }
};

// Canale 1: BRACCIO SINISTRO
const MoveStep listaBraccioSx[] PROGMEM = {
  {  110.0f,  45.0f, CURVE_EASE_IN_OUT,   800, 1.20f, 0.25f },
  {   50.0f,  35.0f, CURVE_EASE_IN_OUT,  1200, 1.00f, 0.20f },
  {   85.0f,  40.0f, CURVE_EASE_IN_OUT,   700, 0.00f, 0.00f }
};

// Canale 2: BRACCIO DESTRO
const MoveStep listaBraccioDx[] PROGMEM = {
  {   40.0f,  40.0f, CURVE_EASE_IN_OUT,  1000, 1.00f, 0.20f },
  {  130.0f,  50.0f, CURVE_EASE_IN_OUT,   650, 1.50f, 0.30f },
  {   75.0f,  38.0f, CURVE_EASE_IN_OUT,   900, 0.00f, 0.00f }
};