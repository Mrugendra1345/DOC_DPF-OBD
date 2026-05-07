#ifndef Sensor_read.h
#define Sensor_read.h

#include <Arduino.h>
#include <Calculation.h>

// ───── Pin Definitions ─────
#define T_DOC_IN_PIN    32
#define T_DOC_OUT_PIN   33
#define P_DOC_IN_PIN    34
#define P_DOC_OUT_PIN   14
#define T_DPF_OUT_PIN   36
#define P_DPF_OUT_PIN   39
#define T_AMBIENT_PIN   25

extern bool sensorsReady;
// ───── Tuning Constants ─────
#define LPF_ALPHA       0.2f
#define STEP_MS         50 

void taskSensors();

#endif
