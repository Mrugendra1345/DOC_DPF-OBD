#ifndef Calculation_H
#define Calculation_H

#include <Arduino.h>


typedef uint16_t FaultRegister;
extern FaultRegister faultReg;
#define FAULT_TEMP_LOW_BIT    (1 << 0)
#define FAULT_TEMP_HIGH_BIT   (1 << 1)
#define FAULT_DP_DOC_HIGH_BIT (1 << 2)
#define FAULT_DP_DPF_HIGH_BIT (1 << 3)




#define GAS_CONSTANT   287.0f
#define SEC_PER_HOUR   3600.0f
#define ATM_PRESS_MBAR 1013.0f

// =====================
// Extern Globals
// =====================
extern float tDocIn, tDocOut, tDpfOut, tAmb;
extern float pDocIn, pDocOut, pDpfOut;
extern float dP_DOC, dP_DPF, SV;
extern float dT_DOC, dT_DPF, volume;
extern float pDocIn_kpa, pDocOut_kpa, pDpfOut_kpa, dP_DOC_kpa, dP_DPF_kpa;
extern float flow_kgph;
extern float flow_rate[6];
extern float soot_mass_proxy;
extern float p_clean_dpf;
extern float dT_DOC, dT_DPF, volume;  


// =====================
// Function Prototypes
// =====================


float computeDocDeltaP(float pDocIn, float pDocOut);
float computeDpfDeltaP(float pDpfIn, float pDpfOut);   // also fix duplicate param name
float computeDocDeltaT(float tDocIn, float tDocOut);
float computeDpfDeltaT(float tDocOut, float tDpfOut);

float calculateSV(float flow_kgph, float pDocIn, float tDocIn, float volume_m3);

void computeDerivedValues();   // no parameters - uses globals


void Flow_rate_input();
float readTemperature(uint8_t pin);
float readPressure(uint8_t pin);

void updateFaultRegister();

bool isTempHigh(); 
bool isTempLow();
bool isDocDpHigh();
bool isDpfDpHigh();

#endif