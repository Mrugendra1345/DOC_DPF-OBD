
#include "Calculation.h"
#include "DWIN_TFT.h"


float readTemperature(uint8_t pin)
{
    const int samples = 10;
    uint32_t sum = 0;

    for (int i = 0; i < samples; i++)
    {
        sum += analogRead(pin);
        delayMicroseconds(200);   // small settling delay
    }

    float adc = sum / (float)samples;

    // Convert ADC to temperature (0–600°C mapping)
    return (adc / 4095.0f) * 600.0f;
}


float readPressure(uint8_t pin) {
    const int samples = 10;
    int sum = 0;
    for (int i = 0; i < samples; i++) {
        sum += analogRead(pin);
        delayMicroseconds(200);
    }
    float adc = sum / (float)samples;
    float voltage = (adc / 4095.0) * 3.3;
    
    const float V_MIN = 0.66;
    const float V_MAX = 3.30;
    const float P_MAX = 100.0;
    
    if (voltage <= V_MIN) return 0;
    if (voltage >= V_MAX) return P_MAX;
    return ((voltage - V_MIN) / (V_MAX - V_MIN)) * P_MAX;
}


void computeDerivedValues() {
    dP_DOC = computeDocDeltaP(pDocIn, pDocOut);
    dP_DPF = computeDpfDeltaP(pDpfOut, pDocOut);
    dT_DOC = computeDocDeltaT(tDocIn, tDocOut);
    dT_DPF = computeDpfDeltaT(tDocOut, tDpfOut);
    dP_DOC_kpa = dP_DOC / 10;
    dP_DPF_kpa = dP_DPF / 10;
    soot_mass_proxy = dP_DPF - p_clean_dpf;
    SV = calculateSV(flow_kgph, pDocIn, tDocIn, volume);
}




float computeDelta(float a, float b, bool reverse = false) {
    return reverse ? b - a : a - b;
}


float computeDocDeltaP(float pDocIn, float pDocOut) {
    return computeDelta(pDocIn, pDocOut,true);
}

float computeDpfDeltaP(float pDpfIn, float pDpfOut) {
    return computeDelta(pDpfIn, pDpfOut,true);
}

float computeDocDeltaT(float tDocIn, float tDocOut) {
    return computeDelta(tDocIn, tDocOut, true);
}

float computeDpfDeltaT(float tDocOut, float tDpfOut) {
    return computeDelta(tDocOut, tDpfOut, true);
}


void Flow_rate_input() {
    int i = 0;
    float temp_sum = 0;
    while (i < 6) {
        float val = readDGUS();
        if (!isnan(val)) {
            flow_rate[i] = val;
            // Clear keyboard VP after success
            writeVP_Long(0x2000, 0.00);
            writeVP_Long(0x3000, 0.00);
            i++; 
        }
        delay(20); 
    }
    
    volume = flow_rate[5] / 100.0;
    
    for (int j = 0; j < 5; j++) {
        Serial.print(flow_rate[j]);
        Serial.print(" | ");
        temp_sum += flow_rate[j];
    }
    
    flow_kgph = temp_sum / 5.0;
    
    Serial.print("Volume:" ); Serial.print(volume,5);
    Serial.print(" Avg flow: "); Serial.println(flow_kgph);
}


float calculateSV(float flow_kgph,
                  float pDocIn,
                  float tDocIn,
                  float volume_m3)
{
    // Unit conversions
    float flow_kgps = flow_kgph / SEC_PER_HOUR;      // kg/s
    float temp_k    = tDocIn + 273.15f;              // K

    // Convert ΔP → absolute pressure
    float pressure_abs_mbar = ATM_PRESS_MBAR + pDocIn;
    float pressure_pa       = pressure_abs_mbar * 100.0f; // Pa

    // Volumetric flow rate (m³/s) from ideal gas law
    float vol_flow_m3ps =
        (flow_kgps * GAS_CONSTANT * temp_k) / pressure_pa;

    // Space Velocity (h⁻¹)
    float sv = (vol_flow_m3ps * SEC_PER_HOUR) / volume_m3;

    return sv;
}

void updateFaultRegister() {
    faultReg = 0;
    if (isTempLow())      faultReg |= FAULT_TEMP_LOW_BIT;
    if (isTempHigh())     faultReg |= FAULT_TEMP_HIGH_BIT;
    if (isDocDpHigh())    faultReg |= FAULT_DP_DOC_HIGH_BIT;
    if (isDpfDpHigh())    faultReg |= FAULT_DP_DPF_HIGH_BIT;
}


bool isTempHigh()  { return tDocOut > 550; }
bool isTempLow()   { return tDocIn < 250; }
bool isDocDpHigh() { return dP_DOC > 50.0; }
bool isDpfDpHigh() { return dP_DPF > 80.0; }