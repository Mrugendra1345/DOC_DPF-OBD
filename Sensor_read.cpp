# include <Sensor_read.h>
#include <Calculation.h>

extern float tDocIn, tDocOut, tDpfOut, tAmb;
extern float pDocIn, pDocOut, pDpfOut;
extern float dT_DOC, dT_DPF;
extern float dP_DOC, dP_DPF; 
extern float pDocIn_kpa ,  pDocOut_kpa , pDpfOut_kpa , dP_DOC_kpa , dP_DPF_kpa;





enum SensorStep {
    STEP_T_DOC_IN = 0,
    STEP_T_DOC_OUT,
    STEP_T_DPF_OUT,
    STEP_T_AMB,
    STEP_P_DOC_IN,
    STEP_P_DOC_OUT,
    STEP_P_DPF_OUT,
    STEP_COMPUTE,       // derived values + fault check
    STEP_DONE,
    SENSOR_STEP_COUNT
};

// ------- Raw sensor storage (before LPF) -------
static float raw_tDocIn  = 0.0f;
static float raw_tDocOut = 0.0f;
static float raw_tDpfOut = 0.0f;
static float raw_tAmb    = 0.0f;
static float raw_pDocIn  = 0.0f;
static float raw_pDocOut = 0.0f;
static float raw_pDpfOut = 0.0f;

// ------- Timing -------
const uint16_t SENSOR_STEP_INTERVAL_MS = 50;   // ms between each step
static SensorStep sensorStep      = STEP_T_DOC_IN;
static unsigned long lastStepTime = 0;
 bool sensorsReady          = false;      // true once first full cycle done

// ============================================================
//  taskSensors()  — call this every loop(), replaces old one
// ============================================================




void taskSensors()
{
    unsigned long now = millis();

    if (now - lastStepTime < SENSOR_STEP_INTERVAL_MS)
        return;

    lastStepTime = now;

    switch (sensorStep)
    {
        // ---------- Temperatures ----------
        case STEP_T_DOC_IN:
            raw_tDocIn = readTemperature(T_DOC_IN_PIN);

            if (!sensorsReady)
                tDocIn = raw_tDocIn;                          // first boot: no filter yet
            else
                tDocIn = LPF_ALPHA * raw_tDocIn + (1.0f - LPF_ALPHA) * tDocIn;

            sensorStep = STEP_T_DOC_OUT;
            break;

        case STEP_T_DOC_OUT:
            raw_tDocOut = readTemperature(T_DOC_OUT_PIN);

            if (!sensorsReady)
                tDocOut = raw_tDocOut;
            else
                tDocOut = LPF_ALPHA * raw_tDocOut + (1.0f - LPF_ALPHA) * tDocOut;

            sensorStep = STEP_T_DPF_OUT;
            break;

        case STEP_T_DPF_OUT:
            raw_tDpfOut = readTemperature(T_DPF_OUT_PIN);

            if (!sensorsReady)
                tDpfOut = raw_tDpfOut;
            else
                tDpfOut = LPF_ALPHA * raw_tDpfOut + (1.0f - LPF_ALPHA) * tDpfOut;

            sensorStep = STEP_T_AMB;
            break;

        case STEP_T_AMB:
            raw_tAmb = readTemperature(T_AMBIENT_PIN);

            if (!sensorsReady)
                tAmb = raw_tAmb;
            else
                tAmb = LPF_ALPHA * raw_tAmb + (1.0f - LPF_ALPHA) * tAmb;

            sensorStep = STEP_P_DOC_IN;
            break;

        // ---------- Pressures ----------
        case STEP_P_DOC_IN:
            raw_pDocIn = readPressure(P_DOC_IN_PIN);

            if (!sensorsReady)
                pDocIn = raw_pDocIn;
            else
                pDocIn = LPF_ALPHA * raw_pDocIn + (1.0f - LPF_ALPHA) * pDocIn;

            pDocIn_kpa = pDocIn / 10.0f;
            sensorStep = STEP_P_DOC_OUT;
            break;

        case STEP_P_DOC_OUT:
            raw_pDocOut = readPressure(P_DOC_OUT_PIN);

            if (!sensorsReady)
                pDocOut = raw_pDocOut;
            else
                pDocOut = LPF_ALPHA * raw_pDocOut + (1.0f - LPF_ALPHA) * pDocOut;

            pDocOut_kpa = pDocOut / 10.0f;
            sensorStep  = STEP_P_DPF_OUT;
            break;

        case STEP_P_DPF_OUT:
            raw_pDpfOut = readPressure(P_DPF_OUT_PIN);

            if (!sensorsReady)
                pDpfOut = raw_pDpfOut;
            else
                pDpfOut = LPF_ALPHA * raw_pDpfOut + (1.0f - LPF_ALPHA) * pDpfOut;

            pDpfOut_kpa = pDpfOut / 10.0f;
            sensorStep  = STEP_COMPUTE;
            break;

        // ---------- Derived values ----------
        case STEP_COMPUTE:
            // computeDerivedValues() calculates dP_DOC, dP_DPF, dT_DOC, dT_DPF, SV
            // from the already-filtered tDocIn, tDocOut, pDocIn, pDocOut etc.
            // So dP_DOC and dP_DPF are automatically smooth — no extra LPF needed.
            computeDerivedValues();
            updateFaultRegister();

            sensorsReady = true;
            sensorStep   = STEP_T_DOC_IN;   // restart cycle

            break;

        default:
            sensorStep = STEP_T_DOC_IN;
            break;
    }
}



