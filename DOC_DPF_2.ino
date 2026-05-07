#include <Wire.h>
#include <Arduino.h>
#include "DWIN_TFT.h"
#include <RTClib.h>
#include "LOGGING.h"
#include <LittleFS.h>
#include <math.h>
#include "Calculation.h"  
#include <Sensor_read.h>
#include <Preferences.h>





#define DGUS_RX 16
#define DGUS_TX 17

#define BTN 4
#define DOUBLE_TAP_WINDOW  400     // ms
#define LONG_PRESS_TIME   1500    // 
#define BTN_PRESS_TIME   200   
//------------------------------Variables----------------------------------------
float tDocIn, tDocOut, tDpfOut, tAmb;
float pDocIn, pDocOut, pDpfOut;
float dP_DOC, dP_DPF, SV;
float dT_DOC, dT_DPF, volume;
int Hour,Min,Sec;
float pDocIn_kpa ,  pDocOut_kpa , pDpfOut_kpa , dP_DOC_kpa , dP_DPF_kpa;
unsigned long lastLogMillis = 0;
const unsigned long LOG_INTERVAL = 60000;  // 1 minute
unsigned long lastRTC     = 0;
unsigned long lastSensor  = 0;
unsigned long lastDisplay = 0;
unsigned long lastLog     = 0;




//-------------------------------------------------------------------------------------------



// --- New Constants for Adaptive Logic ---
const float P_PERMANENT_CLEAN = 1.5f;   
const float DP_TOLERANCE      = 0.5f;    
const float SOOT_TRIGGER_VAL  = 15.0f;   

const float SOOT_K            = 0.25f;   
const float T_REF             = 298.0f;  
  

// --- New Tracking Variables ---
float p_clean_dpf       = P_PERMANENT_CLEAN;
float soot_mass_proxy   = 0.0f;
float ash_buildup_index = 0.0f;

bool regenActive   = false;
bool regenComplete = false;
bool baselineLearned = false;

unsigned long stableTimer = 0;
unsigned long regenTimer  = 0;


// debounce time (ms)

bool btnLastState = HIGH;
unsigned long btnLastMillis = 0;
uint8_t comm = 0;


bool flowEntered = false;


float flow_rate[6];
float flow_kgph = 0;          // kg/h
     

Preferences prefs;

//------------------------------Prototype----------------------------------------
float readTemperature(uint8_t pin);
float readPressure(uint8_t pin);


void readAllSensors();
void Display_values();


void Flow_rate_input();




void handleState();

void displayFaults();
void resetDisplayContext();





int Rtc_time();
void log_memory();





void logEveryMinute();


void checkDpfRegen();
void displayRegenStatus();
void handleButton();
void taskRTC();
void taskSensors();
void taskDisplay();
void taskLogger();


enum SystemState {
    INIT_READ,
    NORMAL_OPERATION,
    Log_display,
    del_log,
    FAULT_STATE
};

SystemState currentState = INIT_READ;
RTC_DS3231 rtc;

//--------------------------fault-------------------------------------
typedef uint16_t FaultRegister;
FaultRegister faultReg = 0;
FaultRegister lastFaultReg = 0;

#define FAULT_TEMP_LOW_BIT   (1 << 0)
#define FAULT_TEMP_HIGH_BIT  (1 << 1)
#define FAULT_DP_DOC_HIGH_BIT (1 << 2)
#define FAULT_DP_DPF_HIGH_BIT (1 << 3)

extern bool sensorsReady;

/* ================== SETUP ================== */
void setup() {
    Serial.begin(115200);
    analogReadResolution(12);
    dgus.begin(115200, SERIAL_8N1, DGUS_RX, DGUS_TX);
    Serial.println("DGUS UART started");
     // rtc.begin();
    //rtc.adjust(DateTime(2026, 2, 21, 12, 32, 0)); 
   
     // --- Preferences / NVS init ---
    prefs.begin("dpf_data", false); // namespace "dpf_data", RW mode
    p_clean_dpf = prefs.getFloat("baseline", P_PERMANENT_CLEAN);
    ash_buildup_index = prefs.getFloat("ash", 0.0f);

    Serial.print("Loaded baseline: "); Serial.println(p_clean_dpf);
    Serial.print("Loaded ash index: "); Serial.println(ash_buildup_index);
    
    
  
   if (!rtc.begin()) {
    Serial.println("RTC NOT FOUND");
    while (1);
   }

   if (rtc.lostPower()) {
    Serial.println("RTC lost power");
   }

    pinMode(BTN, INPUT_PULLUP);

    if (!LittleFS.begin(FORMAT_SPIFFS_IF_FAILED)) {
    Serial.println("SPIFFS Mount Failed");
    return;
        }
    if (!LittleFS.exists("/time.csv")) {
        writeFile(LittleFS, "/time.csv",
            "Hours,Min,Sec,tDocIn,tDocOut,tDpfOut,tAmb,pDocIn,pDocOut,pDpfOut,dP_DOC,dP_DPF,SV,dT_DOC,dT_DPF\r\n");

        }


  }
    


void loop() {
    handleState();
 
    delay(10);
}

void handleState() {
    switch (currentState) {
        case INIT_READ:
                taskSensors();           // always run every loop
                if (!flowEntered) {
                    Flow_rate_input();   // only once
                    flowEntered = true;
                    }
                if (sensorsReady && flowEntered) {
                    resetDisplayContext();
                    currentState = NORMAL_OPERATION;
                    }
                break;

        case NORMAL_OPERATION:
                taskRTC();
                taskSensors();
                learnCleanBaseline();
                checkDpfRegen();
                displayRegenStatus();
                taskLogger();

                if (faultReg != 0) {
                currentState = FAULT_STATE;
                } else {
                taskDisplay();
                    }

                handleButton();
                break;

        case Log_display:
            {
                static bool shown = false;

                if (!shown)
                {
                readFile(LittleFS, "/time.csv");   // or partial read
                shown = true;
                }

    // Exit Log_display after short time OR button press
                if (millis() - btnLastMillis > 2000)
                {
                    shown = false;
                    currentState = NORMAL_OPERATION;
                }
                    break;
            }


        case FAULT_STATE:
    taskSensors();
    updateFaultRegister();

    if (faultReg == 0) {
        resetDisplayContext();
        currentState = NORMAL_OPERATION;
    } else {
        taskSensors();
        checkDpfRegen();
        Display_values();
        displayFaults();
    }
    break;

    case del_log:
    deleteFile(LittleFS, "/time.csv");
    writeFile(LittleFS, "/time.csv",
              "Hours,Min,Sec,tDocIn,tDocOut,tDpfOut,tAmb,"
              "pDocIn,pDocOut,pDpfOut,dP_DOC,dP_DPF,SV,"
              "dT_DOC,dT_DPF\r\n");
    currentState = NORMAL_OPERATION;
    break;


    }
}




void Display_values() {
    writeVP_Long(0x4000, tDocIn);
    writeVP_Long(0x5000, tDocOut);
    writeVP_Long(0x6000, tDpfOut);
    writeVP_Long(0x7000, pDocIn);
    writeVP_Long(0x8000, pDocOut);
    writeVP_Long(0x9000, pDpfOut);
    writeVP_Long(0x0A00, dT_DOC);
    writeVP_Long(0x0B00, dT_DPF);
    long sv_scaled = (long)SV;   // truncate decimal
    writeVP_Long_2(0x0C00, sv_scaled);
    writeVP_Long(0x0D00, dP_DOC);
    writeVP_Long(0x0E00, dP_DPF);
    writeVP_Long(0x0F00, soot_mass_proxy );
}




void resetDisplayContext() {
    writeVP_Text(0x1400, "                    ", 20);
    writeVP_Text(0x1500, "                    ", 20);
    writeVP_Text(0x1600, "                    ", 20);
    writeVP_Text(0x1700, "                    ", 20);
    writeVP_Text(0x1100, "                    ", 20);
    writeVP_Text(0x1200, "                    ", 20);
    writeVP_Text(0x1300, "                    ", 20);

}

void displayFaults() {

    writeVP_Text(0x1100, "Fault", 6);

    // ---- Temp High ----
    if (faultReg & FAULT_TEMP_HIGH_BIT)
        writeVP_Text(0x1400, "DOC_Temp high       ", 20);
    else
        writeVP_Text(0x1400, "                    ", 20);

    // ---- Temp Low ----
    if (faultReg & FAULT_TEMP_LOW_BIT)
        writeVP_Text(0x1500, "DOC_Temp low        ", 20);
    else
        writeVP_Text(0x1500, "                    ", 20);

    // ---- DPF DP High ----
    if (faultReg & FAULT_DP_DPF_HIGH_BIT)
        writeVP_Text(0x1600, "DPF block           ", 20);
    else
        writeVP_Text(0x1600, "                    ", 20);

    // ---- DOC DP High ----
    if (faultReg & FAULT_DP_DOC_HIGH_BIT)
        writeVP_Text(0x1700, "DOC block           ", 20);
    else
        writeVP_Text(0x1700, "                    ", 20);

    
}





int Rtc_time()
{
    DateTime now = rtc.now();

    Hour = now.hour();
    Min   = now.minute();
    Sec   = now.second();

    Serial.print(Hour);
    Serial.print(":");
    Serial.print(Min);
    Serial.print(":");
    Serial.print(Sec);
    Serial.print("\n");

     
    return 1;

}


void log_memory()
{
    char data[200];
    
    
        snprintf(data, sizeof(data),
                 "%02d:%02d:%02d,%0.2f,%0.2f,%0.2f,%0.2f,%0.2f,%0.2f,%0.2f,%0.2f,%0.2f,%.2f,%0.2f,%0.2f\r\n",
                Hour, Min, Sec,
                tDocIn, tDocOut, tDpfOut, tAmb,
                 pDocIn, pDocOut, pDpfOut,
                dP_DOC, dP_DPF, SV,
                dT_DOC, dT_DPF); 
        appendFile(LittleFS, "/time.csv", data);
        

   
}

void taskRTC() {
    if (millis() - lastRTC >= 1000) {
        lastRTC = millis();
        Rtc_time();
    }
}



void taskDisplay() {
    if (millis() - lastDisplay >= 300) {
        lastDisplay = millis();
        Display_values();
        displayRegenStatus();        
    }
}

void taskLogger() {
    if (millis() - lastLog >= 60000) {
        lastLog = millis();
        log_memory();
    }
}




void handleButton()
{
    static uint8_t tapCount = 0;
    static unsigned long firstTapTime = 0;
    static unsigned long pressStartTime = 0;
    static bool longPressTriggered = false;

    bool btnState = digitalRead(BTN);
    unsigned long now = millis();

    /* ---------- Button pressed ---------- */
    if (btnLastState == HIGH && btnState == LOW)
    {
        if (now - btnLastMillis > BTN_PRESS_TIME)
        {
            btnLastMillis = now;
            pressStartTime = now;
            longPressTriggered = false;
        }
    }

    /* ---------- Button held ---------- */
    if (btnState == LOW && !longPressTriggered)
    {
        if (now - pressStartTime >= LONG_PRESS_TIME)
        {
            // ✅ LONG PRESS → erase log
            longPressTriggered = true;
            tapCount = 0;
        
            // ⚠️ Do NOT do SPIFFS here
            currentState = del_log;   // let state machine handle it
        }
    }

    /* ---------- Button released ---------- */
    if (btnLastState == LOW && btnState == HIGH)
    {
        if (!longPressTriggered)
        {
            // Count tap for single tap
            tapCount = 1;
            firstTapTime = now;
        }
    }

    /* ---------- Evaluate single tap ---------- */
    if (tapCount == 1 && (now - firstTapTime > DOUBLE_TAP_WINDOW))
    {
        currentState = Log_display;
        tapCount = 0;
    }

    btnLastState = btnState;
}


void learnCleanBaseline()
{
    if (baselineLearned)
        return;

    bool tempNormal = (tDpfOut < 350.0f);
    bool tempGradientStable = (abs(dT_DPF) < 50.0f);

    if (tempNormal && tempGradientStable)
    {
        if (stableTimer == 0)
            stableTimer = millis();

        if (millis() - stableTimer > 10000)
        {
            p_clean_dpf = dP_DPF;

            if (p_clean_dpf < P_PERMANENT_CLEAN)
                p_clean_dpf = P_PERMANENT_CLEAN;

            baselineLearned = true;

            prefs.putFloat("baseline", p_clean_dpf);
            prefs.putFloat("ash", ash_buildup_index);


            Serial.println(">>> CLEAN BASELINE LEARNED <<<");
            Serial.print("Baseline: ");
            Serial.println(p_clean_dpf);
        }
    }
    else
    {
        stableTimer = 0;
    }
}

/* ====================================================== */

void checkDpfRegen()
{
    float T_K = tDpfOut + 273.15f;
    float dP_corrected = dP_DPF * (T_REF / T_K);

    float dp_soot = dP_corrected - p_clean_dpf;
    if (dp_soot < 0.0f)
        dp_soot = 0.0f;

    soot_mass_proxy = dp_soot * SOOT_K;

    bool tempHigh     = (tDpfOut >= 500.0f);
    bool tempGradient = (dT_DPF  >= 30.0f);
    bool sootLoaded   = (dp_soot >= SOOT_TRIGGER_VAL);

    static float regenMinDP = 1000.0f;

    /* ----------- START REGEN ----------- */
    if (!regenActive)
    {
        if (sootLoaded && tempHigh && tempGradient)
        {
            if (regenTimer == 0)
                regenTimer = millis();

            if (millis() - regenTimer > 3000)   // 3 sec confirmation
            {
                regenActive = true;
                regenComplete = false;
                regenMinDP = dP_corrected;
                regenTimer = 0;

                Serial.println(">>> REGEN STARTED <<<");
            }
        }
        else
        {
            regenTimer = 0;
        }
    }

    /* ----------- DURING REGEN ----------- */
    else
    {
        if (dP_corrected < regenMinDP)
            regenMinDP = dP_corrected;

        float targetExit = p_clean_dpf + DP_TOLERANCE;

        if (dP_corrected <= targetExit)
        {
            regenActive = false;
            regenComplete = true;

            if (regenMinDP > p_clean_dpf)
                p_clean_dpf = regenMinDP;

            if (p_clean_dpf < P_PERMANENT_CLEAN)
                p_clean_dpf = P_PERMANENT_CLEAN;

            ash_buildup_index = p_clean_dpf - P_PERMANENT_CLEAN;
            prefs.putFloat("ash", ash_buildup_index);
            
            Serial.println(">>> REGEN COMPLETED <<<");

                
               
        }
    }

    /* ----------- SAFETY ----------- */
    if (tDpfOut > 700.0f)
    {
        Serial.println("!!! OVER TEMP WARNING !!!");
    }

    /* ----------- DEBUG OUTPUT ----------- */

}


void displayRegenStatus() {
    
static unsigned long regenDoneTimer = 0;
    if (regenActive) {
        writeVP_Text(0x1400, "REGEN ACTIVE    ", 16);
        regenDoneTimer = 0;
    }

    else if (regenComplete) {
        writeVP_Text(0x1400, "REGEN DONE      ", 16);
        if (regenDoneTimer == 0) regenDoneTimer = millis();

        if (millis() - regenDoneTimer > 30000) {  // show for 30 seconds
            regenComplete = false;
            regenDoneTimer = 0;
            
             }
        }

    else{
    writeVP_Text(0x1400, "SYSTEM MONITOR  ", 16);
    }

} 






