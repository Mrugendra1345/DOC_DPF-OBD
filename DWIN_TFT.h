#ifndef DWIN_TFT_H
#define DWIN_TFT_H

#include <Arduino.h>
#include <HardwareSerial.h>   // 🔥 REQUIRED

extern HardwareSerial dgus;

// ===== DGUS Core =====
float readDGUS();
float parseDGUSFrame(uint8_t *buf, uint8_t len);

// ===== Write APIs =====
void writeVP_Text(uint16_t vp, const char* text, uint8_t maxLen);
void writeVP_Long(uint16_t vp, float value);
void writeVP_Long_2(uint16_t vp, float value);

#endif
