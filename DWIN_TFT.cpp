#include <HardwareSerial.h>
#include "DWIN_TFT.h"

HardwareSerial dgus(2);

#define DGUS_RX 16
#define DGUS_TX 17



// ================== SEND 32-BIT NUMBER ==================
void writeVP_Long(uint16_t vp, float value)
{
  int32_t scaled = (int32_t)(value * 100.0);

  uint16_t highWord = (scaled >> 16) & 0xFFFF;
  uint16_t lowWord  = scaled & 0xFFFF;

  uint8_t frame[10] = {
    0x5A, 0xA5,
    0x07,
    0x82,
    (uint8_t)(vp >> 8),
    (uint8_t)(vp & 0xFF),
    (uint8_t)(highWord >> 8),
    (uint8_t)(highWord & 0xFF),
    (uint8_t)(lowWord >> 8),
    (uint8_t)(lowWord & 0xFF)
  };

  dgus.write(frame, 10);
}

void writeVP_Long_2(uint16_t vp, float value)
{
  int32_t scaled = (int32_t)value;   // ❗ NO multiply

  uint16_t highWord = (scaled >> 16) & 0xFFFF;
  uint16_t lowWord  = scaled & 0xFFFF;

  uint8_t frame[10] = {
    0x5A, 0xA5,
    0x07,
    0x82,
    (uint8_t)(vp >> 8),
    (uint8_t)(vp & 0xFF),
    (uint8_t)(highWord >> 8),
    (uint8_t)(highWord & 0xFF),
    (uint8_t)(lowWord >> 8),
    (uint8_t)(lowWord & 0xFF)
  };

  dgus.write(frame, 10);
}


// ================== SEND ASCII TEXT ==================
void writeVP_Text(uint16_t vp, const char* text, uint8_t maxLen)
{
  uint8_t textLen = strlen(text);
  if (textLen > maxLen) textLen = maxLen;

  uint8_t len = maxLen + 3;

  dgus.write(0x5A);
  dgus.write(0xA5);
  dgus.write(len);
  dgus.write(0x82);
  dgus.write(vp >> 8);
  dgus.write(vp & 0xFF);

  for (int i = 0; i < textLen; i++)
    dgus.write(text[i]);

  for (int i = textLen; i < maxLen; i++)
    dgus.write(' ');
}


// ================== READ FROM DGUS ==================
float readDGUS()
{
  static uint8_t buffer[64];
  static uint8_t index = 0;
  static uint8_t expectedLen = 0;

  while (dgus.available()) {
    uint8_t b = dgus.read();

    if (index == 0 && b != 0x5A) continue;
    if (index == 1 && b != 0xA5) { index = 0; continue; }

    buffer[index++] = b;

    if (index == 3) {
      expectedLen = buffer[2] + 3;
      if (expectedLen > sizeof(buffer)) {
        index = 0;
        return NAN;     // ✅ FIXED
      }
    }

    if (index == expectedLen) {
      float val = parseDGUSFrame(buffer, expectedLen);
      index = 0;
      return val;      // ✅ FIXED
    }
  }

  return NAN;          // ✅ REQUIRED fallback
}



// ================== PARSE RECEIVED FRAME ==================
float parseDGUSFrame(uint8_t *buf, uint8_t len)
{
  if (buf[3] != 0x83) return NAN;   // Only VP return frames

  uint16_t vp = (buf[4] << 8) | buf[5];
  uint8_t dataType = buf[6];

  // Handle 32-bit numeric data
  if (dataType == 0x02 && len >= 11) {
    uint32_t raw =
      ((uint32_t)buf[7] << 24) |
      ((uint32_t)buf[8] << 16) |
      ((uint32_t)buf[9] << 8)  |
      (uint32_t)buf[10];

    float value = raw / 100.0;

    Serial.print("VP 0x");
    Serial.print(vp, HEX);
    Serial.print(" = ");
    Serial.println(value, 2);

    return value;   // ✅ FIXED
  }

  return NAN;       // ✅ REQUIRED fallback
}
