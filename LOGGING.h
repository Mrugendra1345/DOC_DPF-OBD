#ifndef LOGGING_H
#define LOGGING_H

#include <Arduino.h>
#include "FS.h"
#include "LittleFS.h"

#define FORMAT_SPIFFS_IF_FAILED true

void readFile(fs::FS &fs, const char *path);
void writeFile(fs::FS &fs, const char *path, const char *message);
void appendFile(fs::FS &fs, const char *path, const char *message);
void deleteFile(fs::FS &fs, const char *path);

#endif
