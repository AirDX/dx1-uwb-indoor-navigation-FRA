#include "Arduino.h"

extern bool OK_SDCARD;
// Functions
void checkExist(void);
void init_SD_record(void);
bool open_SD_file(void);
bool close_SD_file(void);
void SD_record(float *DATA, int NbData, uint16_t secs, uint8_t sw_Val);
