#include <Arduino.h>
#include "Global.h"

uint8_t g_cur_pin = ESC_PIN[0];

uint8_t serial_rx[300] = {0};

bool Enable4Way = false;
