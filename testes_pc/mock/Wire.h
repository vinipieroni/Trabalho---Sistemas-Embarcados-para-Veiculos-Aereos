#pragma once
#include "Arduino.h"
struct TwoWire{ void begin(); void beginTransmission(int); uint8_t endTransmission(); uint8_t requestFrom(int,int);
 int available(); int read(); size_t write(uint8_t); void setWireTimeout(uint32_t,bool); };
extern TwoWire Wire;
