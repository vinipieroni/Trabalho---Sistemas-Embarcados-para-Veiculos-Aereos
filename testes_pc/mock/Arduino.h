#pragma once
#include <stdint.h>
#include <math.h>
#include <stdlib.h>
typedef uint8_t byte; typedef bool boolean;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#ifndef PI
#define PI 3.14159265358979
#endif
#define F(x) x
#define ISR(v) void v(void)
extern volatile uint8_t TWBR,DDRD,DDRB,PORTD,PORTB,PINB,PCICR,PCMSK0;
#define PCIE0 0
#define PCINT0 0
#define PCINT1 1
#define PCINT2 2
#define PCINT3 3
#define B11110000 0xF0
#define B00001111 0x0F
#define B00110000 0x30
#define B11101111 0xEF
#define B11011111 0xDF
#define B10111111 0xBF
#define B01111111 0x7F
#define B00000001 0x01
#define B00000010 0x02
#define B00000100 0x04
#define B00001000 0x08
#define B00010000 0x10
#define B00100000 0x20
#define B01000000 0x40
#define B10000000 0x80
unsigned long micros(); unsigned long millis(); void delay(unsigned long); void delayMicroseconds(unsigned int);
void digitalWrite(uint8_t,uint8_t); int digitalRead(uint8_t); int analogRead(uint8_t); void pinMode(uint8_t,uint8_t);
void noInterrupts(); void interrupts();
