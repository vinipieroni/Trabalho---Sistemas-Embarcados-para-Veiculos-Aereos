// Testes do controlador de voo no PC (sem Arduino).
// As funcoes do Arduino (micros, Wire, EEPROM...) sao substituidas por versoes falsas,
// e o tempo (t_now) e controlado pelo teste para simular perda de sinal, falha de I2C etc.
// Rodar com: sh testes_pc/rodar_testes.sh
#include "Arduino.h"
#include "Wire.h"
#include "EEPROM.h"
#include <stdio.h>
volatile uint8_t TWBR,DDRD,DDRB,PORTD,PORTB,PINB,PCICR,PCMSK0;
unsigned long t_now=0; unsigned long micros(){return t_now;} unsigned long millis(){return t_now/1000;}
void delay(unsigned long){} void delayMicroseconds(unsigned int){} void digitalWrite(uint8_t,uint8_t){} int digitalRead(uint8_t){return 0;}
int analogRead(uint8_t){return 0;} void pinMode(uint8_t,uint8_t){} void noInterrupts(){} void interrupts(){}
TwoWire Wire; void TwoWire::begin(){} void TwoWire::beginTransmission(int){} uint8_t TwoWire::endTransmission(){return 0;}
int wire_ok=1; uint8_t TwoWire::requestFrom(int,int n){return wire_ok?n:0;} int TwoWire::available(){return 0;} int TwoWire::read(){return 0;}
size_t TwoWire::write(uint8_t){return 1;} void TwoWire::setWireTimeout(uint32_t,bool){}
EEPROMClass EEPROM; uint8_t EEPROMClass::read(int){return 0;} void EEPROMClass::write(int,uint8_t){}
#define setup fc_setup
#define loop fc_loop
#include "fc_gerado.cpp"
#undef setup
#undef loop
int fails=0; void check(bool c,const char*m){printf("%s %s\n",c?"OK  ":"FAIL",m); if(!c)fails++;}
int main(){
  // pulse filter
  current_time=1000; store_receiver_pulse(1,1500); check(receiver_input[1]==1500,"pulso valido aceito");
  store_receiver_pulse(1,50); check(receiver_input[1]==1500,"glitch de 50us descartado");
  store_receiver_pulse(1,15000); check(receiver_input[1]==1500,"pulso de 15000us descartado");
  // failsafe: armed, signal present
  t_now=200000; for(int i=1;i<=4;i++)receiver_last_pulse[i]=t_now-20000;
  start=2; receiver_input_channel_3=1600; receiver_input_channel_1=1800;
  check_failsafe(); check(!failsafe_active && receiver_input_channel_3==1600,"com sinal: nada muda");
  // lose signal on ch 2
  receiver_last_pulse[2]=t_now-150000; check_failsafe();
  check(failsafe_active,"150ms sem pulso: failsafe ativo");
  check(receiver_input_channel_1==1500 && receiver_input_channel_4==1500,"sticks centralizados");
  check(receiver_input_channel_3==FAILSAFE_THROTTLE,"throttle limitado");
  check(start==2,"ainda armado antes de 3s");
  t_now+=3100000; check_failsafe(); check(start==0,"desarmado depois de 3s");
  // not armed: cannot arm
  start=1; check_failsafe(); check(start==0,"sem sinal nao arma");
  // signal back
  for(int i=1;i<=4;i++)receiver_last_pulse[i]=t_now; check_failsafe(); check(!failsafe_active,"sinal voltou: failsafe sai");
  // IMU error
  eeprom_data[31]=1; start=2; wire_ok=0; for(int i=0;i<IMU_MAX_ERRORS-1;i++)gyro_signalen();
  check(start==2,"24 falhas I2C: ainda armado");
  gyro_signalen(); check(start==0,"25 falhas I2C: desarma");
  wire_ok=1; gyro_signalen(); check(imu_error_count==0,"leitura ok zera contador");
  // D on measurement: setpoint step gives no D kick
  gyro_roll_input=0; pid_last_roll_input=0; pid_i_mem_roll=0; pid_roll_setpoint=50; calculate_pid();
  check(fabs(pid_output_roll - (-50*pid_p_gain_roll + pid_i_gain_roll*-50))<1e-3,"degrau no setpoint: sem chute do D");
  printf("constantes: %.7f %.9f\n",GYRO_ANGLE_FACTOR,GYRO_ANGLE_FACTOR_RAD);
  return fails;
}
