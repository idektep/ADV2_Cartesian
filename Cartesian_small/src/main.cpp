#include <Arduino.h>
#include "motor_control.h"
#include "Path_functions.h"

void setup()
{

  Serial.begin(115200);
  motorSetup(10000, 2500); // 2500 คือ 2500 step/s ยกกำลัง 2


  homePosition();









}

void loop()
{
   receiveSerialCommand();
}