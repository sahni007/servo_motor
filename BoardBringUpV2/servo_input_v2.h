#ifndef SERVO_INPUT_V2_H
#define SERVO_INPUT_V2_H

#include "motor_command.h"

void ServoInputV2_Init(void);
void ServoInputV2_Read(MotorCommand *command1, MotorCommand *command2);

#endif
