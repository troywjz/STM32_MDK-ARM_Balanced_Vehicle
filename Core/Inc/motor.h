#ifndef _MOTOR_H
#define _MOTOR_H

#include "stm32f1xx_hal.h"
#include "main.h"

void Load(int motor1, int motor2);
void Limit(int *motoA, int *motoB);

#endif
