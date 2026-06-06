#ifndef __MOTORS_H
#define __MOTORS_H

#include "includes.h"

//-----变量声明-----//
extern int16_t Motors[4];	// 电机PWM输出

//-----函数声明-----//
extern void WriteMotors(const int16_t throttle);	// 电机输出

#endif
