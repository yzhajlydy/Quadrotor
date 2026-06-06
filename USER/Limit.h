#ifndef __LIMIT_H
#define __LIMIT_H

#include "stm32f4xx.h"

//-----外部函数声明-----//
extern float Constrain_float(float value, const float limit_Low, const float limit_High);			// 限幅函数float
extern int16_t Constrain_int(int16_t value, const int16_t limit_Low, const int16_t limit_High);		// 限幅函数int

#endif
