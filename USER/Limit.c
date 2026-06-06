#include "includes.h"

/*****************************************************************************************
函数名:	float Constrain_float(float value, const float limit_Low, const float limit_High)
说明:	限幅函数
入口:	float value				需要被限幅的值
		const float limit_Low	限幅下限
		const float limit_High	限幅上限
出口:	float					被限幅以后的值
备注:	无
*****************************************************************************************/
float Constrain_float(float value, const float limit_Low, const float limit_High)
{
	if (value >= limit_High)
		value = limit_High;
	else if (value <= limit_Low)
		value = limit_Low;
	return value;
}

/***********************************************************************************************
函数名:	int16_t Constrain_int(int16_t value, const int16_t limit_Low, const int16_t limit_High)
说明:	限幅函数
入口:	int16_t value				需要被限幅的值
		const int16_t limit_Low		限幅下限
		const int16_t limit_High	限幅上限
出口:	int16_t						被限幅以后的值
备注:	无
**********************************************************************************************/
int16_t Constrain_int(int16_t value, const int16_t limit_Low, const int16_t limit_High)
{
	if (value >= limit_High)
		value = limit_High;
	else if (value <= limit_Low)
		value = limit_Low;
	return value;
}
