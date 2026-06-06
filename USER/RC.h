#ifndef __RC_H
#define __RC_H

#include "includes.h"

//-----RC通道数-----//
#define CHANNELS	8

//-----RC遥控器输出值-----//
#define RC_MAX_VALUE		2020
#define RC_MID_VALUE		1517
#define RC_MIN_VALUE		1015
#define RC_OFFLINE_VALUE	 760	// 遥控器未接收到信号时,油门输出该值
#define RC_THROTTLE_CHECK	1100	// 油门低于该值,不输出PWM,用于解锁和加锁

//-----控制限制参数-----//
#define MAX_ANGLE	30.0f			// 飞行器pitch和roll的最大控制角度,单位:deg
#define MAX_YAW		90.0f			// Yaw最大控制角度,单位:deg
									// 在无头模式下,此时为90deg/s的设定角速度

//-----K系数,用来计算摇杆和控制角度、速度的关系-----//
#define K_COFF_ANGLE (MAX_ANGLE / (float)(RC_MAX_VALUE - RC_MID_VALUE))
#define K_COFF_YAW (MAX_YAW / (float)(RC_MAX_VALUE - RC_MID_VALUE))
#define K_COFF_XYSPEED (MAX_XY_SPEED / (float)(RC_MAX_VALUE - RC_MID_VALUE))

//-----RC索引枚举-----//
enum _RCIndex_Tag
{
	PITCH,			// 倾仰角->x轴
	ROLL,			// 横滚角->y轴
	YAW,			// 偏航角->z轴
	THROTTLE,		// 油门
	AUX1,
	AUX2,			// 6通
	
#if CHANNELS >= 7	// 7通
	AUX3,
#endif
	
#if CHANNELS >= 8	// 8通
	AUX4
#endif
};

//-----RC遥控器捕获值-----//
struct _Capture_Tag
{
	uint16_t OnDuty;	// 占空比时间,单位us
	uint16_t cap_done;	// 捕获完成
};

//-----外部变量声明-----//
extern struct _Capture_Tag RC_Values[CHANNELS];	// RC遥控器捕获值
extern uint16_t RC[CHANNELS];					// RC遥控器输出

#endif
