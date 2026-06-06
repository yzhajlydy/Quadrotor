#ifndef __POSCONTROL_H
#define __POSCONTROL_H

#include "includes.h"

//-----XY轴-----//
enum _AXISIndex_eTag
{
	X,	// x axis
	Y,	// y axis
	Z	// z axis
};

//-----位置运动限制参数-----//
#define MAX_UP_POS			100.0f		// 垂直最大定高误差(cm)
#define MIN_DOWN_POS		100.0f		// 垂直最低定位高度(cm)
#define MAX_CLIMB_RATE		300.0f		// 最大爬升速率(cm/s)
#define MAX_DESCENT_RATE	150.0f		// 最大下降速率(cm/s)
#define MAX_CLIMB_ACC		2000.0f		// 最大爬升加速度(cm/s/s)
#define MAX_DESCENT_ACC		1000.0f		// 最大下降加速度(cm/s/s)
#define MAX_XY_LEASH		100.0f		// xy最大束缚距离(cm),xy目标位置距离当前位置不会超过这个距离
#define MAX_XY_SPEED		300.0f		// xy最大水平速度
#define MAX_XY_ACCEL		900.0f		// xy最大水平加速度

//-----定高参数-----//
#define HOVER_THROTTLE		1400	// 悬停油门
#define DEADZONE_THROTTLE	70		// 死区油门范围
#define THROTTLE_DEADZONE_UP	(RC_MID_VALUE + DEADZONE_THROTTLE)	// 油门摇杆超过该值,则以恒定速度上升
#define THROTTLE_DEADZONE_DOWN	(RC_MID_VALUE - DEADZONE_THROTTLE)	// 油门摇杆低于该值,则以恒定速度下降

//-----油门与PWM参数-----//
#define MIN_PWM_LIMIT		1000	// 最小PWM电机输出
#define MAX_PWM_LIMIT		2000	// 最大PWM电机输出
#define MIN_THR_LIMIT		0
#define MAX_THR_LIMIT		1800	// 最大油门输出
#define INTEGRAL_THR		1200	// 上电积分油门,当且仅当油门给定大于该值,才引入积分,避免初始状态进入积分状态累加误差

//-----外部函数声明-----//
extern void XY_Control(float rc_in[], float pos_ctl_out[]);	// xy水平面位置控制
extern void Z_Control(uint16_t rc_throttle_in);				// z轴位置控制,即定高

#endif
