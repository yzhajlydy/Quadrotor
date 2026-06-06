#ifndef __CONTROL_H
#define __CONTROL_H

#include "includes.h"

//-----ACRO模式下的Yaw速率系数-----//
// 值越大,四轴旋转速度越快
#define ACRO_YAW_P	4.0f

//-----PID索引枚举-----//
enum _PIDIndex_eTag
{
	PIDPITCH,		// pitch角度pid
	PIDROLL,		// roll角度pid
	PIDYAW,			// yaw角度pid
	PIDLEVEL,		// 角速度环pid
	PIDRATEYAW,		// yaw角速度pid
	PIDALTZ,		// 垂直高度pid
	PIDVELZ,		// 垂直速率pid
	PIDACCZ,		// 垂直加速度pid
	PIDXYPOS,		// xy位置pid
	PIDXYVEL,		// xy速度pid
	PIDITEMS		// 用于定义pid的数组个数
};

//-----系统标志-----//
union _Flags_uTag
{
	unsigned int flags;
	struct
	{
		unsigned char RC_ONLINE:1;			// RC遥控器在线标志
		unsigned char ARMED:1;				// 飞控解锁标志
		unsigned char HORIZON_MODE:1;		// 水平模式飞行标志
		unsigned char HEADING_MODE:1;		// 航向飞行模式标志
		unsigned char ALT_HOLD_MODE:1;		// 高度保持模式标志
		unsigned char GPS_HOME_MODE:1;		// GPS返航模式标志
		unsigned char GPS_HOLD_MODE:1;		// GPS定点模式标志
		unsigned char HGS_CTL_MODE:1;		// HGS体感控制标志
		unsigned char HGS_DEBUG_MODE:1;		// HGS调试模式
	};
};

//-----PID参数结构体-----//
struct _PIDParam_Tag
{
	float Kp;		// P系数
	float Ki;		// I系数
	float Kd;		// D系数
};

//-----误差组-----//
struct _ErrorsGroup_Tag
{
	float ef_angle[3];		// 三轴角度误差		<地理坐标系>
	float bf_angle[3];		// 三轴角度误差		<载体坐标系>
	float bf_angleRate[3];	// 三轴角速度误差	<载体坐标系>
	float vel[3];			// 三轴速度误差
	float pos[3];			// 三轴位置误差
	float acc[3];			// 三轴加速度误差
};

//-----PID输出组-----//
struct _outputPID_Tag
{
	int16_t att_PID[3];		// 三轴姿态PID
	int16_t alt_PID;		// 定高PID
	int16_t thr_PID;		// 油门PID
};

//-----HGS体感控制-----//
struct _HGS_Control_Tag
{
	float angle[3];			// 三轴姿态
	float pos[3];			// 三轴位置
};

//-----外部变量声明-----//
extern union _Flags_uTag f;						// 系统标志
extern struct _PIDParam_Tag pid[PIDITEMS];		// PID参数
extern struct _ErrorsGroup_Tag error;			// 误差组
extern struct _outputPID_Tag outputPID;			// PID输出组
extern struct _HGS_Control_Tag HGSRef;			// HGS体感控制给定

//-----外部函数声明-----//
extern void Att_Control(float angle_Ref[]);		// 姿态控制

#endif
