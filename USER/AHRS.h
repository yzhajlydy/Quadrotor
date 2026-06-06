#ifndef __AHRS_H
#define __AHRS_H

#include "includes.h"

//-----弧度制转化-----//
#define DEG2RAD (PI / 180.0f)
#define RAD2DEG (180.0f / PI)

//-----控制周期-----//
#define CNTLCYCLE	(AHRS_TASK_RATE / 1000.0f) // 单位s

//-----机体姿态-----//
struct _Attitude_Tag
{
	float q[4];			// 姿态四元数
	float angle[3];		// 三轴欧拉角
};

//-----变量声明-----//
extern struct _Attitude_Tag att;			// 机体姿态
extern arm_matrix_instance_f32 Kalman_q;	// Kalman四元数估计

//-----函数声明-----//
extern void Init_Kalman_Filter(void);		// Kalman滤波初始化

#endif
