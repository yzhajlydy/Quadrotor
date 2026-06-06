#ifndef __POSESTIMATE_H
#define __POSESTIMATE_H

#include "includes.h"

#define GNSS_FAILED_TIMEOUT	120		// GNSS模块未输出超时,120*5ms=600ms

//-----高度反馈回路补偿系数-----//
// K_ACC, K_VEL, K_POS满足三阶补偿关系:设时间常数T
// K_POS = 3 / T
// K_VEL = 3 / (T * T)
// K_ACC = 1 / (T * T * T)
#define TIME_CONTANST_XY	1.0f
#define TIME_CONTANST_Z		5.0f
#define K_ACC_XY 	(1.0f / (TIME_CONTANST_XY * TIME_CONTANST_XY * TIME_CONTANST_XY))	// XY加速度反馈系数
#define K_ACC_Z 	(1.0f / (TIME_CONTANST_Z * TIME_CONTANST_Z * TIME_CONTANST_Z))		// Z加速度反馈系数
#define K_VEL_XY	(3.0f / (TIME_CONTANST_XY * TIME_CONTANST_XY))						// XY速度反馈系数,1.0
#define K_VEL_Z		(3.0f / (TIME_CONTANST_Z * TIME_CONTANST_Z))						// Z速度反馈系数
#define K_POS_XY	(3.0f / TIME_CONTANST_XY)											// XY位置反馈系数,3.0
#define K_POS_Z		(3.0f / TIME_CONTANST_Z)											// Z位置反馈系数

//-----机体位置与速度、加速度(单位:cm,cm/s,cm/s/s)-----//
typedef struct _Position_Tag
{
	float pos[3];		// 三轴位置估计,earth frame
	float vel[3];		// 三轴速度估计,earth frame
	float acc[3];		// 三轴加速度,earth frame
	float baroalt;		// 气压计计算得来的高度,earth frame
	float gps_xy[2];	// GNSS模块的XY位置(cm),earth frame
	int32_t home_pos[3];// HOME位置,earth frame
}Position_Def;

//-----外部变量声明-----//
extern struct _Position_Tag location;	// 机体位置与速度、加速度

#endif
