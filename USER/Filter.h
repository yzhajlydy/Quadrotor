#ifndef __FILTER_H
#define __FILTER_H

#include "includes.h"

//-----窗口滑动滤波深度-----//
#define FILTER_DELAY_MAG	4

//-----Butterworth1-order滤波器系数索引枚举-----//
enum _ButterCoff1dIndex_Tag
{
	BUTTERGYRO,			// 3轴陀螺仪
	BUTTERVELER,		// 速度误差
	BUTTERACCER,		// 加速度误差
	BUTTERGYRODTERM,	// 陀螺仪D项
	BUTTER1DITEMS
};

//-----Butterworth2-order滤波器系数索引枚举-----//
enum _ButterCoff2dIndex_Tag
{
	BUTTERACC,		// 3轴加速度计
	BUTTERBAROALT,	// 气压计高度
	BUTTER2DITEMS
};

//-----Butterworth 2-order滤波器系数-----//
struct _ButterWorth2d_Coff_Tag
{
	float b[3];		// b(1) + b(2)z^-1 + ... + b(nb+1)z^-nb
	float a[3];		// 1 + a(2)z^-1 + ... + a(na+1)z^-na
};

//-----Butterworth 1-order滤波器系数-----//
struct _ButterWorth1d_Coff_Tag
{
	float b[2];		// b(1) + b(2)z^-1 + ... + b(nb+1)z^-nb
	float a[2];		// 1 + a(2)z^-1 + ... + a(na+1)z^-na
};

//-----加速度计2阶Butterworth-----//
struct _ButterWorth2d_Acc_Tag
{
	int16_t input[3];		// 历史输入,0最先,2最后
	int16_t output[3];		// 历史输出,0最先,2最后
};

//-----陀螺仪1阶Butterworth-----//
struct _ButterWorth1d_Gyro_Tag
{
	int16_t input[2];		// 历史输入,0最先,1最后
	int16_t output[2];		// 历史输出,0最先,1最后
};

//-----函数声明-----//
extern void IMU_Filter(void);		// IMU滤波
extern void MAG_Filter(void);		// 电子罗盘滤波
extern float LPButter_Vel_Error(float curr_input);		// 垂直速度误差低通滤波
extern float LPButter_Acc_Error(float curr_input);		// 垂直加速度误差低通滤波
extern float LPButter_BaroAlt(float curr_input);		// 气压计高度低通滤波器

#endif
