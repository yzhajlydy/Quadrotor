#ifndef  INCLUDES_MODULES_PRESENT
#define  INCLUDES_MODULES_PRESENT

/*
*********************************************************************************************************
*                                                 OS
*********************************************************************************************************
*/

#include  "os.h"

/*
*********************************************************************************************************
*                                              LIBRARIES
*********************************************************************************************************
*/

#include  <cpu.h>
//#include  <lib_def.h>
//#include  <lib_ascii.h>
//#include  <lib_math.h>
//#include  <lib_mem.h>
//#include  <lib_str.h>

/*
*********************************************************************************************************
*                                              APP / BSP
*********************************************************************************************************
*/
#include  "stm32f4xx.h"
#include  "arm_math.h"		// CMSIS DSP库

#include  "Config.h"		// 功能选择<必须放在前面,里面的条件编译用于后面c文件的变量定义和函数定义>
#include  <app_cfg.h>		// 任务,消息,信号,事件标志配置
#include  <bsp.h>			// 板极支持库

#include  "Hal.h"			// 硬件库
#include  "IIC.h"			// IIC库
#include  "DMA.h"			// DMA库
#include  "USART.h"			// 串口
#include  "Delay.h"			// 延迟函数

#include  "MPU6050.h"		// IMU驱动
#include  "HMC5883L.h"		// 电子罗盘驱动
#include  "MS5611.h"		// 气压计驱动
#include  "GNSS.h"			// GNSS
#include  "OLED.h"			// OLED调试屏
#include  "RC.h"			// 遥控器

#include  "AHRS.h"			// AHRS算法
#include  "AttControl.h"	// 姿态控制
#include  "PosEstimate.h"	// 位置估计
#include  "PosControl.h"	// 位置控制
#include  "Motors.h"		// 电机输出

#include  "Filter.h"		// 滤波器
#include  "Limit.h"			// 限制函数

#include  "ParaDebug.h"		// 参数调试
#include  "Notify.h"		// 系统状态通知

#endif
