#ifndef __IIC_H
#define __IIC_H

#include "includes.h"

/* IMU(MPU6050 + HMC5883L + MS5611) */
/*
	*	IMU_SCL	-->	PB10
	*	IMU_SDA	-->	PB11
	*	IMU_INT	-->	PC5
*/

//-----IO方向设置-----//
#define SDA_IN()	{GPIOB->MODER &= 0xFF3FFFFF;}								// 输入模式
#define SDA_OUT()	{GPIOB->MODER &= 0xFF3FFFFF; GPIOB->MODER |= 0x00400000;}	// 输出模式

//-----IO操作函数-----// 
#define IIC_SCL_H	(GPIOB->BSRRL = GPIO_Pin_10)	// SCL_H PB10
#define IIC_SCL_L	(GPIOB->BSRRH = GPIO_Pin_10)	// SCL_L PB10
#define IIC_SDA_H	(GPIOB->BSRRL = GPIO_Pin_11)	// SDA_H PB11
#define IIC_SDA_L	(GPIOB->BSRRH = GPIO_Pin_11)	// SDA_L PB11
#define READ_SDA	GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_11)	// 输入SDA

#endif
