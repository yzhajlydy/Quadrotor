#ifndef __HMC5883L_H
#define __HMC5883L_H

#include "includes.h"

//-----HMC5883L器件地址-----//
#define HMC5883L_DEVICE		0x3C
#define HMC5883L_DEVICE_ID	0x48	// 身份寄存器A

//-----HMC5883寄存器地址-----//
#define HMC5883L_Reg00		0x00
#define HMC5883L_Reg01		0x01
#define HMC5883L_Reg02		0x02
#define HMC5883L_Reg03		0x03
#define HMC5883L_Reg04		0x04
#define HMC5883L_Reg05		0x05
#define HMC5883L_Reg06		0x06
#define HMC5883L_Reg07		0x07
#define HMC5883L_Reg08		0x08
#define HMC5883L_Reg09		0x09
#define HMC5883L_Reg0A		0x0A
#define HMC5883L_Reg0B		0x0B
#define HMC5883L_Reg0C		0x0C

//-----HMC5883硬补偿-----//
#define XOFFSETM	80
#define YOFFSETM	-172
#define ZOFFSETM	-183

typedef struct _MAG_Tag		// 电子罗盘结构体
{
	int16_t magRaw[3];		// 电子罗盘原始数据
	int16_t magFilter[3];	// 电子罗盘滤波后数据
}MAG_Def;

//-----外部变量声明-----//
extern MAG_Def mag;			// 电子罗盘数据

//-----外部函数声明-----//
extern uint8_t HMC5883L_Init(void);		// 初始化HMC5883L

#endif
