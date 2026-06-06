#ifndef __MS5611_H
#define __MS5611_H

#include "includes.h"

//-----MS5611设备地址-----//
#define MS5611_DEVICE			0xEE	// MS5611设备地址,CSB的反码

//-----MS5611命令-----//
#define MS5611_RST				0x1E	// 复位命令
#define MS5611_D1_OSR_256		0x40	// 温度
#define MS5611_D1_OSR_512		0x42
#define MS5611_D1_OSR_1024		0x44
#define MS5611_D1_OSR_2048		0x46
#define MS5611_D1_OSR_4096		0x48
#define MS5611_D2_OSR_256		0x50	// 压强
#define MS5611_D2_OSR_512		0x52
#define MS5611_D2_OSR_1024		0x54
#define MS5611_D2_OSR_2048		0x56
#define MS5611_D2_OSR_4096		0x58
#define MS5611_ADC_RD			0x00
#define MS5611_PROM_RD			0xA0
#define MS5611_PROM_CRC			0xAE

//-----气压计索引枚举-----//
enum _BaroIndex_Tag
{
	HOME,		// HOME值(压强,高度,温度)
	CURRENT		// 当前值(压强,高度,温度)
};

//-----气压计-----//
struct _Baro_Tag
{
	uint32_t pre[2];	// 压强
	float alt[2];		// 换算得到的高度(cm)
	int32_t temp[2];	// 温度
};

//-----变量声明-----//
extern struct _Baro_Tag baro;	// 气压计结构体

//-----函数声明-----//
extern uint8_t MS5611_Init(void);	// MS5611初始化

#endif
