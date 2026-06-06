#ifndef __DELAY_H
#define __DELAY_H

#include "includes.h"

//-----外部函数声明-----//
extern void Delay_Init(void);		//延迟初始化
extern void Delay_ms(uint16_t nms);	//ms延迟
extern void Delay_us(uint32_t nus);	//us延迟

#endif
