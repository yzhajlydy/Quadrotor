#ifndef __OLED_H
#define __OLED_H

#include "includes.h"

/* OLED */
/*
	*	OLED_D0(SPI3_SCK)		-->	PC10
	*	OLED_D1(SPI3_MOSI)		-->	PC12
	*	OLED_RST				-->	PA15
	*	OLED_DC					-->	PC11
	*	OLED_CS					-->	NC
*/

//-----ASCII字符大小-----//
#define ASCII_WIDTH		6
#define ASCII_HEIGHT	12

//-----OLED屏幕坐标范围-----//
#define MAX_X_POS	128
#define MAX_Y_POS	64

//-----OLED端口定义-----//
#define OLED_RST_Clr()	(GPIOA->BSRRH = GPIO_Pin_15)	// PA15
#define OLED_RST_Set()	(GPIOA->BSRRL = GPIO_Pin_15)	// PA15

#define OLED_DC_Clr()	(GPIOC->BSRRH = GPIO_Pin_11)	// PC11
#define OLED_DC_Set()	(GPIOC->BSRRL = GPIO_Pin_11)	// PC11

#define OLED_CMD	0	// 写命令
#define OLED_DATA	1	// 写数据

//-----外部任务声明-----//
extern void OLED_Init(void);											// 初始化OLED
extern void OLED_Clear(void);											// 清屏函数
extern void OLED_ShowString(uint8_t x, uint8_t y, const uint8_t *p);	// 显示字符串

#endif
