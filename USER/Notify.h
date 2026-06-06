#ifndef __NOTIFY_H
#define __NOTIFY_H

/* LED */
/*
	*	LED1(LEVEL,Green)		-->	PD2
	*	LED2(TILT,Blue)			-->	PB3
	*	LED3(GPS1,White)		-->	PB4
	*	LED4(GPS2,Yellow)		-->	PC0
	*	LED5(AUX1,Red)			-->	PC1
	*	LED6(AUX2,Blue)			-->	PC2
	*	LED7(AUX3,Green)		-->	PC3
	*	LED8(AUX4,Yellow)		-->	PC4
*/
#define LED_LEVEL(x)	(x ? (GPIOD->BSRRL = GPIO_Pin_2) : (GPIOD->BSRRH = GPIO_Pin_2))
#define LED_TILT(x)		(x ? (GPIOB->BSRRL = GPIO_Pin_3) : (GPIOB->BSRRH = GPIO_Pin_3))
#define LED_GPS1(x)		(x ? (GPIOB->BSRRL = GPIO_Pin_4) : (GPIOB->BSRRH = GPIO_Pin_4))
#define LED_GPS2(x)		(x ? (GPIOC->BSRRL = GPIO_Pin_0) : (GPIOC->BSRRH = GPIO_Pin_0))
#define LED_AUX1(x)		(x ? (GPIOC->BSRRL = GPIO_Pin_1) : (GPIOC->BSRRH = GPIO_Pin_1))
#define LED_AUX2(x)		(x ? (GPIOC->BSRRL = GPIO_Pin_2) : (GPIOC->BSRRH = GPIO_Pin_2))
#define LED_AUX3(x)		(x ? (GPIOC->BSRRL = GPIO_Pin_3) : (GPIOC->BSRRH = GPIO_Pin_3))
#define LED_AUX4(x)		(x ? (GPIOC->BSRRL = GPIO_Pin_4) : (GPIOC->BSRRH = GPIO_Pin_4))

#endif
