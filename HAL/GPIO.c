#include "includes.h"

/*************************************
函数名:	void GPIO_Configuration(void)
说明:	GPIO配置
入口:	无
出口:	无
备注:	无
*************************************/
void GPIO_Configuration(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/* LED */
	/*
		*	LED1(LEVEL,Green)		-->	PB3
		*	LED2(TILT,Blue)			-->	PB4
		*	LED3(GPS1,White)		-->	PA12
		*	LED4(GPS2,Yellow)		-->	PC0
		*	LED5(AUX1,Red)			-->	PC1
		*	LED6(AUX2,Blue)			-->	PC2
		*	LED7(AUX3,Green)		-->	PC3
		*	LED8(AUX4,Yellow)		-->	PC4
	*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	GPIO_SetBits(GPIOB, GPIO_Pin_3 | GPIO_Pin_4);	// 熄灯
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	GPIO_SetBits(GPIOA, GPIO_Pin_12);				// 熄灯
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	GPIO_SetBits(GPIOC, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4);	// 熄灯
	
	/* OLED */
	/*
		*	OLED_D0(SPI3_SCK)		-->	PC10
		*	OLED_D1(SPI3_MOSI)		-->	PC12
		*	OLED_RST				-->	PA15
		*	OLED_DC					-->	PC11
		*	OLED_CS					-->	NC
	*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_SPI3);		// 将SPI3接到AF6上
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource12, GPIO_AF_SPI3);

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	/* RC */
	/*
		*	RC_Pitch	-->	PA8	-->	TIM1_CH1
		*	RC_Roll		-->	PA9	-->	TIM1_CH2
		*	RC_Yaw		-->	PA10-->	TIM1_CH3
		*	RC_Throttle	-->	PA11-->	TIM1_CH4
		*	RC_Aux1		-->	PC6	-->	TIM8_CH1
		*	RC_Aux2		-->	PC7	-->	TIM8_CH2
		*	RC_Aux3		-->	PC8	-->	TIM8_CH3
		*	RC_Aux4		-->	PC9	-->	TIM8_CH4
	*/
	GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_TIM1);		// 将TIM1接到AF2上
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_TIM1);		// 将TIM1接到AF2上
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_TIM1);	// 将TIM1接到AF2上
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource11, GPIO_AF_TIM1);	// 将TIM1接到AF2上
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_TIM8);		// 将TIM8接到AF3上
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_TIM8);		// 将TIM8接到AF3上
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource8, GPIO_AF_TIM8);		// 将TIM8接到AF3上
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource9, GPIO_AF_TIM8);		// 将TIM8接到AF3上
	
	/* PWM */
	/*
		*	MOTOR1		-->	PA6	-->	TIM3_CH1
		*	MOTOR2		-->	PA7	-->	TIM3_CH2
		*	MOTOR3		-->	PB0	-->	TIM3_CH3
		*	MOTOR4		-->	PB1	-->	TIM3_CH4
	*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);		// 将TIM3接到AF2上
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);		// 将TIM3接到AF2上 
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource0, GPIO_AF_TIM3);		// 将TIM3接到AF2上
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource1, GPIO_AF_TIM3);		// 将TIM3接到AF2上 
	
	/* IMU */
	/*
		*	IMU_SCL		-->	PB10
		*	IMU_SDA		-->	PB11
		*	IMU_INT		-->	PC5
	*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;				// 输出模式
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;				// 推挽输出
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;			// 100MHz反转频率
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;			// 无上下拉
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
#if defined(USART2_GNSS)
	/* USART2 */
	/*
		* USART2_TX		-->	PA2
		* USART2_RX		-->	PA3
	*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);		// 将USART2接到AF7上
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);		// 将USART2接到AF7上
#endif

#if defined(USART1_DEBUG)
	/* USART1 */
	/*	
		*	USART1_TX	-->	PB6
		*	USART1_RX	-->	PB7
		*	USART1_AUX	-->	PB5
	*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_USART1);		// 将USART1接到AF7上
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_USART1);		// 将USART1接到AF7上
#endif

#if defined(USART4_DEBUG)
	/* USART4 */
	/*	
		*	USART4_TX	-->	PA0
		*	USART4_RX	-->	PA1
	*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_UART4);		// 将USART4接到AF8上
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_UART4);		// 将USART4接到AF8上
#endif
}
