#include "includes.h"

/*****************************
函数名:	void ChipHalInit(void)
说明:	片内硬件初始化
入口:	无
出口:	无
备注:	无
*****************************/
void ChipHal_Init(void)
{
	RCC_Configuration();		// 初始化RCC
	NVIC_Configuration();		// 初始化NVIC
	GPIO_Configuration();		// 初始化GPIO
	TIM_Configuration();		// 初始化TIM
	USART_Configuration();		// 初始化USART
	SPI_Configuration();		// 初始化SPI
	IIC_Init();					// 初始化IIC
	
	Delay_Init();				// 延迟函数初始化,只能在硬件初始化中使用
}

/********************************
函数名:	void ChipOutHalInit(void)
说明:	片外硬件初始化
入口:	无
出口:	无
备注:	无
********************************/
void ChipOutHal_Init(void)
{
	/* OLED初始化 */
	OLED_Init();
	
	/* MPU6050初始化 */
	if (!MPU6050_Init())
	{
		while(1)
		{
			OLED_ShowString(0, 0, (uint8_t *)"MPU6050 failed");
			Delay_ms(500);
			OLED_Clear();
			Delay_ms(500);
		}
	}
	else
		OLED_ShowString(0, 0, (uint8_t *)"MPU6050 ... OK");
	
	/* HMC5883L初始化 */
	if (!HMC5883L_Init())
	{
		while(1)
		{
			OLED_ShowString(0, 0, (uint8_t *)"HMC5883L failed");
			Delay_ms(500);
			OLED_Clear();
			Delay_ms(500);
		}
	}
	else
		OLED_ShowString(0, 1, (uint8_t *)"HMC5883L ... OK");
	
	/* MS5611初始化 */
	if (!MS5611_Init())
	{
		while(1)
		{
			OLED_ShowString(0, 0, (uint8_t *)"MS5611 failed");
			Delay_ms(500);
			OLED_Clear();
			Delay_ms(500);
		}
	}
	else
		OLED_ShowString(0, 2, (uint8_t *)"MS5611 ... OK");
}
