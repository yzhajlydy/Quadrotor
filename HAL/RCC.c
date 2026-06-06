#include "includes.h"

//-----定义时钟结构体-----//
RCC_ClocksTypeDef RCC_ClockFreq;

/************************************
函数名:	void RCC_Configuration(void)
说明:	RCC时钟配置
入口:	无
出口:	无
备注:	无
*************************************/
void RCC_Configuration(void)
{
//	SystemInit();		// 源自system_stm32f4xx.c文件,如果需要更改PLL等设置,这里可以自定义时钟初始化函数再初始化一遍
						// 因为在启动代码(stm32f40_41xx.s)已经将SystemInit()嵌入进去
	/***************************************************
	获取RCC的信息,调试用
	请参考RCC_ClocksTypeDef结构体的内容,当时钟配置完成后,
	里面变量的值就直接反映了器件各个部分的运行频率
	****************************************************/
	RCC_GetClocksFreq(&RCC_ClockFreq);
	
	/* 这个配置可使外部晶振停振的时候,产生一个NMI中断,不需要用的可屏蔽掉 */
//	RCC_ClockSecuritySystemCmd(ENABLE);
	
	/* GPIO时钟 */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | 
							RCC_AHB1Periph_GPIOB |
							RCC_AHB1Periph_GPIOC |
							RCC_AHB1Periph_GPIOD
							//RCC_AHB1Periph_GPIOE |
							//RCC_AHB1Periph_GPIOF |
							/*RCC_AHB1Periph_GPIOG*/, ENABLE);	// 使能GPIOA,B,C,D,E,F,G时钟
	
	/* TIMx时钟 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);
	
#if defined(USART2_GNSS)
	/* USART时钟 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	/* DMA时钟 */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);
#endif

#if defined(USART1_DEBUG)
	/* USART时钟 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	/* DMA时钟 */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);
#endif
	
#if defined(USART4_DEBUG)
	/* USART时钟 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);
	/* DMA时钟 */
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);
#endif
	/* SPI时钟 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI3, ENABLE);
}
