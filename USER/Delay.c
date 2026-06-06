#include "includes.h"

static uint8_t  g_fac_us = 0;		// us定时因子
static uint16_t g_fac_ms = 0;		// ms定时因子

/*****************************************************
函数名:	void Delay_Init(void)
说明:	延迟初始化
入口:	无
出口:	无
备注:	使用SysTick时钟进行延迟,请务必使用8MHz外部晶振
******************************************************/
void Delay_Init(void)
{
	SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);	// 选择外部时钟HCLK/8
	g_fac_us = SystemCoreClock / 8000000;					// 时钟的1/8
	g_fac_ms = (uint16_t)g_fac_us * 1000;					// 延迟因子
}

/*********************************************************
函数名:	void Delay_us(uint32_t nus)
说明:	us延迟
入口:	uint32_t nus  输入延迟的us,最大范围为(2^24/fac_us)
出口:	无
备注:	使用SysTick时钟进行延迟,请务必使用8MHz外部晶振
**********************************************************/
void Delay_us(uint32_t nus)
{
	uint32_t temp;
	
	SysTick->LOAD = nus * g_fac_us;
	SysTick->VAL = 0x00;							// 清空计数器
	SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk ;		// 开始倒数
	do
	{
		temp = SysTick->CTRL;
	}
	while (temp & 0x01 && !(temp & (1 << 16)));		// 等待时间到达
	SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;		// 关闭计数器
	SysTick->VAL = 0x00;							// 清空计数器
}

/**************************************************************
函数名:	void Delay_ms(uint16_t nms)
说明:	ms延迟
入口:	16 nms  输入延迟的ms,最大范围为(0xffffff*8*1000/SYSCLK)
出口:	无
备注:	8MHz时的最大延迟为1864ms
***************************************************************/
void Delay_ms(uint16_t nms)
{
	uint32_t temp;
	
	SysTick->LOAD = (uint32_t)nms*g_fac_ms;			// 时间加载,SysTick->LOAD为24bit
	SysTick->VAL = 0x00;							// 清空计数器
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk ;		// 开始倒数
	do
	{
		temp=SysTick->CTRL;
	}
	while (temp & 0x01 && !(temp & (1 << 16)));		// 等待时间到达
	SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;		// 关闭计数器
	SysTick->VAL = 0x00;							// 清空计数器
}
