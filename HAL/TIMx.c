#include "includes.h"

//-----PWM宏定义-----//
#define PWM_WIDTH	3000	// 单位us,亦即电调输入的信号周期
#define INIT_PWM	0		// 初始化PWM

/*************************************
函数名:	void TIMx_Configuration(void)
说明:	TIMx配置
入口:	无
出口:	无
备注:	TIM1/8	-->	1MHz clock
		TIM3	-->	1MHz clock
		PWM频率为1/PWM_WIDTH
*************************************/
void TIM_Configuration(void)
{
	TIM_ICInitTypeDef  TIM_ICInitStructure;							// TIM定时器输入捕捉结构体
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;					// TIM定时器初始化结构体
	TIM_OCInitTypeDef  TIM_OCInitStructure;							// TIM定时器输出结构体
	uint16_t prescalerValue = (uint16_t) (SystemCoreClock / 1000000) - 1;		// 1MHz
	
	/* TIM8定时配置 */
	/*
		* 重设TIM8定时时钟,为了保证计数器的值和占空比保持一致
		* 即计数器为2000,表示现在高电平时间为2000us
	*/
	TIM_TimeBaseStructure.TIM_Period = 65535; 						// 设定计数器自动重装值 
	TIM_TimeBaseStructure.TIM_Prescaler = 0; 						// 预分频器   
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; 		// 设置时钟分割:TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;  	// TIM向上计数模式
	TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure); 				// 根据TIM_TimeBaseInitStruct中指定的参数初始化TIMx的时间基数单位
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure); 				// 根据TIM_TimeBaseInitStruct中指定的参数初始化TIMx的时间基数单位
	
	TIM_PrescalerConfig(TIM8, prescalerValue, TIM_PSCReloadMode_Immediate);		// 预分频
	TIM_PrescalerConfig(TIM1, prescalerValue, TIM_PSCReloadMode_Immediate);
	
	/* TIM8输入捕获配置 */
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
	TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;		// 上升沿捕获
	TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;	// 直连中断
	TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;			// 不分频
	TIM_ICInitStructure.TIM_ICFilter = 0x00;
	TIM_ICInit(TIM8, &TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
	TIM_ICInit(TIM8, &TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_3;
	TIM_ICInit(TIM8, &TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_4;
	TIM_ICInit(TIM8, &TIM_ICInitStructure);
	
	/* TIM1输入捕获配置 */
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
	TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;		// 上升沿捕获
	TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;	// 直连中断
	TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;			// 不分频
	TIM_ICInitStructure.TIM_ICFilter = 0x00;
	TIM_ICInit(TIM1, &TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
	TIM_ICInit(TIM1, &TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_3;
	TIM_ICInit(TIM1, &TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_4;
	TIM_ICInit(TIM1, &TIM_ICInitStructure);
	
	/* TIM3PWM输出 */
	TIM_TimeBaseStructure.TIM_Period = PWM_WIDTH;					// 设定计数器自动重装值 
	TIM_TimeBaseStructure.TIM_Prescaler = 0;						// 预分频器
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;			// 设置时钟分割:TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;		// TIM向上计数模式
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure); 				// 根据TIM_TimeBaseInitStruct中指定的参数初始化TIMx的时间基数单位
	
	prescalerValue = (uint16_t) ((SystemCoreClock / 2) / 1000000) - 1;	// 注意TIM2/3/4/5挂接在APB1总线上,所以频率比APB2小一倍,为HCLK/2
	TIM_PrescalerConfig(TIM3, prescalerValue, TIM_PSCReloadMode_Immediate);		// 预分频,1MHz
	
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse = INIT_PWM;						// 初始化PWM高电平时间为INIT_PWMus
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OC1Init(TIM3, &TIM_OCInitStructure);
	TIM_OC2Init(TIM3, &TIM_OCInitStructure);
	TIM_OC3Init(TIM3, &TIM_OCInitStructure);
	TIM_OC4Init(TIM3, &TIM_OCInitStructure);
	
	TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);				// 输出比较预装载
	TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
	TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
	TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);
	
	TIM_ARRPreloadConfig(TIM3, ENABLE);
	
	/* 定时器使能与中断 */
	TIM_ITConfig(TIM1, TIM_IT_CC1 | TIM_IT_CC2 | TIM_IT_CC3 | TIM_IT_CC4, ENABLE);	// 使能TIM1捕获中断
	TIM_ITConfig(TIM8, TIM_IT_CC1 | TIM_IT_CC2 | TIM_IT_CC3 | TIM_IT_CC4, ENABLE);  // 使能TIM8捕获中断
	
	TIM_Cmd(TIM1, ENABLE);		// 使能TIM1
	TIM_Cmd(TIM3, ENABLE);		// 使能TIM3
	TIM_Cmd(TIM8, ENABLE);		// 使能TIM8
}
