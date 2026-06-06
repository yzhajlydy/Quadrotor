#include "includes.h"

/************************
	* 功能选择在Config.h中
************************/

/***
//-------------------------------------------------------------------//
	*		四旋翼飞行器飞控板V4.0	武汉科技大学  By.Nemo
	*		CSDN博客: http://blog.csdn.net/nemol1990
	*
	*		MCU: 	STM32F405RGT6  168MHz + FPU
	*		OS:		uCOS-III V3.04.04 www.micrium.com
	*
	*		接口映射表:
	*		IMU(MPU6050 + HMC5883L + MS5611):
	*				IMU_SCL						-->	PB10
	*				IMU_SDA						-->	PB11
	*				IMU_INT						-->	PC5
	*		OLED:
	*				OLED_D0						-->	PC10
	*				OLED_D1						-->	PC12
	*				OLED_RST					-->	PA15
	*				OLED_DC						-->	PC11
	*				OLED_CS						-->	NC
	*		电调输出:
	*				MOTOR1						-->	PA6	-->	TIM3_CH1
	*				MOTOR2						-->	PA7	-->	TIM3_CH2
	*				MOTOR3						-->	PB0	-->	TIM3_CH3
	*				MOTOR4						-->	PB1	-->	TIM3_CH4
	*		RC输入:
	*				RC_Pitch					-->	PA8	-->	TIM1_CH1
	*				RC_Roll						-->	PA9	-->	TIM1_CH2
	*				RC_Yaw						-->	PA10-->	TIM1_CH3
	*				RC_Throttle					-->	PA11-->	TIM1_CH4
	*				RC_Aux1						-->	PC6	-->	TIM8_CH1
	*				RC_Aux2						-->	PC7	-->	TIM8_CH2
	*				RC_Aux3						-->	PC8	-->	TIM8_CH3
	*				RC_Aux4						-->	PC9	-->	TIM8_CH4
	*		蜂鸣器：(由于它会影响磁力计,后续版本飞控会移除该硬件,改为LED)
	*				Buzzer						-->	PD2
	*		超声波:	(PA4/5为3.3V容忍TTa接口,切勿接超声波模块,改用扩展IIC的PB8/9)
	*				TRIG						-->	PA4
	*				ECHO						-->	PA5
	*		LED指示灯:
	*				LED1(LEVEL,Green)			-->	PD2
	*				LED2(TILT,Blue)				-->	PB3
	*				LED3(GPS1,White)			-->	PB4
	*				LED4(GPS2,Yellow)			-->	PC0
	*				LED5(AUX1,Red)				-->	PC1
	*				LED6(AUX2,Blue)				-->	PC2
	*				LED7(AUX3,Green)			-->	PC3
	*				LED8(AUX4,Yellow)			-->	PC4
	*		SPI(Extended,3.3V)
	*				SPI2_NCS					-->	PB12
	*				SPI2_SCK					-->	PB13
	*				SPI2_MISO					-->	PB14
	*				SPI2_MOSI					-->	PB15
	*		IIC(Extended,3.3V)	
	*				SCL							-->	PB8
	*				SDA							-->	PB9
	*		USART1(Wireless,3.3V)	
	*				USART1_TX					-->	PB6
	*				USART1_RX					-->	PB7
	*				USART1_AUX					-->	PB5
	*		USART2(Extended,5V)
	*				USART2_TX					-->	PA2
	*				USART2_RX					-->	PA3
	*		USART4(Extended,3.3V)
	*				USART4_TX					-->	PA0
	*				USART4_RX					-->	PA1
	*
//--------------------------------------------------------------------//
					-----系统指示灯说明-----
	*	LEVEL(Green)	-->		平衡灯:当前pitch和roll误差均在0.5°以内,该灯亮起;否则熄灭
	*	TILT(Blue)		-->		倾斜灯:当前pitch或roll倾斜角度达到50°以上,该灯亮起;否则熄灭
	*	GPS1(White)
	*	GPS2(Yellow)
	*	AUX1(Red)
	*	AUX2(Blue)
	*	AUX3(Green)		-->		开机几秒钟后等待姿态稳定,绿灯闪烁一次,即可起飞
	*	AUX4(Yellow)	-->		解锁指示灯:未解锁状态黄灯闪烁,解锁后黄灯常亮
***/

//-------------------------------------任务配置------------------------------------//
/*
任务配置的5个参数:
	* 优先级
		* Note: 以下5个优先级应该避免使用,否则会启用时间片轮转调度
			+	优先级0：中断服务服务管理任务 OS_IntQTask()			<默认>
			+	优先级1：时钟节拍任务 OS_TickTask()					<推荐>
			+	优先级2：定时任务 OS_TmrTask()						<推荐中等优先级>
			+	优先级OS_CFG_PRIO_MAX-2：统计任务 OS_StatTask()		<推荐>
			+	优先级OS_CFG_PRIO_MAX-1：空闲任务 OS_IdleTask() 	<默认>
	* 任务TCB
	* 任务堆栈
	* 任务堆栈大小
	* 任务函数
*/

/* 第一个创建的任务 */
#define APP_CFG_TASK_START_PRIO 		3		// 较高优先级,使得在OSStart()启动时首先运行该任务
#define APP_CFG_TASK_START_STK_SIZE		64
static 	OS_TCB 	AppTaskStartTCB;
static 	CPU_STK AppTaskStartStk[APP_CFG_TASK_START_STK_SIZE];
static 	void 	AppTaskStart(void *p_arg);

/*************************************
函数名:	static void FlagsCreate(void)
说明:	创建事件标志组
入口:	无
出口:	无
备注:	必须在OSStart()之前创建完成
**************************************/
static void FlagsCreate(void)
{
	OS_ERR err;
	
	/* 蜂鸣器事件标志 */
	OSFlagCreate((OS_FLAG_GRP	*)&LED_Flags_Grp,		// 事件标志组
				(CPU_CHAR		*)"LED Flags Group",	// 事件标志组名称
				(OS_FLAGS		 )0,					// 初始化标志清零
				(OS_ERR			*)&err);

	if (err != OS_ERR_NONE)
	{
		while(1);
	}
}

/***************************************
函数名:	static void AppTaskCreate(void)
说明:	单独创建系统的所有任务
入口:	无
出口:	无
备注:	无
***************************************/
static void AppTaskCreate(void)
{
	OS_ERR err;
	
	/* OLED任务 */
	// 运行速度 10Hz
    OSTaskCreate((OS_TCB       *)&OLEDTCB,										// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"OLED Show Param",								// 任务名字
                 (OS_TASK_PTR   )OLED_Show_Param,								// 任务函数入口地址
                 (void         *)0u,											// 传递给任务函数的参数
                 (OS_PRIO       )OLED_CFG_TASK_PRIO,							// 任务优先级
                 (CPU_STK      *)&OLEDStk[0u],									// 任务堆栈基地址
                 (CPU_STK_SIZE  )OLEDStk[OLED_CFG_TASK_STK_SIZE / 10u],			// 任务堆栈深度限位
                 (CPU_STK_SIZE  )OLED_CFG_TASK_STK_SIZE,						// 任务堆栈大小
                 (OS_MSG_QTY    )0u,											// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,											// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,											// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),	// 任务选项
                 (OS_ERR       *)&err);											// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* 姿态解算任务 */
	// 运行速度 200Hz
#if defined(COMPLEMENTARY_FILTER)	// 互补滤波
    OSTaskCreate((OS_TCB       *)&AHRSUpdate_AllTCB,								// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"AHRS Update All",									// 任务名字
                 (OS_TASK_PTR   )AHRSUpdate_All,									// 任务函数入口地址
                 (void         *)&imu,												// 传递给任务函数的参数
                 (OS_PRIO       )AHRS_CFG_TASK_PRIO,								// 任务优先级
                 (CPU_STK      *)&AHRSUpdate_AllStk[0u],							// 任务堆栈基地址
                 (CPU_STK_SIZE  )AHRSUpdate_AllStk[AHRS_CFG_TASK_STK_SIZE / 10u],	// 任务堆栈深度限位
                 (CPU_STK_SIZE  )AHRS_CFG_TASK_STK_SIZE,							// 任务堆栈大小
                 (OS_MSG_QTY    )0u,												// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,												// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,												// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),		// 任务选项
                 (OS_ERR       *)&err);												// 存放该函数错误时的返回值
	
#elif defined(GRADIENT_DESCENT)		// 梯度下降法
    OSTaskCreate((OS_TCB       *)&AHRSUpdate_GraDes_AllTCB,								// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"AHRS Update GraDesAll",								// 任务名字
                 (OS_TASK_PTR   )AHRSUpdate_GraDes_All,									// 任务函数入口地址
                 (void         *)&imu,													// 传递给任务函数的参数
                 (OS_PRIO       )AHRS_CFG_TASK_PRIO,									// 任务优先级
                 (CPU_STK      *)&AHRSUpdate_GraDes_AllStk[0u],							// 任务堆栈基地址
                 (CPU_STK_SIZE  )AHRSUpdate_GraDes_AllStk[AHRS_CFG_TASK_STK_SIZE / 10u],// 任务堆栈深度限位
                 (CPU_STK_SIZE  )AHRS_CFG_TASK_STK_SIZE,								// 任务堆栈大小
                 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,													// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
                 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
				 
#elif defined(KALMAN_FILTER)		// 卡尔曼滤波
    OSTaskCreate((OS_TCB       *)&Kalman_FilterTCB,								// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"Kalman Filter",								// 任务名字
                 (OS_TASK_PTR   )Kalman_Filter,									// 任务函数入口地址
                 (void         *)&imu,											// 传递给任务函数的参数
                 (OS_PRIO       )AHRS_CFG_TASK_PRIO,							// 任务优先级
                 (CPU_STK      *)&Kalman_FilterStk[0u],							// 任务堆栈基地址
                 (CPU_STK_SIZE  )Kalman_FilterStk[AHRS_CFG_TASK_STK_SIZE / 10u],// 任务堆栈深度限位
                 (CPU_STK_SIZE  )AHRS_CFG_TASK_STK_SIZE,						// 任务堆栈大小
                 (OS_MSG_QTY    )0u,											// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,											// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,											// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),	// 任务选项
                 (OS_ERR       *)&err);											// 存放该函数错误时的返回值
#endif
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* MPU6050采集任务 */
	// 运行速度 200Hz
    OSTaskCreate((OS_TCB       *)&MPU6050TCB,									// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"MPU6050",										// 任务名字
                 (OS_TASK_PTR   )ReadFromIMU,									// 任务函数入口地址
                 (void         *)0u,											// 传递给任务函数的参数
                 (OS_PRIO       )MPU6050_CFG_TASK_PRIO,							// 任务优先级
                 (CPU_STK      *)&MPU6050Stk[0u],								// 任务堆栈基地址
                 (CPU_STK_SIZE  )MPU6050Stk[MPU6050_CFG_TASK_STK_SIZE / 10u],	// 任务堆栈深度限位
                 (CPU_STK_SIZE  )MPU6050_CFG_TASK_STK_SIZE,						// 任务堆栈大小
                 (OS_MSG_QTY    )0u,											// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,											// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,											// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),	// 任务选项
                 (OS_ERR       *)&err);											// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* HMC5883采集任务 */
	// 运行速度 50Hz
    OSTaskCreate((OS_TCB       *)&HMC5883TCB,									// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"HMC5883",										// 任务名字
                 (OS_TASK_PTR   )ReadFromMAG,									// 任务函数入口地址
                 (void         *)0u,											// 传递给任务函数的参数
                 (OS_PRIO       )HMC5883_CFG_TASK_PRIO,							// 任务优先级
                 (CPU_STK      *)&HMC5883Stk[0u],								// 任务堆栈基地址
                 (CPU_STK_SIZE  )HMC5883Stk[HMC5883_CFG_TASK_STK_SIZE / 10u],	// 任务堆栈深度限位
                 (CPU_STK_SIZE  )HMC5883_CFG_TASK_STK_SIZE,						// 任务堆栈大小
                 (OS_MSG_QTY    )0u,											// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,											// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,											// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),	// 任务选项
                 (OS_ERR       *)&err);											// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* MS5611气压采集任务 */
	// 运行速度 100Hz <气压计实际更新速度 50Hz>
    OSTaskCreate((OS_TCB       *)&MS5611TCB,									// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"MS5611",										// 任务名字
                 (OS_TASK_PTR   )Get_BaroAlt,									// 任务函数入口地址
                 (void         *)0u,											// 传递给任务函数的参数
                 (OS_PRIO       )MS5611_CFG_TASK_PRIO,							// 任务优先级
                 (CPU_STK      *)&MS5611Stk[0u],								// 任务堆栈基地址
                 (CPU_STK_SIZE  )MS5611Stk[MS5611_CFG_TASK_STK_SIZE / 10u],		// 任务堆栈深度限位
                 (CPU_STK_SIZE  )MS5611_CFG_TASK_STK_SIZE,						// 任务堆栈大小
                 (OS_MSG_QTY    )0u,											// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,											// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,											// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),	// 任务选项
                 (OS_ERR       *)&err);											// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* 起飞静置去除加速度偏置任务,完成后LED灯闪烁一次 */
	// 运行速度 200Hz
    OSTaskCreate((OS_TCB       *)&TakeOffStandbyTCB,									// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"TakeOff Standby",										// 任务名字
                 (OS_TASK_PTR   )TakeOff_Standby,										// 任务函数入口地址
                 (void         *)&imu,													// 传递给任务函数的参数
                 (OS_PRIO       )TAKEOFF_CFG_TASK_PRIO,									// 任务优先级
                 (CPU_STK      *)&TakeOffStandbyStk[0u],								// 任务堆栈基地址
                 (CPU_STK_SIZE  )TakeOffStandbyStk[TAKEOFF_CFG_TASK_STK_SIZE / 10u],	// 任务堆栈深度限位
                 (CPU_STK_SIZE  )TAKEOFF_CFG_TASK_STK_SIZE,								// 任务堆栈大小
                 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,													// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
                 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* 控制任务 */
	// 运行速度 200Hz
    OSTaskCreate((OS_TCB       *)&QuadControlTCB,										// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"Quadrotor Control",									// 任务名字
                 (OS_TASK_PTR   )Quadrotor_Control,										// 任务函数入口地址
                 (void         *)0u,													// 传递给任务函数的参数
                 (OS_PRIO       )QUADCONTROL_CFG_TASK_PRIO,								// 任务优先级
                 (CPU_STK      *)&QuadControlStk[0u],									// 任务堆栈基地址
                 (CPU_STK_SIZE  )QuadControlStk[QUADCONTROL_CFG_TASK_STK_SIZE / 10u],	// 任务堆栈深度限位
                 (CPU_STK_SIZE  )QUADCONTROL_CFG_TASK_STK_SIZE,							// 任务堆栈大小
                 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,													// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
                 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* 状态通知任务 */
    OSTaskCreate((OS_TCB       *)&NotifyTCB,									// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"Notify",										// 任务名字
                 (OS_TASK_PTR   )Notify,										// 任务函数入口地址
                 (void         *)0u,											// 传递给任务函数的参数
                 (OS_PRIO       )NOTIFY_CFG_TASK_PRIO,							// 任务优先级
                 (CPU_STK      *)&NotifyStk[0u],								// 任务堆栈基地址
                 (CPU_STK_SIZE  )NotifyStk[NOTIFY_CFG_TASK_STK_SIZE / 10u],		// 任务堆栈深度限位
                 (CPU_STK_SIZE  )NOTIFY_CFG_TASK_STK_SIZE,						// 任务堆栈大小
                 (OS_MSG_QTY    )0u,											// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,											// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,											// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),	// 任务选项
                 (OS_ERR       *)&err);											// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
#if defined(USART1_DEBUG)
	/* USART1无线发送任务 */
	// 运行速度 20Hz
    OSTaskCreate((OS_TCB       *)&WirelessTxTCB,										// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"Wireless Tx",											// 任务名字
                 (OS_TASK_PTR   )Wireless_Tx,											// 任务函数入口地址
                 (void         *)0u,													// 传递给任务函数的参数
                 (OS_PRIO       )WIRELESSTX_CFG_TASK_PRIO,								// 任务优先级
                 (CPU_STK      *)&WirelessTxStk[0u],									// 任务堆栈基地址
                 (CPU_STK_SIZE  )WirelessTxStk[WIRELESSTX_CFG_TASK_STK_SIZE / 10u],		// 任务堆栈深度限位
                 (CPU_STK_SIZE  )WIRELESSTX_CFG_TASK_STK_SIZE,							// 任务堆栈大小
                 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,													// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
                 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* USART1无线接收任务 */
    OSTaskCreate((OS_TCB       *)&WirelessRxTCB,										// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"Wireless RX",											// 任务名字
                 (OS_TASK_PTR   )Wireless_Rx,											// 任务函数入口地址
                 (void         *)0u,													// 传递给任务函数的参数
                 (OS_PRIO       )WIRELESSRX_CFG_TASK_PRIO,								// 任务优先级
                 (CPU_STK      *)&WirelessRxStk[0u],									// 任务堆栈基地址
                 (CPU_STK_SIZE  )WirelessRxStk[WIRELESSRX_CFG_TASK_STK_SIZE / 10u],		// 任务堆栈深度限位
                 (CPU_STK_SIZE  )WIRELESSRX_CFG_TASK_STK_SIZE,							// 任务堆栈大小
                 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,													// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
                 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
#endif

#if defined(USART2_GNSS)
	/* GNSS解析与定位任务 */
	// 运行速度 5Hz
	OSTaskCreate((OS_TCB       *)&GNSS_ParseTCB,									// 任务控制块TCB入口地址
				 (CPU_CHAR     *)"GNSS Parse",										// 任务名字
				 (OS_TASK_PTR   )GNSS_Parse,										// 任务函数入口地址
				 (void         *)0u,												// 传递给任务函数的参数
				 (OS_PRIO       )GNSSPARSE_CFG_TASK_PRIO,							// 任务优先级
				 (CPU_STK      *)&GNSS_ParseStk[0u],								// 任务堆栈基地址
				 (CPU_STK_SIZE  )GNSS_ParseStk[GNSSPARSE_CFG_TASK_STK_SIZE / 10u],	// 任务堆栈深度限位
				 (CPU_STK_SIZE  )GNSSPARSE_CFG_TASK_STK_SIZE,						// 任务堆栈大小
				 (OS_MSG_QTY    )0u,												// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
				 (OS_TICK       )0u,												// 当使能时间片轮转时的时间片长度,为0时为默认长度
				 (void         *)0u,												// 用户补充的存储区
				 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),		// 任务选项
				 (OS_ERR       *)&err);												// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
#endif

#if defined(USART4_DEBUG)
	/* USART4有线发送任务 */
	// 运行速度 200Hz
    OSTaskCreate((OS_TCB       *)&WiredDebugTCB,										// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"Wired Debug",											// 任务名字
                 (OS_TASK_PTR   )Wired_Debug,											// 任务函数入口地址
                 (void         *)0u,													// 传递给任务函数的参数
                 (OS_PRIO       )WIREDDG_CFG_TASK_PRIO,									// 任务优先级
                 (CPU_STK      *)&WiredDebugStk[0u],									// 任务堆栈基地址
                 (CPU_STK_SIZE  )WiredDebugStk[WIREDDG_CFG_TASK_STK_SIZE / 10u],		// 任务堆栈深度限位
                 (CPU_STK_SIZE  )WIREDDG_CFG_TASK_STK_SIZE,								// 任务堆栈大小
                 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,													// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
                 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
#endif
	
	/* RC遥控器接收任务 */
	// 运行速度 200Hz
    OSTaskCreate((OS_TCB       *)&RCProcessTCB,									// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"RC Process",									// 任务名字
                 (OS_TASK_PTR   )RC_Process,									// 任务函数入口地址
                 (void         *)0u,											// 传递给任务函数的参数
                 (OS_PRIO       )RC_CFG_TASK_PRIO,								// 任务优先级
                 (CPU_STK      *)&RCProcessStk[0u],								// 任务堆栈基地址
                 (CPU_STK_SIZE  )RCProcessStk[RC_CFG_TASK_STK_SIZE / 10u],		// 任务堆栈深度限位
                 (CPU_STK_SIZE  )RC_CFG_TASK_STK_SIZE,							// 任务堆栈大小
                 (OS_MSG_QTY    )0u,											// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,											// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,											// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),	// 任务选项
                 (OS_ERR       *)&err);											// 存放该函数错误时的返回值
	
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
}

/*********************************************
函数名:	static void AppTaskStart(void *p_arg)
说明:	uCOS-III第一个创建的任务
入口:	void *p_arg	第一次运行时接收到的指针
出口:	无
备注:	无
*********************************************/
static void AppTaskStart(void *p_arg)
{
	int32_t cnt = 0;
	uint32_t toggle = 0;
	
	OS_ERR err;
	
	/* 系统时钟节拍中断,硬件定时器 */
	// Note: 以上为硬件初始化,使用到了Delay_xs()函数,其中涉及到Systick的配置<Delay_Init() in ChipHal_Init()>
	// 这里对该定时器重新初始化用于OS的系统时钟,即在此函数之后,Delay_xs()函数不可再使用
	BSP_Tick_Init();
	
#if OS_CFG_STAT_TASK_EN > 0u
	/* 统计任务 */
	// Note: 在main()中调用OSStart()之前,只创建AppTaskStart一个任务,用于测量CPU的相对速度
	OSStatTaskCPUUsageInit(&err);
	
	/* CPU使用率服务任务初始化错误 */
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
#endif
	
#ifdef CPU_CFG_INT_DIS_MEAS_EN
	/* 测量关中断时间 */
	CPU_IntDisMeasMaxCurReset();
#endif
	
	AppTaskCreate();	// 为了让AppTaskStart()简洁,所有的任务创建单独放在该函数中
	
	while(DEF_ON)
	{
		/* 延迟4s开启USART1/2/4接收,防止在系统初始化阶段有串口数据输入 */
		if (cnt == 4)
		{
//			/* RC遥控器Trim收集 */
//			Get_RC_Trim();
			
#if defined(USART1_DEBUG)
			/* 使能USART1 */
			USART_Cmd(USART1, ENABLE);
			/* 使能一次USART1的DMA接收 */
			DMA_Cmd(DMA2_Stream2, ENABLE);
#endif
			
#if defined(USART2_GNSS)
			/* 使能USART2 */
			USART_Cmd(USART2, ENABLE);
			/* 使能一次USART2的DMA接收 */
			DMA_Cmd(DMA1_Stream5, ENABLE);
#endif
			cnt = -1;
		}
		else if (cnt == -1)
		{
			;
		}
		else
			cnt++;
		toggle = !toggle;
		if (f.ARMED)
			LED_AUX4(0);
		else
			LED_AUX4(toggle);
		OSTimeDlyHMSM(0, 0, 1, 0, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

/*********************************
函数名:	void System_Init(void)
说明:	系统初始化
入口:	无
出口:	无
备注:	初始化相关变量与传感器标定
*********************************/
void System_Init(void)
{
	/* OLED清屏 */
	OLED_Clear();
	
#if defined(USART1_DEBUG)
	/* DMA初始化 */
	DMA_USART1RX_Init((uint32_t)&USART1->DR, (uint32_t)USART1_RevBuf, sizeof(USART1_RevBuf));	// USART1的DMA接收初始化
	DMA_USART1TX_Init((uint32_t)&USART1->DR, (uint32_t)USART1_SenBuf, sizeof(USART1_SenBuf));	// USART1的DMA发送初始化
#endif

#if defined(USART2_GNSS)
	DMA_USART2TX_Init((uint32_t)&USART2->DR, (uint32_t)USART2_SenBuf, sizeof(USART2_SenBuf));	// USART2的DMA发送初始化
	DMA_USART2RX_Init((uint32_t)&USART2->DR, (uint32_t)USART2_RevBuf, sizeof(USART2_RevBuf));	// USART2的DMA接收初始化
#endif
	
#if defined(USART4_DEBUG)
	/* DMA初始化 */
	DMA_USART4TX_Init((uint32_t)&UART4->DR, (uint32_t)USART4_SenBuf, sizeof(USART4_SenBuf));	// USART4的DMA发送初始化
#endif
	/* IMU标定 */
	IMU_Calibration();
	
#if defined(KALMAN_FILTER)
	/* Kalman滤波初始化 */
	Init_Kalman_Filter();
#endif
}

/**********************
函数名:	int main(void)
说明:	无
入口:	无
出口:	int
备注:	无
**********************/
int main(void)
{
	OS_ERR err;
	
	/* 失能所有中断 */
    BSP_IntDisAll();
	
	/* 必要初始化 */
	// Note: 在调用OSInit()之前,必须先调用CPU_Init()<@Ref. 嵌入式实时操作系统uC/OS-III P257> 但在P33的例程中将CPU_Init()放置在AppTaskStart()中
	CPU_Init();		// 初始化CPU服务
//	Mem_Init();		// 初始化内存管理模块
//	Math_Init();	// 初始化数学函数库
	
	ChipHal_Init();		// 片内硬件初始化
	Delay_ms(500);
	Delay_ms(500);
	ChipOutHal_Init();	// 片外硬件初始化
	Delay_ms(500);
	Delay_ms(500);
	System_Init();		// 系统初始化
	
	/* 初始化uCOS-III */
    OSInit(&err);
	
	/* 初始化uCOS-III错误 */
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* 创建事件标志 */
	// Note: 必须在启动uCOS-III之前创建
	FlagsCreate();
	
	/* 创建第一个任务 */
    OSTaskCreate((OS_TCB       *)&AppTaskStartTCB,										// 任务控制块TCB入口地址
                 (CPU_CHAR     *)"App Task Start",										// 任务名字
                 (OS_TASK_PTR   )AppTaskStart,											// 任务函数入口地址
                 (void         *)0u,													// 传递给任务函数的参数
                 (OS_PRIO       )APP_CFG_TASK_START_PRIO,								// 任务优先级
                 (CPU_STK      *)&AppTaskStartStk[0u],									// 任务堆栈基地址
                 (CPU_STK_SIZE  )AppTaskStartStk[APP_CFG_TASK_START_STK_SIZE / 10u],	// 任务堆栈深度限位
                 (CPU_STK_SIZE  )APP_CFG_TASK_START_STK_SIZE,							// 任务堆栈大小
                 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
                 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
                 (void         *)0u,													// 用户补充的存储区
                 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
                 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
                 
    /* 任务创建错误 */
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
	/* 开启uCOS-III多任务管理 */
	// Note: uCOS-III会首先运行在调用OSStart()之前已经创建的优先级最高的任务
    OSStart(&err);
	
	/* 任务管理启动错误 */
	if (err != OS_ERR_NONE)
	{
		while(1);
	}
	
    return (0);
}
