#ifndef  APP_CFG_MODULE_PRESENT
#define  APP_CFG_MODULE_PRESENT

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

/* OLED刷屏任务 */
// 运行速度 100Hz
#define OLED_TASK_RATE				10
#define OLED_CFG_TASK_PRIO 			5
#define OLED_CFG_TASK_STK_SIZE		128
extern 	OS_TCB 	OLEDTCB;
extern 	CPU_STK OLEDStk[OLED_CFG_TASK_STK_SIZE];
extern 	void 	OLED_Show_Param(void *p_arg);

/* 姿态解算任务 */
// 运行速度 200Hz
#define AHRS_TASK_RATE				5
#define AHRS_CFG_TASK_PRIO 			4
#define AHRS_CFG_TASK_STK_SIZE		256

#if defined(COMPLEMENTARY_FILTER)	// 互补滤波
	extern OS_TCB 	AHRSUpdate_AllTCB;
	extern CPU_STK 	AHRSUpdate_AllStk[AHRS_CFG_TASK_STK_SIZE];
	extern void 	AHRSUpdate_All(void *p_arg);
#elif defined(GRADIENT_DESCENT)		// 梯度下降法
	extern OS_TCB 	AHRSUpdate_GraDes_AllTCB;
	extern CPU_STK 	AHRSUpdate_GraDes_AllStk[AHRS_CFG_TASK_STK_SIZE];
	extern void 	AHRSUpdate_GraDes_All(void *p_arg);
#elif defined(KALMAN_FILTER)		// 卡尔曼滤波
	extern OS_TCB 	Kalman_FilterTCB;
	extern CPU_STK 	Kalman_FilterStk[AHRS_CFG_TASK_STK_SIZE];
	extern void 	Kalman_Filter(void *p_arg);
#endif

/* MPU6050采集任务 */
// 运行速度 200Hz
#define MPU6050_TASK_RATE			5
#define MPU6050_CFG_TASK_PRIO 		4
#define MPU6050_CFG_TASK_STK_SIZE	128
extern 	OS_TCB 	MPU6050TCB;
extern 	CPU_STK MPU6050Stk[MPU6050_CFG_TASK_STK_SIZE];
extern 	void 	ReadFromIMU(void *p_arg);

/* HMC5883采集任务 */
// 运行速度 50Hz
#define HMC5883_TASK_RATE			20
#define HMC5883_CFG_TASK_PRIO 		4
#define HMC5883_CFG_TASK_STK_SIZE	64
extern 	OS_TCB 	HMC5883TCB;
extern 	CPU_STK HMC5883Stk[HMC5883_CFG_TASK_STK_SIZE];
extern 	void 	ReadFromMAG(void *p_arg);

/* MS5611气压采集任务 */
// 运行速度 100Hz <气压计实际更新速度 50Hz>
#define MS5611_TASK_RATE			10
#define MS5611_CFG_TASK_PRIO 		4
#define MS5611_CFG_TASK_STK_SIZE	128
extern 	OS_TCB	MS5611TCB;
extern 	CPU_STK MS5611Stk[MS5611_CFG_TASK_STK_SIZE];
extern 	void 	Get_BaroAlt(void *p_arg);

/* 位置估计任务 */
// 运行速度 200Hz
#define POSESTIMATE_TASK_RATE			5
#define POSESTIMATE_CFG_TASK_PRIO 		4
#define POSESTIMATE_CFG_TASK_STK_SIZE	256
extern 	OS_TCB	PosEstimateTCB;
extern 	CPU_STK PosEstimateStk[POSESTIMATE_CFG_TASK_STK_SIZE];
extern 	void 	Pos_Estimate(void *p_arg);

/* 控制任务 */
// 运行速度 200Hz
#define QUADCONTROL_TASK_RATE			5
#define QUADCONTROL_CFG_TASK_PRIO 		4
#define QUADCONTROL_CFG_TASK_STK_SIZE	128
extern 	OS_TCB	QuadControlTCB;
extern 	CPU_STK QuadControlStk[QUADCONTROL_CFG_TASK_STK_SIZE];
extern 	void 	Quadrotor_Control(void *p_arg);

/* 状态通知任务 */
#define NOTIFY_CFG_TASK_PRIO 			5
#define NOTIFY_CFG_TASK_STK_SIZE		128
extern 	OS_TCB	NotifyTCB;
extern 	CPU_STK NotifyStk[NOTIFY_CFG_TASK_STK_SIZE];
extern 	void 	Notify(void *p_arg);

#if defined(USART4_DEBUG)
/* USART4有线调试任务 */
// 运行速度 200Hz
#define WIREDDG_TASK_RATE				5
#define WIREDDG_CFG_TASK_PRIO 			5
#define WIREDDG_CFG_TASK_STK_SIZE		64
extern 	OS_TCB 	WiredDebugTCB;
extern 	CPU_STK WiredDebugStk[WIREDDG_CFG_TASK_STK_SIZE];
extern 	void 	Wired_Debug(void *p_arg);
#endif

#if defined(USART1_DEBUG)
/* USART1无线发送任务 */
// 运行速度 100Hz
#define WIRELESSTX_TASK_RATE			50
#define WIRELESSTX_CFG_TASK_PRIO 		5
#define WIRELESSTX_CFG_TASK_STK_SIZE	128
extern 	OS_TCB 	WirelessTxTCB;
extern 	CPU_STK WirelessTxStk[WIRELESSTX_CFG_TASK_STK_SIZE];
extern 	void 	Wireless_Tx(void *p_arg);

/* USART1无线接收任务 */
#define WIRELESSRX_CFG_TASK_PRIO 		5
#define WIRELESSRX_CFG_TASK_STK_SIZE	128
extern 	OS_TCB 	WirelessRxTCB;
extern 	CPU_STK WirelessRxStk[WIRELESSRX_CFG_TASK_STK_SIZE];
extern 	void 	Wireless_Rx(void *p_arg);
#endif

/* RC遥控器接收任务 */
// 运行速度 200Hz
#define RC_TASK_RATE					5
#define RC_CFG_TASK_PRIO 				4
#define RC_CFG_TASK_STK_SIZE			128
extern 	OS_TCB	RCProcessTCB;
extern 	CPU_STK RCProcessStk[RC_CFG_TASK_STK_SIZE];
extern 	void 	RC_Process(void *p_arg);

/* 起飞静置去除加速度偏置任务 */
// 运行速度 200Hz
#define TAKEOFF_TASK_RATE				5
#define TAKEOFF_CFG_TASK_PRIO 			4
#define TAKEOFF_CFG_TASK_STK_SIZE		128
extern 	OS_TCB	TakeOffStandbyTCB;
extern 	CPU_STK TakeOffStandbyStk[TAKEOFF_CFG_TASK_STK_SIZE];
extern 	void 	TakeOff_Standby(void *p_arg);

/* GNSS解析与定位任务 */
// 运行速度 5Hz
#define GNSSPARSE_TASK_RATE				200
#define GNSSPARSE_CFG_TASK_PRIO 		4
#define GNSSPARSE_CFG_TASK_STK_SIZE		128
extern 	OS_TCB	GNSS_ParseTCB;
extern 	CPU_STK GNSS_ParseStk[GNSSPARSE_CFG_TASK_STK_SIZE];
extern 	void 	GNSS_Parse(void *p_arg);

//-------------------------------------事件标志组------------------------------------//
#define FLY_ENABLE	(OS_FLAGS)0x00000001	// 起飞使能,开机前4s左右等待姿态稳定

/* LED事件标志 */
extern	OS_FLAG_GRP LED_Flags_Grp;

/*
*********************************************************************************************************
*                                       TRACE / DEBUG CONFIGURATION
*********************************************************************************************************
*/

#ifndef  TRACE_LEVEL_OFF
#define  TRACE_LEVEL_OFF                0
#endif

#ifndef  TRACE_LEVEL_INFO
#define  TRACE_LEVEL_INFO               1
#endif

#ifndef  TRACE_LEVEL_DBG
#define  TRACE_LEVEL_DBG                2
#endif

#define  APP_CFG_TRACE_LEVEL             TRACE_LEVEL_OFF
#define  APP_CFG_TRACE                   printf

#define  BSP_CFG_TRACE_LEVEL             TRACE_LEVEL_OFF
#define  BSP_CFG_TRACE                   printf

#define  APP_TRACE_INFO(x)               ((APP_CFG_TRACE_LEVEL >= TRACE_LEVEL_INFO)  ? (void)(APP_CFG_TRACE x) : (void)0)
#define  APP_TRACE_DBG(x)                ((APP_CFG_TRACE_LEVEL >= TRACE_LEVEL_DBG)   ? (void)(APP_CFG_TRACE x) : (void)0)

#define  BSP_TRACE_INFO(x)               ((BSP_CFG_TRACE_LEVEL  >= TRACE_LEVEL_INFO) ? (void)(BSP_CFG_TRACE x) : (void)0)
#define  BSP_TRACE_DBG(x)                ((BSP_CFG_TRACE_LEVEL  >= TRACE_LEVEL_DBG)  ? (void)(BSP_CFG_TRACE x) : (void)0)

#endif
