#include "includes.h"

#if defined(USART4_DEBUG)
/* USART4有线调试任务 */
// 运行速度 200Hz
OS_TCB 	WiredDebugTCB;
CPU_STK WiredDebugStk[WIREDDG_CFG_TASK_STK_SIZE];
void 	Wired_Debug(void *p_arg);
#endif

#if defined(USART1_DEBUG)
/* USART1无线发送任务 */
// 运行速度 20Hz
OS_TCB 	WirelessTxTCB;
CPU_STK WirelessTxStk[WIRELESSTX_CFG_TASK_STK_SIZE];
void 	Wireless_Tx(void *p_arg);

/* USART1无线接收任务 */
OS_TCB 	WirelessRxTCB;
CPU_STK WirelessRxStk[WIRELESSRX_CFG_TASK_STK_SIZE];
void 	Wireless_Rx(void *p_arg);
#endif

/* USART4有线调试参数组声明 */
/* 串级PID调试组 */
extern float angleRate_bf_Ref[3];		// PID外环输出
extern float angleRateLoop_bf_PTerm[3];	// 角速度环P项
extern float angleRateLoop_bf_ITerm[3];	// 角速度环I项
extern float angleRateLoop_bf_DTerm[3];	// 角速度环D项

/* 高度PID调试组 */
extern float alt_Ref;			// 期望高度
extern float altHold_ITerm;		// 高度环I项
extern float altHold_PTerm;		// 高度环P项
//extern float vel_z_Ref;			// 垂直速度给定
//extern float acc_z_Ref;			// 垂直加速度给定

extern float rc_in[3];
extern float axis_Ref[3];
/*******************************************************************
函数名:	void Split_Bytes(int16_t values, uint8_t *p, uint8_t *index)
说明:	拆分字节,分为高8位和第8位
入口:	int16_t values	待拆分字节
		uint8_t *p		拆分结果
		uint8_t *index	索引序号
出口:	无
备注:	无
*******************************************************************/
static void Split_Bytes(int16_t values, uint8_t *p, uint8_t *index)
{
	*(p + *index) = (values >> 8) & 0x00FF;		// 高8位
	*(p + *index + 1) = values & 0x00FF;		// 低8位
	*index += 2;
}

#if defined(USART4_DEBUG)
/***********************************************************
函数名:	void Wired_Debug(void *p_arg)
说明:	USART4有线调试,DMA回送参数
入口:	void *p_arg 空
出口:	无
备注:	运行速度 200Hz
		修改发送数据长度务必修改USART.H中的USART4缓冲区长度
***********************************************************/
void Wired_Debug(void *p_arg)
{
	uint8_t i, j, sum;
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		j = sum = 0;
		/* 通讯数据格式
			* 帧头:			0xAA 0xAA
			* 功能字:		0xF1~0xF9
			* 传输数据长度:	传输数据总长(USART.h变更,值为最后一个数据+2)-5
		*/
		
		/* 串级PID调试组	USART2_SENBUF_SIZE==19
			* 给定角度
			* 反馈角度
			* 外环PI给定
			* 内环PID输出
			* 角速度反馈(gyro)
			* 内环PID积分项ITerm
			* 内环PID微分项DTerm
		*/
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0xF1;
	//	pt2g_SendBuffer[j++] = 0;
	//	Split_Bytes((int16_t)RC[X], pt2g_SendBuffer, &j);
	//	Split_Bytes((int16_t)att.angle[PITCH], pt2g_SendBuffer, &j);
	//	Split_Bytes((int16_t)angleRateRef[PITCH], pt2g_SendBuffer, &j);
	//	Split_Bytes(outputPID.att_PID[PITCH], pt2g_SendBuffer, &j);
	//	Split_Bytes((int16_t)imu.gyroFilter[X], pt2g_SendBuffer, &j);
	//	Split_Bytes(angleRateLoop_ITerm[PITCH], pt2g_SendBuffer, &j);
	//	Split_Bytes((int16_t)angleRateLoop_DTerm[PITCH], pt2g_SendBuffer, &j);
	//	
	//	pt2g_SendBuffer[3] = j - 4;

	//	sum = 0;
	//	/* 上位机和校验 */
	//	for (i = 0; i < j; i++)
	//		sum += pt2g_SendBuffer[i];
	//	pt2g_SendBuffer[j] = sum;
		
		/* 位置调试组	USART2_SENBUF_SIZE==23
			* F2 -> 23字节
			* 当前气压
			* 当前温度
			* 当前气压高度
			* HOME位置气压高度
			* z轴速度估计
			* z轴加速度
			* z轴位置估计
			* 油门PID
		*/
		USART4_SenBuf[j++] = 0xAA;
		USART4_SenBuf[j++] = 0xAA;
		USART4_SenBuf[j++] = 0xF2;
		USART4_SenBuf[j++] = 0;
//		Split_Bytes((int16_t)angleRateLoop_bf_PTerm[PITCH], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)angleRateLoop_bf_DTerm[PITCH], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)angleRateLoop_bf_PTerm[ROLL], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)angleRateLoop_bf_DTerm[ROLL], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)angleRate_bf_Ref[ROLL], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)imu.gyroFilter[ROLL], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)imu.accelRaw[PITCH], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)imu.accelRaw[ROLL], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)imu.gyroRaw[PITCH], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)imu.gyroRaw[ROLL], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)att.angle[PITCH], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)att.angle[ROLL], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)outputPID.att_PID[PITCH], USART4_SenBuf, &j);
//		Split_Bytes((int16_t)outputPID.att_PID[ROLL], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.acc[X], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.acc[Y], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.vel[X], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.vel[Y], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.pos[X], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.pos[Y], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.gps_xy[X], USART4_SenBuf, &j);
		Split_Bytes((int16_t)location.gps_xy[Y], USART4_SenBuf, &j);
		Split_Bytes((int16_t)axis_Ref[PITCH], USART4_SenBuf, &j);
		Split_Bytes((int16_t)axis_Ref[ROLL], USART4_SenBuf, &j);
		Split_Bytes((int16_t)axis_Ref[YAW], USART4_SenBuf, &j);
		Split_Bytes((int16_t)outputPID.att_PID[ROLL], USART4_SenBuf, &j);
		
		USART4_SenBuf[3] = j - 4;
		
		sum = 0;
		/* 上位机和校验 */
		for (i = 0; i < j; i++)
			sum += USART4_SenBuf[i];
		USART4_SenBuf[j] = sum;
		
		/* 飞机状态组 (匿名上位机通讯协议)	USART2_SENBUF_SIZE==18+23+13=54
			* STATUS -> 18字节
			* 	ROL*100
			* 	PIT*100
			* 	YAW*100
			* 	ALT_CSB(mm)
			* 	ALT_PRS(mm)
			* 	ARMED(mm)
			* SENSER -> 23字节
			* 	ACC
			* 	GYRO
			* 	MAG
			* PWM
			* 	MOTOR -> 13字节
		*/
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0x01;
	//	pt2g_SendBuffer[j++] = 0;
	//	Split_Bytes((int16_t)(att.angle[ROLL]*100.0f), pt2g_SendBuffer, &j);
	//	Split_Bytes((int16_t)(att.angle[PITCH]*100.0f), pt2g_SendBuffer, &j);
	//	Split_Bytes((int16_t)(att.angle[YAW]*100.0f), pt2g_SendBuffer, &j);
	//	Split_Bytes(g_Altby_Sonar.alt*10, pt2g_SendBuffer, &j);
	//	Split_Bytes(0x00, pt2g_SendBuffer, &j);
	//	Split_Bytes(0x00, pt2g_SendBuffer, &j);
	//	if (f.ARMED)	// 解锁
	//		pt2g_SendBuffer[j++] = 0xA1;
	//	else
	//		pt2g_SendBuffer[j++] = 0xA0;
	//	
	//	pt2g_SendBuffer[3] = j - 4;		// 发送数据长度LEN
	//	
	//	/* 上位机和校验 */
	//	for (i = 0; i < j; i++)
	//		sum += pt2g_SendBuffer[i];
	//	pt2g_SendBuffer[j++] = sum;
	//	
	//	/* i == 17, j == 18 */
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0x02;
	//	pt2g_SendBuffer[j++] = 0;		// 索引21
	//	Split_Bytes(imu.accelRaw[X], pt2g_SendBuffer, &j);
	//	Split_Bytes(imu.accelRaw[Y], pt2g_SendBuffer, &j);
	//	Split_Bytes(imu.accelRaw[Z], pt2g_SendBuffer, &j);
	//	Split_Bytes(imu.gyroRaw[X], pt2g_SendBuffer, &j);
	//	Split_Bytes(imu.gyroRaw[Y], pt2g_SendBuffer, &j);
	//	Split_Bytes(imu.gyroRaw[Z], pt2g_SendBuffer, &j);
	//	Split_Bytes(mag.magRaw[X], pt2g_SendBuffer, &j);
	//	Split_Bytes(mag.magRaw[Y], pt2g_SendBuffer, &j);
	//	Split_Bytes(mag.magRaw[Z], pt2g_SendBuffer, &j);
	//	
	//	pt2g_SendBuffer[i + 3 + 1] = j - 4 - 18;	// 发送数据长度LEN
	//	
	//	sum = 0;
	//	/* 上位机和校验 */
	//	for (i = i + 1; i < j; i++)
	//		sum += pt2g_SendBuffer[i];
	//	pt2g_SendBuffer[j++] = sum;
	//	
	//	/* i == 40, j == 41 */
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0xAA;
	//	pt2g_SendBuffer[j++] = 0x06;
	//	pt2g_SendBuffer[j++] = 0;
	//	
	//	Split_Bytes(Motors[0]*1000/MAX_PWM_LIMIT, pt2g_SendBuffer, &j);
	//	Split_Bytes(Motors[1]*1000/MAX_PWM_LIMIT, pt2g_SendBuffer, &j);
	//	Split_Bytes(Motors[2]*1000/MAX_PWM_LIMIT, pt2g_SendBuffer, &j);
	//	Split_Bytes(Motors[3]*1000/MAX_PWM_LIMIT, pt2g_SendBuffer, &j);

	//	pt2g_SendBuffer[i + 3 + 1] = j - 4 - 18 - 23;	// 发送数据长度LEN
	//	
	//	sum = 0;
	//	/* 上位机和校验 */
	//	for (i = i + 1; i < j; i++)
	//		sum += pt2g_SendBuffer[i];
	//	pt2g_SendBuffer[j] = sum;
		DMA_Cmd(DMA1_Stream4, ENABLE);	// 使能USART4的DMA发送
		OSTimeDlyHMSM(0, 0, 0, WIREDDG_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}
#endif

#if defined(USART1_DEBUG)
/*************************************************
函数名:	void Wireless_Tx(void *p_arg)
说明:	USART1无线发送调试
入口:	void *p_arg 空
出口:	无
备注:	运行速度 20Hz
数据格式:
2  bytes 	帧头
6  bytes 	3D姿态
6  bytes 	3D速度
6  bytes 	3D位置
6  bytes 	3D姿态误差
6  bytes 	3D速度误差
6  bytes 	3D位置误差
6  bytes 	3D Filter Accel 滤波后的加速度计输出
6  bytes 	3D location.acc 水平坐标系的线性加速度
6  bytes 	3D Filter Gyro 滤波后的陀螺仪输出
8  bytes 	4xPWM
2  byte		飞行模式
15 bytes	PID参数组
**************************************************/
void Wireless_Tx(void *p_arg)
{
	uint8_t i;
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 当且仅当HGS体感模式和HGS调试模式关闭时,才发送数据 */
		if (!f.HGS_CTL_MODE && !f.HGS_DEBUG_MODE)
		{
			i = 0;
			
			/* 帧头0xAA 0xAA */
			USART1_SenBuf[i++] = 0xAA;
			USART1_SenBuf[i++] = 0xAA;
			
			/* 6 bytes 3D姿态 */
			Split_Bytes((int16_t)(att.angle[PITCH] * 10.0f), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(att.angle[ROLL] * 10.0f), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(att.angle[YAW] * 10.0f), USART1_SenBuf, &i);
			/* 6 bytes 3D速度 */
			Split_Bytes((int16_t)(location.vel[X]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(location.vel[Y]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(location.vel[Z]), USART1_SenBuf, &i);
			/* 6 bytes 3D位置 */
			Split_Bytes((int16_t)(location.pos[X]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(location.pos[Y]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(location.pos[Z]), USART1_SenBuf, &i);
			/* 6 bytes 3D姿态误差 */
			Split_Bytes((int16_t)(error.ef_angle[PITCH] * 10.0f), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(error.ef_angle[ROLL] * 10.0f), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(error.ef_angle[YAW] * 10.0f), USART1_SenBuf, &i);
			/* 6 bytes 3D速度误差 */
			Split_Bytes((int16_t)(error.vel[X]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(error.vel[Y]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(error.vel[Z]), USART1_SenBuf, &i);
			/* 6 bytes 3D位置误差 */
			Split_Bytes((int16_t)(error.pos[X]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(error.pos[Y]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(error.pos[Z]), USART1_SenBuf, &i);
			/* 6 bytes 3D Filter Accel 滤波后的加速度计输出 */
			Split_Bytes((int16_t)(imu.accelFilter[X]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(imu.accelFilter[Y]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(imu.accelFilter[Z]), USART1_SenBuf, &i);
			/* 6 bytes 3D location.acc 水平坐标系的线性加速度 */
			Split_Bytes((int16_t)(location.acc[X]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(location.acc[Y]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(location.acc[Z]), USART1_SenBuf, &i);
			/* 6 bytes 3D Filter Gyro 滤波后的陀螺仪输出 */
			Split_Bytes((int16_t)(imu.gyroFilter[X]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(imu.gyroFilter[Y]), USART1_SenBuf, &i);
			Split_Bytes((int16_t)(imu.gyroFilter[Z]), USART1_SenBuf, &i);
			/* 8 bytes 4xPWM */
			Split_Bytes(Motors[0], USART1_SenBuf, &i);
			Split_Bytes(Motors[1], USART1_SenBuf, &i);
			Split_Bytes(Motors[2], USART1_SenBuf, &i);
			Split_Bytes(Motors[3], USART1_SenBuf, &i);
			/* 2 byte 飞行模式 */
			Split_Bytes((int16_t)(f.flags), USART1_SenBuf, &i);
			/* 15 bytes PID参数组 */
			// Pt/Rl
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDPITCH].Kp * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDPITCH].Ki * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDPITCH].Kd * 10.0f);
			// Yaw
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDYAW].Kp * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDYAW].Ki * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDYAW].Kd * 10.0f);
			// Level
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDLEVEL].Kp * 10.0f);
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDLEVEL].Ki * 10.0f);
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDLEVEL].Kd * 10.0f);
			// Yaw Rate
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDRATEYAW].Kp * 10.0f);
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDRATEYAW].Ki * 10.0f);
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDRATEYAW].Kd * 10.0f);
			// Alt Z
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDALTZ].Kp * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDALTZ].Ki * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDALTZ].Kd * 10.0f);
			// Vel Z
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDVELZ].Kp * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDVELZ].Ki * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDVELZ].Kd * 10.0f);
			// Acc Z
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDACCZ].Kp * 10.0f);
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDACCZ].Ki * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDACCZ].Kd * 10.0f);
			// Pos XY
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDXYPOS].Kp * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDXYPOS].Ki * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDXYPOS].Kd * 10.0f);
			// Vel XY
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDXYVEL].Kp * 10.0f);
			USART1_SenBuf[i++] = (uint8_t)(pid[PIDXYVEL].Ki * 10.0f);
	//		USART1_SenBuf[i++] = (uint8_t)(pid[PIDXYVEL].Kd * 10.0f);
			
			/* 使能USART1的DMA发送 */
			DMA_Cmd(DMA2_Stream7, ENABLE);
		}
		OSTimeDlyHMSM(0, 0, 0, WIRELESSTX_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

/*************************************
函数名:	void Wireless_Rx(void *p_arg)
说明:	USART1无线接收,用于数据包解析
入口:	void *p_arg 空
出口:	无
备注:	
数据格式:
2  bytes 		帧头
15 bytesPID		参数组
6  bytes HGS 	3D姿态
6  bytes HGS 	3D位置

采用队列指针处理接收缓冲区数据
*************************************/
void Wireless_Rx(void *p_arg)
{
	uint8_t i;
	
	OS_ERR err;
	CPU_TS ts;
	
	while (DEF_ON)
	{
		/* 等待任务信号量 */
		// 等待来自BSP_IntHandlerDMA2_CH5的信号量,准备数据包解析
		OSTaskSemPend((OS_TICK 	 )0u,						// 超时时间
					  (OS_OPT 	 )OS_OPT_PEND_BLOCKING,		// 选项
					  (CPU_TS 	*)&ts,						// 时间戳
					  (OS_ERR 	*)&err);					// 返回错误代码
		
		/* 寻找帧头 */
		// 0xAA 0xAA
		for (i = 0; i < USART1_REVBUF_SIZE; i++)
		{
			if (USART1_RevBuf[i] == 0xAA && USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE] == 0xAA)
			{
				i = (i + 2) % USART1_REVBUF_SIZE;
				break;
			}
		}
		
		/* HGS调试模式 */
		if (f.HGS_DEBUG_MODE)
		{
			/* 11 bytes PID参数组 */
			// Pt/Rl
			pid[PIDPITCH].Kp = pid[PIDROLL].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDPITCH].Ki = pid[PIDROLL].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDPITCH].Kd = pid[PIDROLL].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 1);
			// Yaw
			pid[PIDYAW].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDYAW].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDYAW].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 1);
			// Level
			pid[PIDLEVEL].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
			pid[PIDLEVEL].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
			pid[PIDLEVEL].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 3);
			// Rate Yaw
			pid[PIDRATEYAW].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
			pid[PIDRATEYAW].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
			pid[PIDRATEYAW].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 3);
			// Alt Z
			pid[PIDALTZ].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDALTZ].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDALTZ].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 1);
			// Vel Z
			pid[PIDVELZ].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDVELZ].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDVELZ].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 1);
			// Acc Z
			pid[PIDACCZ].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
			pid[PIDACCZ].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDACCZ].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 2);
			// Pos XY
			pid[PIDXYPOS].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDXYPOS].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDXYPOS].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
			increase(i, 1);
			// Vel XY
			pid[PIDXYVEL].Kp = (float)(USART1_RevBuf[i % USART1_REVBUF_SIZE]) / 10.0f;
			pid[PIDXYVEL].Ki = (float)(USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]) / 10.0f;
	//		pid[PIDXYVEL].Kd = (float)(USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE]) / 10.0f;
		}
		else if (f.HGS_CTL_MODE)
		{ // 体感模式
			increase(i, 9);
			/* 6 bytes 3D姿态 */
			HGSRef.angle[PITCH] = (float)(((USART1_RevBuf[i % USART1_REVBUF_SIZE] << 8) | USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE])) / 10.0f;
			HGSRef.angle[ROLL] = (float)(((USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE] << 8) | USART1_RevBuf[(i + 3) % USART1_REVBUF_SIZE])) / 10.0f;
			HGSRef.angle[YAW] = (float)(((USART1_RevBuf[(i + 4) % USART1_REVBUF_SIZE] << 8) | USART1_RevBuf[(i + 5) % USART1_REVBUF_SIZE])) / 10.0f;
			increase(i, 6);
			/* 6 bytes 3D位置 */
			HGSRef.pos[X] = (float)(((USART1_RevBuf[i % USART1_REVBUF_SIZE] << 8) | USART1_RevBuf[(i + 1) % USART1_REVBUF_SIZE]));
			HGSRef.pos[Y] = (float)(((USART1_RevBuf[(i + 2) % USART1_REVBUF_SIZE] << 8) | USART1_RevBuf[(i + 3) % USART1_REVBUF_SIZE]));
			HGSRef.pos[Z] = (float)(((USART1_RevBuf[(i + 4) % USART1_REVBUF_SIZE] << 8) | USART1_RevBuf[(i + 5) % USART1_REVBUF_SIZE]));
		}

	}
}
#endif
