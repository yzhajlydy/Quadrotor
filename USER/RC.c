#include "includes.h"

/* RC遥控器接收任务 */
// 运行速度 250Hz
OS_TCB	RCProcessTCB;
CPU_STK RCProcessStk[RC_CFG_TASK_STK_SIZE];
void 	RC_Process(void *p_arg);

//-----RC遥控器捕获值-----//
struct _Capture_Tag RC_Values[CHANNELS];

//-----RC遥控器输出-----//
uint16_t RC[CHANNELS];

//-----RC遥控器Trim值-----//
int16_t RC_Trim[CHANNELS];

/***********************************
函数名:	void RC_Process(void *p_arg)
说明:	RC遥控器信号处理
入口:	无
出口:	无
备注:	运行速度 200Hz
		处理RC遥控器接收到的数据
		将其转换为控制需要的
		pitch
		roll
		yaw
		thr
***********************************/
void RC_Process(void *p_arg)
{	
	uint8_t axis;
	uint32_t arm_cnt = 0;
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 
			* RC遥控器失联判定 
			* 接收机上电,遥控器未上电或失联,THR通道输出760
			* 接收机上电,遥控器上电,THR通道输出1020~2020
		*/
		/* Throttle -> 用于检测遥控器信号*/
		if (RC_Values[THROTTLE].OnDuty == 0 || fabs(RC_OFFLINE_VALUE - RC_Values[THROTTLE].OnDuty) <= 20)
			f.RC_ONLINE = 0;
		else	// 检测到遥控器信号
			f.RC_ONLINE = 1;
		
		/* 未检测到遥控器信号,处于断电状态 */
		if (!f.RC_ONLINE)
		{
			RC[PITCH] = RC[ROLL] = RC[YAW] = RC_MID_VALUE;		// 期望姿态为悬停
			RC[THROTTLE] = MIN_THR_LIMIT;						// 电机停转
			// To-Do: 失联后应该如何自动返航
			f.ARMED = 0;							// 失联飞机上锁
		}
		else
		{
			/* 解锁识别,内八字解锁 */
			if (!f.ARMED && RC_Values[ROLL].OnDuty >= (RC_MAX_VALUE - 50) && RC_Values[PITCH].OnDuty <= (RC_MIN_VALUE + 50)
				&& RC_Values[YAW].OnDuty <= (RC_MIN_VALUE + 50) && RC_Values[THROTTLE].OnDuty <= RC_MIN_VALUE)
			{
				/* 400 * 1/200Hz = 2s */
				if (arm_cnt++ == 400)
				{
					arm_cnt = 0;
					f.ARMED = 1;
				}
			}
			
			/* 加锁识别,外八字加锁 */
			if (f.ARMED && RC_Values[ROLL].OnDuty <= (RC_MIN_VALUE + 50) && RC_Values[PITCH].OnDuty <= (RC_MIN_VALUE + 50)
				&& RC_Values[YAW].OnDuty >= (RC_MAX_VALUE - 50) && RC_Values[THROTTLE].OnDuty <= RC_MIN_VALUE)
			{
				/* 400 * 1/200Hz = 2s */
				if (arm_cnt++ == 400)
				{
					arm_cnt = 0;
					f.ARMED = 0;
				}
			}
			
			/* Pitch Roll Yaw*/
			// RC_MIN_VALUE~RC_MAX_VALUE
			for (axis = 0; axis < 3; axis++)
				RC[axis] = RC_Values[axis].OnDuty;
			
			/* Throttle */
			// RC_MIN_VALUE~RC_MAX_VALUE
			RC[THROTTLE] = RC_Values[THROTTLE].OnDuty;
			
			/* AUX1开关功能 */
			if (RC_Values[AUX1].OnDuty <= RC_MIN_VALUE + 50)
				f.ALT_HOLD_MODE = 1;	// 开启定高模式
			else
				f.ALT_HOLD_MODE = 0;

			/* AUX2开关功能 */
			if (RC_Values[AUX2].OnDuty <= RC_MIN_VALUE + 50)
				f.GPS_HOLD_MODE= 1;		// 开启GPS定点模式
			else
				f.GPS_HOLD_MODE = 0;

			/* AUX3开关功能 */
			if (RC_Values[AUX3].OnDuty >= RC_MAX_VALUE - 50)
			{
				f.HGS_CTL_MODE = 1;		// HGS体感模式
				f.HGS_DEBUG_MODE = 0;
			}
			else if (RC_Values[AUX3].OnDuty <= RC_MIN_VALUE + 50)
			{
				f.HGS_DEBUG_MODE = 1;	// HGS调试模式
				f.HGS_CTL_MODE = 0;
			}
			else
			{
				f.HGS_DEBUG_MODE = 0;
				f.HGS_CTL_MODE = 0;
			}

			/* AUX4开关功能 */
		}
		
		OSTimeDlyHMSM(0, 0, 0, RC_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}
