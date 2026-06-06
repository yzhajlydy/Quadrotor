#include "includes.h"

#if defined(QUADP) && defined(QUADX)
	#error "More than one fly mode are selected. Please undefine one of them!(In Config.h)"
#elif !defined(QUADP) && !defined(QUADX)
	#error "Please select one of the flymode!(In Config.h)"
#endif

#define applyDeadband(value, deadband)  \
  if(fabs(value) < deadband) {          \
    value = 0.0f;                       \
  } else if(value > 0.0f){              \
    value -= deadband;                  \
  } else if(value < 0.0f){              \
    value += deadband;                  \
  }
  
/* 控制任务 */
// 运行速度 200Hz
OS_TCB	QuadControlTCB;
CPU_STK QuadControlStk[QUADCONTROL_CFG_TASK_STK_SIZE];
void 	Quadrotor_Control(void *p_arg);

//-----电机融合-----//
#define PIDMIX(X,Y,Z) outputPID.att_PID[PITCH]*X + outputPID.att_PID[ROLL]*Y + YAW_DIRECTION * outputPID.att_PID[YAW]*Z

//-----电机PWM输出-----//
int16_t Motors[4] = {0, 0, 0, 0};

float axis_Ref[3] = {0.0f, 0.0f, 0.0f};
float rc_in[3] = {0.0f, 0.0f, 0.0f};
	
/********************************************************************************
函数名:	void Quadrotor_Control(void *p_arg)
说明:	四旋翼控制函数
入口:	void *p_arg	空
出口:	无
备注:	运行速度 200Hz

四旋翼控制分为两种:
	Attitude Control
	Position Control
其中,姿态控制又分为 角度控制 和 角速度控制,也就是串级PID
位置控制也分为 z轴的高度控制 和 xy平面内的位置控制

姿态控制作为飞机的控制核心,需要较高的控制频率,即角度控制和角速度控制均运行在200Hz
而z轴的高度控制由于输出为油门,与姿态控制器输出的姿态pid不会有耦合干扰,因此高度控制
的控制频率可以与姿态控制器一致,即200Hz
特别注意的是xy平面内的位置控制,由于飞机的位移运动的惯性大于飞机绕轴运动,因此水平面
的位置控制频率不能过高;其二,由于xy位置控制输出为姿态控制器的输入,位置控制器输出的
扰动会干扰姿态控制器的控制效果,因此位置控制环的速率应该要低于内环的姿态控制环
综上,xy位置控制环的速率设定为20Hz(200Hz * 1/10)
*********************************************************************************/
void Quadrotor_Control(void *p_arg)
{
	uint8_t axis;
//	float axis_Ref[3] = {0.0f, 0.0f, 0.0f};
//	float rc_in[3] = {0.0f, 0.0f, 0.0f};
	float x_bf, y_bf;
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* GPS定点模式 */
		if (f.GPS_HOLD_MODE)
		{
			/* 获取xy速度设定值 */
			y_bf = -K_COFF_XYSPEED * (float)(RC_MID_VALUE - RC[PITCH]);
			x_bf = K_COFF_XYSPEED * (float)(RC_MID_VALUE - RC[ROLL]);
			applyDeadband(y_bf, 0.1f);
			applyDeadband(x_bf, 0.1f);
			
			/* 将horizontal body frame下的RC输入旋转至earth frame下 */
			rc_in[X] = x_bf * cos(att.angle[YAW] * DEG2RAD) - y_bf * sin(att.angle[YAW] * DEG2RAD);
			rc_in[Y] = x_bf * sin(att.angle[YAW] * DEG2RAD) + y_bf * cos(att.angle[YAW] * DEG2RAD);
			
			/* yaw速度依然由RC给出 */
			axis_Ref[YAW] = K_COFF_YAW * (float)(RC_MID_VALUE - RC[YAW]);
			applyDeadband(axis_Ref[YAW], 1.0f);
			
			/* xy位置控制 */
			// 位置控制器输出结果保存在axis_Ref
			// 20Hz
			XY_Control(rc_in, axis_Ref);
			
			/* 姿态控制 */
			// xy位置控制器输出的axis_Ref作为姿态控制器的Ref
			// 200Hz
			Att_Control(axis_Ref);
		}
		else // 姿态模式
		{
			/* 获取pitch roll角度设定值,yaw速率 */
			for (axis = 0; axis < 3; axis++)
			{
				if (axis == YAW)	// YAW
				{
					rc_in[axis] = K_COFF_YAW * (float)(RC_MID_VALUE - RC[axis]);
					applyDeadband(rc_in[axis], 1.0f);
				}
				else				// PITCH and ROLL
				{
					rc_in[axis] = K_COFF_ANGLE * (float)(RC_MID_VALUE - RC[axis]);
					applyDeadband(rc_in[axis], 0.2f);
				}

			}
			
			/* 姿态控制 */
			// 200Hz
			Att_Control(rc_in);
		}
		
		/* 高度控制 */
		// 200Hz
		Z_Control(RC[THROTTLE]);
		
		/* 油门输出 */
		if (f.ALT_HOLD_MODE || f.GPS_HOLD_MODE)
			WriteMotors(outputPID.alt_PID);		// 定高模式或GPS定点模式
		else
			WriteMotors(outputPID.thr_PID);		// 手动模式
		
		OSTimeDlyHMSM(0, 0, 0, QUADCONTROL_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

/*******************************************************
函数名:	void WriteMotors(const int16_t throttle)
说明:	电机输出
入口:	无
出口:	无
备注:	
		非定高模式时,油门控制周期为程序运行周期
		开启定高模式后,油门控制周期为定高传感器采集周期
*******************************************************/
void WriteMotors(const int16_t throttle)
{
	int8_t axis;
	
#if defined(QUADP)		// +模式飞行
	/* 给出PWM控制量到四个电机-->+模式控制 */
	/* 特别注意,这里输出反相了,因为误差是反的 */
	Motors[0] = throttle + PIDMIX(+1,  0, -1);
	Motors[1] = throttle + PIDMIX( 0, +1, +1);
	Motors[2] = throttle + PIDMIX(-1,  0, -1);
	Motors[3] = throttle + PIDMIX( 0, -1, +1);
	/* +模式单轴测试 */
	/* Pitch */
//	Motors[0] = throttle + PIDMIX(+1,  0,  0);
//	Motors[1] =        0 + PIDMIX( 0,  0,  0);
//	Motors[2] = throttle + PIDMIX(-1,  0,  0);
//	Motors[3] =        0 + PIDMIX( 0,  0,  0);
//	/* Roll */
//	Motors[0] =        0 + PIDMIX( 0,  0,  0);
//	Motors[1] = throttle + PIDMIX( 0, +1,  0);
//	Motors[2] =        0 + PIDMIX( 0,  0,  0);
//	Motors[3] = throttle + PIDMIX( 0, -1,  0);
//	/* 力矩测试 */
//	Motors[0] = throttle + PIDMIX( 0,  0,  0);
//	Motors[1] = throttle + PIDMIX( 0,  0,  0);
//	Motors[2] = throttle + PIDMIX( 0,  0,  0);
//	Motors[3] = throttle + PIDMIX( 0,  0,  0);

#elif defined(QUADX)	// X模式飞行
	/* 给出PWM控制量到四个电机-->X模式控制 */
	/* 特别注意,这里输出反相了,因为误差是反的 */
//	Motors[0] = throttle + PIDMIX(+1, +1, -1);
//	Motors[1] = throttle + PIDMIX(-1, +1, +1);
//	Motors[2] = throttle + PIDMIX(-1, -1, -1);
//	Motors[3] = throttle + PIDMIX(+1, -1, +1);
	Motors[0] = throttle + PIDMIX(+1, +1, 0);
	Motors[1] = throttle + PIDMIX(-1, +1, 0);
	Motors[2] = throttle + PIDMIX(-1, -1, 0);
	Motors[3] = throttle + PIDMIX(+1, -1, 0);
//	/* x模式单轴测试 */
//	/* Pitch */	
//	Motors[0] = throttle + PIDMIX(+1,  0,  0);
//	Motors[1] = throttle + PIDMIX(-1,  0,  0);
//	Motors[2] = throttle + PIDMIX(-1,  0,  0);
//	Motors[3] = throttle + PIDMIX(+1,  0,  0);
	/* 力矩测试 */
//	Motors[0] = throttle + PIDMIX( 0,  0,  0);
//	Motors[1] = throttle + PIDMIX( 0,  0,  0);
//	Motors[2] = throttle + PIDMIX( 0,  0,  0);
//	Motors[3] = throttle + PIDMIX( 0,  0,  0);
#endif	// 飞行模式选择

	/* 电机输出限幅 */
	for (axis = 0; axis < 4; axis++)
		Motors[axis] = Constrain_int(Motors[axis], MIN_PWM_LIMIT, MAX_PWM_LIMIT);
	
	/* 三段处理是为了在解锁飞控时,同时解锁电调,产生的效果是飞控解锁时电机会响两声 */
	if (!f.ARMED)
	{	// 未解锁
		TIM_SetCompare1(TIM3, 0);
		TIM_SetCompare2(TIM3, 0);
		TIM_SetCompare3(TIM3, 0);
		TIM_SetCompare4(TIM3, 0);
	}
	else if (throttle <= RC_THROTTLE_CHECK)
	{	// 已解锁,但油门摇杆低于检查值
		TIM_SetCompare1(TIM3, MIN_PWM_LIMIT);
		TIM_SetCompare2(TIM3, MIN_PWM_LIMIT);
		TIM_SetCompare3(TIM3, MIN_PWM_LIMIT);
		TIM_SetCompare4(TIM3, MIN_PWM_LIMIT);
	}
	else
	{	// 已解锁,油门高于检查值,准备起飞
		TIM_SetCompare1(TIM3, Motors[0]);
		TIM_SetCompare2(TIM3, Motors[1]);
		TIM_SetCompare3(TIM3, Motors[2]);
		TIM_SetCompare4(TIM3, Motors[3]);
	}
}
