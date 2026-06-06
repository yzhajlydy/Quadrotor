#include "includes.h"

/* USART1有线调试参数组 */
/* 定高组 */
float alt_Ref = 0;			// 期望高度
float altHold_ITerm = 0;	// 高度环I项
float altHold_PTerm;		// 高度环P项
float vel_z_Ref;			// 垂直速度给定
float acc_z_Ref;			// 垂直加速度给定

int16_t desired_vel[2];			// 由RC计算而来的期望xy速度
int16_t target_pos[2];			// 由期望xy速度积分而来的目标xy位置
float target_vel[2];			// 目标xy速度,由位置误差输出
float target_acc[2];			// 目标xy加速度
float distance_to_target;		// 距离目标xy位置的2维欧式距离
float total_vel, total_acc;		// xy速度的二维向量长度,即合速度;xy加速度的二维向量长度,即合加速度
float velocityLoop_PTerm[2];	// xy速度环P项
float bf_acc_forward, bf_acc_right;	// body frame下的加速度方向

/**********************************************
函数名:	float Vector2D_Length(float a, float b)
说明:	计算ab两点距离原点的位置
入口:	float a	数a
		float b	数b
出口:	无
备注:	无
**********************************************/
static float Vector2D_Length(float a, float b)
{
	float ret;

	ret = arm_sqrt_f32(a * a + b * b, &ret);
	
	return ret;
}

/**********************************************
函数名:	void Z_Control(uint16_t rc_throttle_in)
说明:	z轴位置控制,即定高
入口:	uint16_t rc_throttle_in	RC油门输入
出口:	无
备注:	分为定高油门与姿态油门
**********************************************/
void Z_Control(uint16_t rc_throttle_in)
{
//	static float alt_Ref = 0;				// 期望高度
//	static float altHold_ITerm = 0; 		// 高度环I项

//	float altHold_PTerm;					// 高度环P项
//	float vel_z_Ref;						// 垂直速度给定
//	float acc_z_Ref;						// 垂直加速度给定
//	float error_vel;						// 手动模式下的垂直速度误差
//	float vel_PTerm;						// 手动模式下的油门P项
	
	if (f.ALT_HOLD_MODE || f.GPS_HOLD_MODE)
	{	// 定高模式或者GPS定点模式
		/* 判断油门摇杆位置决定上升,下降或者定高 */
		if (rc_throttle_in >= THROTTLE_DEADZONE_UP)
		{	// 油门位置超过死区上限,设定最大爬升率
			vel_z_Ref = MAX_CLIMB_RATE * (float)(rc_throttle_in - THROTTLE_DEADZONE_UP) / (float)(RC_MID_VALUE - (RC_MIN_VALUE + DEADZONE_THROTTLE));
			alt_Ref = 0;
		}
		else if (rc_throttle_in <= THROTTLE_DEADZONE_DOWN)
		{	// 油门位置超过死区下限,设定最大下降率
			vel_z_Ref = MAX_DESCENT_RATE * (float)(rc_throttle_in - THROTTLE_DEADZONE_DOWN) / (float)(RC_MID_VALUE - (RC_MIN_VALUE + DEADZONE_THROTTLE));
			alt_Ref = 0;
		}
		else
		{	// 油门在悬停油门位置附近,此时定高
			if (alt_Ref == 0)
				alt_Ref = location.pos[Z];
			
			/* 得到高度误差 = alt_Ref - current_alt */
			error.pos[Z] = alt_Ref - location.pos[Z];
			
			/* 高度误差限幅,并且保持期望高度与当前高度的误差限定在一定范围内 */
			if (error.pos[Z] > MAX_UP_POS)
			{
				alt_Ref = location.pos[Z] + MAX_UP_POS;
				error.pos[Z] = MAX_UP_POS;
			}
			if (error.pos[Z] < -MIN_DOWN_POS)
			{
				alt_Ref = location.pos[Z] - MIN_DOWN_POS;
				error.pos[Z] = -MIN_DOWN_POS;
			}
			
			/* 垂直速度给定 = Kp * error_pos_z */
			vel_z_Ref = pid[PIDALTZ].Kp * error.pos[Z];
			vel_z_Ref = Constrain_float(vel_z_Ref, -MAX_DESCENT_RATE, MAX_CLIMB_RATE);
		}
		
		/* 得到垂直速度误差 = vel_z_Ref - current_vel_z */
		error.vel[Z] = vel_z_Ref - location.vel[Z];
		
		/* 速度低通滤波 */
		error.vel[Z] = LPButter_Vel_Error(error.vel[Z]);
		
		/* 垂直加速度给定 = Kp * error_vel_z*/
		acc_z_Ref = pid[PIDVELZ].Kp * error.vel[Z];
		acc_z_Ref = Constrain_float(acc_z_Ref, -MAX_DESCENT_ACC, MAX_CLIMB_ACC);
		
		/* 得到垂直加速度误差 = acc_z_Ref - current_acc_z */
		error.acc[Z] = acc_z_Ref - location.acc[Z];
		error.acc[Z] = Constrain_float(error.acc[Z], -MAX_DESCENT_ACC, MAX_CLIMB_ACC);
		
		/* 2Hz Butterworth Low-pass Filter */
		error.acc[Z] = LPButter_Acc_Error(error.acc[Z]);
		
		/* 垂直加速度环P项 */
		altHold_PTerm = pid[PIDACCZ].Kp * error.acc[Z];
		
		/* 垂直加速度环I项 */
		if (pid[PIDACCZ].Ki > 1e-6f)
		{
			altHold_ITerm += pid[PIDACCZ].Ki * error.acc[Z] * CNTLCYCLE;
			altHold_ITerm = Constrain_float(altHold_ITerm, -100.0f, 100.0f);
		}
		else
		{
			altHold_ITerm = 0.0f;
		}
		
		/* 修改的油门 = 悬停油门 + 定高PID输出 */
		outputPID.alt_PID = HOVER_THROTTLE + (int16_t)Constrain_float(altHold_PTerm + altHold_ITerm, -200.0f, 200.0f);
	}
	else
	{	// 非定高模式
		/* 重置定高模式参数 */
		alt_Ref = 0;
		altHold_ITerm = 0.0f;
		
		/* 根据悬停油门重新线性化油门,使得摇杆50%时飞机悬停 */
		// 0%->MIN_PWM_LIMIT
		// 50%->HOVER_THROTTLE
		// 100%->MAX_PWM_LIMIT
		if (rc_throttle_in < RC_MID_VALUE)
			outputPID.thr_PID = MIN_PWM_LIMIT + (float)((rc_throttle_in - RC_MIN_VALUE) * (HOVER_THROTTLE - MIN_PWM_LIMIT)) / ((float)(RC_MID_VALUE - RC_MIN_VALUE));
		else if (rc_throttle_in > RC_MID_VALUE)
			outputPID.thr_PID = HOVER_THROTTLE + (float)((rc_throttle_in - RC_MID_VALUE) * (MAX_PWM_LIMIT - HOVER_THROTTLE)) / ((float)(RC_MAX_VALUE - RC_MID_VALUE));
		else
			outputPID.thr_PID = HOVER_THROTTLE;
			
		/* 限定最快爬升速度和最快下降速度 */
//		if (location.vel[YAW] >= MAX_CLIMB_RATE)
//		{	// 上升速度过快,需要降低油门
//			error_vel = MAX_CLIMB_RATE - location.vel[YAW];
//			vel_PTerm = pid[PIDVELZ].Kp * error_vel;
//			/* 最低油门必须比检查油门大,否则当摇杆打到底时,Motors函数会错误认为此时在地面 */
//			outputPID.thr_PID = (int16_t)(Constrain_float(rc_throttle_in + vel_PTerm, RC_THROTTLE_CHECK + 100, 1800));
//		}
//		else if (location.vel[YAW] <= MAX_DESCENT_RATE)
//		{	// 下降速度过快,需要增加油门
//			error_vel = MAX_DESCENT_RATE - location.vel[YAW];
//			vel_PTerm = pid[PIDVELZ].Kp * error_vel;
//			/* 最低油门必须比检查油门大,否则当摇杆打到底时,Motors函数会错误认为此时在地面 */			
//			outputPID.thr_PID = (int16_t)(Constrain_float(rc_throttle_in + vel_PTerm, RC_THROTTLE_CHECK + 100, 1800));
//		}
//		else	// 速度适中,无需更改油门
//			outputPID.thr_PID = rc_throttle_in[THROTTLE];
	}
}

/**********************************************************
函数名:	void XY_Control(float rc_in[], float pos_ctl_out[])
说明:	xy水平面位置控制
入口:	float rc_in[]		RC遥控器输入
		float pos_ctl_out[]	位置控制器输出
出口:	无
备注:	update_step分频10次,得到20Hz的输出频率
**********************************************************/
void XY_Control(float rc_in[], float pos_ctl_out[])
{
	uint8_t axis;
//	float desired_vel[2];			// 由RC计算而来的期望xy速度
//	float target_pos[2];			// 由期望xy速度积分而来的目标xy位置
//	float target_vel[2];			// 目标xy速度,由位置误差输出
//	float target_acc[2];			// 目标xy加速度
//	float distance_to_target;		// 距离目标xy位置的2维欧式距离
//	float total_vel, total_acc;		// xy速度的二维向量长度,即合速度;xy加速度的二维向量长度,即合加速度
//	float velocityLoop_PTerm[2];	// xy速度环P项
//	float bf_acc_forward, bf_acc_right;	// body frame下的加速度方向
	
	static uint8_t update_step = 0;		// 更新步骤
	static uint8_t set_target_pos = 0;	// 设置目标xy位置
	static float velocityLoop_ITerm[2];	// xy速度环I项
	
	/* 分频 */
	if (update_step >= 10)
		update_step = 0;
	
	/* 首次进入定点模式时设置当前xy位置为目标xy位置 */
	if (f.GPS_HOLD_MODE)
	{
		if (!set_target_pos)
		{
			set_target_pos = 1;
			target_pos[X] = location.pos[X];
			target_pos[Y] = location.pos[Y];
		}
	}
	else
		set_target_pos = 0;
	
	switch (update_step)
	{
		// 从RC得到期望水平速度
		// get_desired_vel
		case 0:
			{
				desired_vel[X] = (int16_t)rc_in[X];
				desired_vel[Y] = (int16_t)rc_in[Y];
			}break;
		
		// 根据RC的期望水平速度计算目标水平位置, 0.05-->50ms-->20Hz
		// get_target_pos
		case 1:
			{
				target_pos[X] += (int16_t)(desired_vel[X] * 0.05f);
				target_pos[Y] += (int16_t)(desired_vel[Y] * 0.05f);
			}break;
		
		// 根据目标水平位置与当前水平位置的误差输出目标水平速度
		// get_target_vel
		case 2:
			{
				/* 得到xy位置误差 */
				error.pos[X] = (float)target_pos[X] - location.pos[X];
				error.pos[Y] = (float)target_pos[Y] - location.pos[Y];
				
				/* 限制目标xy位置在以当前xy位置为圆心,半径为MAX_XY_LEASH的圆内 */
				distance_to_target = Vector2D_Length(error.pos[X], error.pos[Y]);
				if (distance_to_target > MAX_XY_LEASH && distance_to_target > 0.0f)
				{
					target_pos[X] = (int16_t)(location.pos[X] + MAX_XY_LEASH * error.pos[X] / distance_to_target);
					target_pos[Y] = (int16_t)(location.pos[Y] + MAX_XY_LEASH * error.pos[Y] / distance_to_target);

					/* 重新更新位置误差 */
					error.pos[X] = (float)target_pos[X] - location.pos[X];
					error.pos[Y] = (float)target_pos[Y] - location.pos[Y];
				}
				
				/* 得到目标xy速度 */
				target_vel[X] = pid[PIDXYPOS].Kp * error.pos[X];
				target_vel[Y] = pid[PIDXYPOS].Kp * error.pos[Y];
				
				/* 限制目标xy速度 */
				total_vel = Vector2D_Length(target_vel[X], target_vel[Y]);
				if (total_vel > MAX_XY_SPEED && total_vel > 0.0f)
				{
					target_vel[X] = MAX_XY_SPEED * target_vel[X] / total_vel;
					target_vel[Y] = MAX_XY_SPEED * target_vel[Y] / total_vel;
				}
			}break;
			
		// 根据目标水平速度与当前水平速度误差输出目标水平加速度
		// get_target_acc
		case 3:
			{
				/* 得到xy速度误差 */
				error.vel[X] = target_vel[X] - location.vel[X];
				error.vel[Y] = target_vel[Y] - location.vel[Y];
				
				/* PTerm = Kp * error */
				for (axis = 0; axis < 2; axis++)
					velocityLoop_PTerm[axis] = pid[PIDXYVEL].Kp * error.vel[axis];
				
				if (pid[PIDXYVEL].Ki > 1e-6f)
				{
					/* ITerm += error */
					for (axis = 0; axis < 2; axis++)
					{
						velocityLoop_ITerm[axis] += pid[PIDXYVEL].Ki * error.vel[axis] * CNTLCYCLE;
						velocityLoop_ITerm[axis] = Constrain_float(velocityLoop_ITerm[axis], -30.0f, 30.0f);
					}
				}
				else
				{
					velocityLoop_ITerm[axis] = 0.0f;
				}
				
				/* pid_out = PTerm + ITerm */
				for (axis = 0; axis < 2; axis++)
					target_acc[axis] = velocityLoop_PTerm[axis] + velocityLoop_ITerm[axis];
				
				/* 限制目标xy加速度 */
				total_acc = Vector2D_Length(target_acc[X], target_acc[Y]);
				if (total_acc > MAX_XY_ACCEL && total_acc > 0.0f)
				{
					target_acc[X] = MAX_XY_ACCEL * target_acc[X] / total_acc;
					target_acc[Y] = MAX_XY_ACCEL * target_acc[Y] / total_acc;
				}
			}break;
		
		// 根据目标水平加速度计算目标水平倾角(作为姿态控制器的输入)
		// get_target_lean_angles
		case 4:
			{
#if defined(NO_MATH_TABLE)
				/* earth frame下的xy目标加速度旋转为horizontal body frame下的xy目标加速度 */
				bf_acc_right = target_acc[X] * cos(att.angle[YAW] * DEG2RAD) + target_acc[Y] * sin(att.angle[YAW] * DEG2RAD);
				bf_acc_forward = -target_acc[X] * sin(att.angle[YAW] * DEG2RAD) + target_acc[Y] * cos(att.angle[YAW] * DEG2RAD);
#else
				bf_acc_right = target_acc[X] * arm_cos_f32(att.angle[YAW] * DEG2RAD) + target_acc[Y] * arm_sin_f32(att.angle[YAW] * DEG2RAD);
				bf_acc_forward = -target_acc[X] * arm_sin_f32(att.angle[YAW] * DEG2RAD) + target_acc[Y] * arm_cos_f32(att.angle[YAW] * DEG2RAD);
#endif
				/* xy水平加速度转换为倾角 */
				/*
					*	1) Multiply the rotation matrices for Pitch and Roll
					*	2) Take the transpose to find R_body_to_world
					*	3) Multiply R_body_to_world * [0;0;1] to find the unit vector in the direction of thrust in world frame
					*	4) Set this equal to [ax, ay, g]. 
					*	5) Solve for tan(pitch), tan(roll) by dividing row 2 by row 3, and row 1 by row 3.
				*/
				// 求解上述方程组即可,注意最后结果取符号,因为加速度给定与姿态角方向相反
				pos_ctl_out[PITCH] = Constrain_float(-atan2(bf_acc_forward, ACC_1G * 100.0f) * RAD2DEG, -MAX_ANGLE, MAX_ANGLE);
#if defined(NO_MATH_TABLE)
				pos_ctl_out[ROLL] = Constrain_float(atan2(bf_acc_right, ACC_1G * 100.0f) * RAD2DEG, -MAX_ANGLE, MAX_ANGLE);
//				pos_ctl_out[ROLL] = Constrain_float(atan2(bf_acc_right * cos(att.angle[PITCH] * DEG2RAD), ACC_1G * 100.0f) * RAD2DEG, -MAX_ANGLE, MAX_ANGLE);
#else
				pos_ctl_out[ROLL] = Constrain_float(atan2(bf_acc_right * arm_cos_f32(att.angle[PITCH] * DEG2RAD), ACC_1G * 100.0f) * RAD2DEG, -MAX_ANGLE, MAX_ANGLE);
#endif
			}break;
			
		default:;
	}
	
	update_step++;
}

