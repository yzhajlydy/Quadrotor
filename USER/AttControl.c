#include "includes.h"

/* USART1有线调试参数组 */
/* 串级PID组 */
float angleRate_bf_Ref[3];		// PID外环输出
float angleRateLoop_bf_PTerm[3];// 角速度环P项
float angleRateLoop_bf_ITerm[3];// 角速度环I项
float angleRateLoop_bf_DTerm[3];// 角速度环D项
float angle_ef_Ref[3];			// 导航坐标系下的欧拉角期望,与RC输入相关
float angleRate_ef_Ref[3];		// 导航坐标系下的角速度期望,与RC输入相关

//-----系统标志-----//
union _Flags_uTag f = 
{
	0x0004	// 从上往下---> LSB-->MSB,高位补0
//	0,  // RC_ONLINE:1;		RC遥控器在线标志
//	0,  // ARMED:1;			飞控解锁标志
//	1,  // HORIZON_MODE:1;	水平模式飞行标志
//	0,  // HEADING_MODE:1;	航向飞行模式标志
//	0,  // ALT_HOLD_MODE:1;	高度保持模式标志
//	0,  // GPS_HOME_MODE:1;	GPS返航模式标志
//	0,  // GPS_HOLD_MODE:1;	GPS定点模式标志
//	0,	// HGS_CTL_MODE:1;	HGS体感控制标志
//	0	// HGS_DEBUG_MODE:1;HGS调试模式
};

//-----PID参数-----//
struct _PIDParam_Tag pid[PIDITEMS] = 
{
	/*   P	    I      D */
	{ 3.5f,  0.0f,	0.0f},		// 角度环Pitch
	{ 3.5f,  0.0f, 	0.0f},		// 角度环Roll
	{ 3.5f,  0.0f, 	0.0f},		// 角度环Yaw
	{ 0.6f,  0.2f, 	0.2f},		// 角速度环Level
	{ 1.5f,  0.1f, 	0.0f},		// 角速度环Yaw
	{ 2.0f,  0.0f, 	0.0f},		// 垂直高度环AltZ
	{ 2.0f,  0.0f, 	0.0f},		// 垂直速度环VelZ
	{ 0.8f,  0.5f, 	0.0f},		// 垂直加速度计环AccZ
	{ 1.0f,  0.0f, 	0.0f},		// xy位置环xyPos
	{ 1.0f,  0.0f, 	0.0f},		// xy速度环xyVel
};

//-----误差组-----//
struct _ErrorsGroup_Tag error = 
{
	/* PITCH  ROLL   YAW */
	{   0.0f, 0.0f, 0.0f},		// 角度误差
	{   0.0f, 0.0f, 0.0f},		// 角速度误差
	{   0.0f, 0.0f, 0.0f},		// 速率误差
	{   0.0f, 0.0f, 0.0f},		// 加速度误差
	{   0.0f, 0.0f, 0.0f},		// 位置误差
};

//-----PID输出组-----//
struct _outputPID_Tag outputPID = 
{
	/* PITCH  ROLL   YAW */
	{      0,    0,     0},		// 姿态PID输出
	0,							// 定高PID输出
	0							// 油门PID输出
};

//-----HGS体感控制给定-----//
struct _HGS_Control_Tag HGSRef =
{
	/*  X     Y     Z*/
	{0.0f, 0.0f, 0.0f},			// 三轴姿态给定
	{0.0f, 0.0f, 0.0f}			// 三轴位置给定
};

/*****************************************
函数名:	float wrap_180_float(float angle)
说明:	角度范围在-180~+180°循环
入口:	float angle	待转换角度
出口:	float		转换好后的角度
备注:	无
******************************************/
static float wrap_180_float(float angle)
{
    while (angle > 180.0f) 
		angle -= 360.0f;
    while (angle < -180.0f)
		angle += 360.0f;
	
    return angle;
}

/***********************************************************************************
函数名:	static void frame_conversion_ef_to_bf(float ef_vector[], float bf_vector[])
说明:	earth frame到body frame的转换
入口:	float ef_vector[]	earth frame向量
		float bf_vector[]	body frame向量
出口:	无
备注:	无
***********************************************************************************/
//static void frame_conversion_ef_to_bf(float ef_vector[], float bf_vector[])
//{
//	// 转换顺序Z-Y-X
//#if defined(NO_MATH_TABLE)
//	bf_vector[X] = ef_vector[X] - sin(att.angle[ROLL] * DEG2RAD) * ef_vector[Z];
//	bf_vector[Y] = cos(att.angle[PITCH] * DEG2RAD) * ef_vector[Y] + sin(att.angle[PITCH] * DEG2RAD) * cos(att.angle[ROLL] * DEG2RAD) * ef_vector[Z];
//	bf_vector[Z] = -sin(att.angle[PITCH] * DEG2RAD) * ef_vector[Y] + cos(att.angle[PITCH] * DEG2RAD) * cos(att.angle[ROLL] * DEG2RAD) * ef_vector[Z];
//#else
//	bf_vector[X] = ef_vector[X] - arm_sin_f32(att.angle[ROLL] * DEG2RAD) * ef_vector[Z];
//	bf_vector[Y] = arm_cos_f32(att.angle[PITCH] * DEG2RAD) * ef_vector[Y] + arm_sin_f32(att.angle[PITCH] * DEG2RAD) * arm_cos_f32(att.angle[ROLL] * DEG2RAD) * ef_vector[Z];
//	bf_vector[Z] = -arm_sin_f32(att.angle[PITCH] * DEG2RAD) * ef_vector[Y] + arm_cos_f32(att.angle[PITCH] * DEG2RAD) * arm_cos_f32(att.angle[ROLL] * DEG2RAD) * ef_vector[Z];
//#endif
//}

/************************************************************
函数名:	void Att_Control(float axis_Ref[])
说明:	姿态控制
入口:	float axis_Ref[]	三轴的给定
出口:	无
备注:	串级PID,外环为角度环PI控制,内环为角速度环PID控制
		其中有  大角度放弃控制  和  悬停绿灯指示
		
摇杆输出pitch和roll的期望角度,yaw的期望角速度

姿态解算的角度为earth frame下的角度
陀螺仪输出的角速度为body frame下的绕轴角速度
这两个物理量是不能同时做比较来控制四轴的角度和角速度
必须将其放置在同一坐标系下
这里将earth frame下的Euler angles误差旋转至body frame下
参见:
http://www.chrobotics.com/library/understanding-euler-angles

---控制器全部在body frame中运行和控制---
*************************************************************/
void Att_Control(float axis_Ref[])
{
	static float LastAngleRate[3];			// 上次角速度
	static float delta[3];					// 上次角速度微分
	static float delta_last[3];
	static float angleLoop_ef_ITerm[3];		// 角度环I项
//	static float angleRateLoop_ITerm[3];	// 角速度环I项
//	static float angleRateLoop_DTerm[3];	// 角速度环D项
//	static float angle_ef_Ref[3];			// 导航坐标系下的欧拉角期望,与RC输入相关
//	static float angleRate_ef_Ref[3];		// 导航坐标系下的角速度期望,与RC输入相关
	
	uint8_t axis;							// 0:Pitch,1:Roll,2:Yaw
//	float angleRate_bf_Ref[3];				// 角速度环参考
	float angleLoop_bf_Pterm[3];			// 角度环P项
//	float angleRateLoop_bf_PTerm[3];		// 角速度环P项
	float angleRate_bf_Desired[3];			// body frame下的角速度前馈量-->专用于yaw的控制
	
	/* 倾角太大,放弃控制 */
	if (fabs(att.angle[PITCH]) >= 50.0f || fabs(att.angle[ROLL]) >= 50.0f)
	{
		LED_TILT(0);		// 蓝灯亮起
		f.ARMED = 0;		// 飞机上锁
		return;
	}
	LED_TILT(1);			// 蓝灯熄灭

	/* 获取期望角度(pitch and roll)和角速度(rate of yaw) */
	/* axis=0,1,2-->Pitch,Roll,Yaw */
	for (axis = 0; axis < 3; axis++)
	{	// YAW, 角速度
		if (axis == YAW)
			angleRate_ef_Ref[axis] = axis_Ref[axis] * ACRO_YAW_P;
		else
			angle_ef_Ref[axis] = axis_Ref[axis];
	}
	
	/* 获取误差 --> earth frame */
	for (axis = 0; axis < 3; axis++)
	{
		/* 得到当前系统的角度误差 -->  遥控器期望值-当前机体角度 */
		if (axis == YAW)
		{	// YAW
			if (f.HEADING_MODE)	// 航向模式,机头朝正北
			{
				error.ef_angle[axis] = wrap_180_float(angle_ef_Ref[axis] - att.angle[axis]);
				error.ef_angle[axis] = Constrain_float(error.ef_angle[axis], -MAX_YAW, MAX_YAW);
			}
			else				// 无头模式
			{
				/* 起飞之前将当前角度幅值给期望角度 */
				if (outputPID.thr_PID <= INTEGRAL_THR)
					angle_ef_Ref[axis] = att.angle[axis];
				error.ef_angle[axis] = wrap_180_float(angle_ef_Ref[axis] - att.angle[axis]);
				error.ef_angle[axis] = Constrain_float(error.ef_angle[axis], -MAX_YAW, MAX_YAW);
				
				/* 限幅之后,使得yaw期望限制在当前yaw角度的一个范围之内,重新计算yaw期望 */
				angle_ef_Ref[axis] = error.ef_angle[axis] + att.angle[axis];
				
				/* 将当前摇杆位置积分,得到新的yaw期望角度 */
				angle_ef_Ref[axis] += angleRate_ef_Ref[axis] * CNTLCYCLE;
				angle_ef_Ref[axis] = wrap_180_float(angle_ef_Ref[axis]);
			}
		}
		else
			error.ef_angle[axis] = angle_ef_Ref[axis] - att.angle[axis];
	}
	
	/* 将earth frame下的Euler angles误差转换至body frame下的Euler angles误差 */
//	frame_conversion_ef_to_bf(error.ef_angle, error.bf_angle);
	error.bf_angle[PITCH] = error.ef_angle[PITCH];
	error.bf_angle[ROLL] = error.ef_angle[ROLL];
	error.bf_angle[YAW] = error.ef_angle[YAW];
	
	/* 将body frame下的Euler angles误差转换为body frame下的角速度给定 */
	for (axis = 0; axis < 3; axis++)
	{
		/* 角度环P项 = Kp * error_angle */
		angleLoop_bf_Pterm[axis] = pid[axis].Kp * error.bf_angle[axis];
		
		/* 角度环I项 = Ki * error_angle_I */
		/* 飞机快要起飞时才引入积分,防止初始状态下就开始积分 */
		// 定高时,thr_PID值不再改变,其值等于定高瞬间的油门值
		if (outputPID.thr_PID >= INTEGRAL_THR)
		{
			angleLoop_ef_ITerm[axis] += pid[axis].Ki * error.bf_angle[axis] * CNTLCYCLE;
			angleLoop_ef_ITerm[axis] = Constrain_float(angleLoop_ef_ITerm[axis], -50.0f, 50.0f);
		}
		else	// 积分清零
		{
			angleLoop_ef_ITerm[axis] = 0.0f;
		}
		
		/* 角度环PI输出 --> 作为角速度环的Ref */
		/* outputPI_AngleLoop = PTerm_Angle + ITerm_Angle */
		angleRate_bf_Ref[axis] = angleLoop_bf_Pterm[axis] + angleLoop_ef_ITerm[axis];
	}
	
	/* pitch和roll不做前馈控制 */
	angleRate_ef_Ref[PITCH] = angleRate_ef_Ref[ROLL] = 0.0f;
	
	/* 将earth frame下的角速度给定前馈给body frame下的角速度给定 */
//	frame_conversion_ef_to_bf(angleRate_ef_Ref, angleRate_bf_Desired);
	angleRate_bf_Desired[PITCH] = angleRate_ef_Ref[PITCH];
	angleRate_bf_Desired[ROLL] = angleRate_ef_Ref[ROLL];
	angleRate_bf_Desired[YAW] = angleRate_ef_Ref[YAW];
	angleRate_bf_Ref[YAW] += angleRate_bf_Desired[YAW];
	
	/* 角速度环PID --> body frame*/
	for (axis = 0; axis < 3; axis++)
	{
		/* 角速度环PID */
		/* Error = Ref - Feedback --> 角速度环中,角速度误差=角速度设定-角速度反馈(直接利用陀螺仪) */
		error.bf_angleRate[axis] = angleRate_bf_Ref[axis] - imu.gyroFilter[axis];
		
		/* 角速度环P项 = Kp * error_angleRate */
		if (axis == YAW)
			angleRateLoop_bf_PTerm[axis] = pid[PIDRATEYAW].Kp * error.bf_angleRate[axis];
		else
			angleRateLoop_bf_PTerm[axis] = pid[PIDLEVEL].Kp * error.bf_angleRate[axis];
		
		/* 角速度环I项 */
		/* 飞机快要起飞时才引入积分,防止初始状态下就开始积分 */
		// 定高时,thr_PID值不再改变,其值等于定高瞬间的油门值
		if (outputPID.thr_PID >= INTEGRAL_THR)
		{
			if (axis == YAW)
				angleRateLoop_bf_ITerm[axis] += pid[PIDRATEYAW].Ki * error.bf_angleRate[axis] * CNTLCYCLE;
			else
				angleRateLoop_bf_ITerm[axis] += pid[PIDLEVEL].Ki * error.bf_angleRate[axis] * CNTLCYCLE;
			
			angleRateLoop_bf_ITerm[axis] = Constrain_float(angleRateLoop_bf_ITerm[axis], -100.0f, 100.0f);
		}
		else	// 积分清零
		{
			angleRateLoop_bf_ITerm[axis] = 0.0f;
		}
		
		/* 角速度环微分项 --> delta = 本次角速度误差 - 上次角速度误差 */
		/* 标准微分公式:微分系数Kd=Kp*Td/Ts,Ts为采样时间,Td为微分时间 */
		/* Low-pass Filter */
		// Sample Rate = 200Hz, cutoff_frequency = 20Hz
		// 0.3859 = Sample Rate / (Sample Rate + rc)
		// rc = 1/(2*PI*cutoff_frequency)
		delta[axis] = (error.bf_angleRate[axis] - LastAngleRate[axis]) / (CNTLCYCLE * 1000.0f);
		delta[axis] = delta_last[axis] + 0.3859f * (delta[axis] - delta_last[axis]);
		delta_last[axis] = delta[axis];
		LastAngleRate[axis] = error.bf_angleRate[axis];
		if (axis == YAW)
			angleRateLoop_bf_DTerm[axis] = pid[PIDRATEYAW].Kd * delta[axis];
		else
			angleRateLoop_bf_DTerm[axis] = pid[PIDLEVEL].Kd * delta[axis];
		
		/* 角速度环PID输出 --> outputPID = PTerm_AngleRate + ITerm_AngleRate + DTerm_AngleRate */
		outputPID.att_PID[axis] = Constrain_int((int16_t)(angleRateLoop_bf_PTerm[axis] + angleRateLoop_bf_ITerm[axis] + angleRateLoop_bf_DTerm[axis]),-200,200);
	}
	
	/* 稳定指示灯,绿灯.当误差角度小于0.5°时,判定为基本稳定,绿灯亮起 */
	if (fabs(att.angle[PITCH]) <= 0.5f && fabs(att.angle[ROLL]) <= 0.5f)
		LED_LEVEL(0);
	else
		LED_LEVEL(1);
}
