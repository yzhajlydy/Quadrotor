#include "includes.h"

/* 位置估计任务 */
// 运行速度 200Hz
OS_TCB	PosEstimateTCB;
CPU_STK PosEstimateStk[POSESTIMATE_CFG_TASK_STK_SIZE];
void 	Pos_Estimate(void *p_arg);

/* 起飞静置去除加速度偏置任务 */
// 运行速度 200Hz
OS_TCB	TakeOffStandbyTCB;
CPU_STK TakeOffStandbyStk[TAKEOFF_CFG_TASK_STK_SIZE];
void 	TakeOff_Standby(void *p_arg);

//-----机体位置与速度、加速度-----//
Position_Def location = 
{
	/*	x	   y	   z */
	{0.0f,	0.0f,	0.0f},	// 三轴位置(cm)
	{0.0f,	0.0f,	0.0f},	// 三轴速度(cm/s)
	{0.0f,	0.0f,	0.0f},	// 三轴加速度(cm/s/s)
	0.0f,					// 气压计计算得来的高度(cm)
	{0.0f,	0.0f		},	// GNSS模块的XY位置(cm)
	{0.0f,	0.0f,	0.0f}	// HOME位置(cm)
};

//-----位置估计相关变量-----//
static float accoffset[3];
static float pos_base[3];	// 位置基值,最终估计位置location.pos=pos_base+pos_correction,earth frame
static float pos_correction_ef[3] = {0.0f,0.0f,0.0f};	// 位置误差校正项,earth frame

/*********************************************
函数名:	void TakeOff_Standby(void *p_arg)
说明:	起飞静置,用于位置估计初始化
入口:	void *p_arg MPU6050输出
出口:	无
备注:	运行速度 200Hz
		飞控上电静置一段时间后,发送LED闪烁标志
		并开启位置估计任务,删除本任务
*********************************************/
void TakeOff_Standby(void *p_arg)
{
	uint32_t axis;
	uint32_t collect_offset = 0, waitfor_att = 0;
	float ef_acc[3] = {0.0f,0.0f,0.0f};	// 导航坐标系下的加速度
	float ax, ay, az;	// MPU6050三轴加速度
	
	float spitch, cpitch;
	float sroll, croll;
	float syaw, cyaw;
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 获取MPU6050的6轴数据 */
		ax = ((IMU_Def *)p_arg)->accelFilter[X];
		ay = ((IMU_Def *)p_arg)->accelFilter[Y];
		az = ((IMU_Def *)p_arg)->accelFilter[Z];
		
#if defined(NO_MATH_TABLE)
		spitch = sin(att.angle[PITCH] * DEG2RAD);
		cpitch = cos(att.angle[PITCH] * DEG2RAD);
		sroll = sin(att.angle[ROLL] * DEG2RAD);
		croll = cos(att.angle[ROLL] * DEG2RAD);
		syaw = sin(att.angle[YAW] * DEG2RAD);
		cyaw = cos(att.angle[YAW] * DEG2RAD);
#else
		spitch = arm_sin_f32(att.angle[PITCH] * DEG2RAD);
		cpitch = arm_cos_f32(att.angle[PITCH] * DEG2RAD);
		sroll = arm_sin_f32(att.angle[ROLL] * DEG2RAD);
		croll = arm_cos_f32(att.angle[ROLL] * DEG2RAD);
		syaw = arm_sin_f32(att.angle[YAW] * DEG2RAD);
		cyaw = arm_cos_f32(att.angle[YAW] * DEG2RAD);
#endif
		/* accZ(n) = accZ[nCb * axyz(b)] - 1g  */
		/* b系中的加速度计输出axyz旋转至n系中的Z轴分量后减去g的输出 */
		/* 这里可以直接采用四元数旋转到n系,这里采用三角函数旋转方法,注意旋转顺序为z-y-x,一般书上为z-x-y */
		ef_acc[X] = croll * cyaw * ax + (spitch * sroll * cyaw - cpitch * syaw) * ay + (cpitch * sroll * cyaw + spitch * syaw) * az;
		ef_acc[Y] = croll * syaw * ax + (spitch * sroll * syaw + cpitch * cyaw ) * ay + (cpitch * sroll * syaw - spitch * cyaw) * az;
		ef_acc[Z] = -sroll * ax + spitch * croll * ay + cpitch * croll * az;
		
		/* 加速度单位转换 --> m/s/s */
		for (axis = 0; axis < 3; axis++)
			ef_acc[axis] *= ACC_1G / ACC_CALIBRATION_COFF;
			
		/* -1g, 得到z轴线性加速度,xy平面无须改动 */
		ef_acc[YAW] -= ACC_1G;
		
		/* 三轴线性加速度m/s/s-->cm/s/s */
		for (axis = 0; axis < 3; axis++)
			ef_acc[axis] *= 100.0f;
		
		/* 等待姿态稳定 */
		/* 等待时间800 * CNTLCYCLE */
		if (waitfor_att > 800)
		{
			/* 运行100次,用于消除静态加速度常量偏差 */
			if (collect_offset < 100)
			{
				/* 发布事件标志 */
				OSFlagPost((OS_FLAG_GRP	*)&LED_Flags_Grp,		// 事件标志组
						   (OS_FLAGS	 )FLY_ENABLE,			// 发布的标志
						   (OS_OPT		 )OS_OPT_POST_FLAG_SET,	// 选项
						   (OS_ERR 		*)&err);				// 返回错误代码
				
				if (err != OS_ERR_NONE)
				{
					while(1);
				}
				
				collect_offset++;
				for (axis = 0; axis < 3; axis++)
					accoffset[axis] += ef_acc[axis];
				
				OSTimeDlyHMSM(0, 0, 0, POSESTIMATE_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
			}
			else if (collect_offset == 100)
			{
				/* 记录当前气压、温度和高度 */
				baro.pre[HOME] = baro.pre[CURRENT];
				baro.temp[HOME] = baro.temp[CURRENT];
				baro.alt[HOME] = baro.alt[CURRENT];
				
				/* 记录当前经纬度为HOME位置 */
				location.home_pos[X] = GNSS.lon;
				location.home_pos[Y] = GNSS.lat;
				
				/* 位置估计任务 */
				// 运行速度 500Hz
				OSTaskCreate((OS_TCB       *)&PosEstimateTCB,										// 任务控制块TCB入口地址
							 (CPU_CHAR     *)"Pos Estimate",										// 任务名字
							 (OS_TASK_PTR   )Pos_Estimate,											// 任务函数入口地址
							 (void         *)&imu,													// 传递给任务函数的参数
							 (OS_PRIO       )POSESTIMATE_CFG_TASK_PRIO,								// 任务优先级
							 (CPU_STK      *)&PosEstimateStk[0u],									// 任务堆栈基地址
							 (CPU_STK_SIZE  )PosEstimateStk[POSESTIMATE_CFG_TASK_STK_SIZE / 10u],	// 任务堆栈深度限位
							 (CPU_STK_SIZE  )POSESTIMATE_CFG_TASK_STK_SIZE,							// 任务堆栈大小
							 (OS_MSG_QTY    )0u,													// 任务内部消息队列能够接收的最大消息数目,为0时禁止接收消息
							 (OS_TICK       )0u,													// 当使能时间片轮转时的时间片长度,为0时为默认长度
							 (void         *)0u,													// 用户补充的存储区
							 (OS_OPT        )(OS_OPT_TASK_STK_CHK | OS_OPT_TASK_STK_CLR),			// 任务选项
							 (OS_ERR       *)&err);													// 存放该函数错误时的返回值
				
				if (err != OS_ERR_NONE)
				{
					while(1);
				}
				
				/* 删除起飞静置去除加速度偏置任务 */
				OSTaskDel(&TakeOffStandbyTCB, &err);
				
				if (err != OS_ERR_NONE)
				{
					while(1);
				}
			}
		}
		else
		{
			waitfor_att++;
			
			OSTimeDlyHMSM(0, 0, 0, TAKEOFF_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
		}
	}
}

/***************************************************
函数名:	static void Check_GNSS(float pos_error[])
说明:	检查GNSS信号是否有效,否则当前误差会衰减
入口:	float pos_error[]	earth frame下的位置误差
出口:	无
备注:	运行速度同Pos_Estimate() 200Hz
****************************************************/
static void Check_GNSS(float pos_error_ef[])
{
	static uint32_t last_gps_time;
	static uint32_t gps_timeout = 0;
	static uint8_t gps_fix_failed = 0;
	
	/* 检查GNSS模块是否输出新数据 */
	// 当GNSS模块长时间未输出数据时,误差衰减
	if (ubx_nav_pvt.time.GPS_time != last_gps_time)
	{
		/* GNSS模块数据有效时才进行误差计算 */
		if (ubx_nav_pvt.fix_type == FIX_3D)
		{
			/* 根据经纬度计算距离HOME位置的欧氏距离 */
			location.gps_xy[X] = (float)(GNSS.lon - location.home_pos[X]) * LON_TO_CM;
			location.gps_xy[Y] = (float)(GNSS.lat - location.home_pos[Y]) * LAT_TO_CM;
			
			/* GPS刚接收到新的数据 */
			// 重置位置估计基值
			if (gps_fix_failed)
			{
				gps_fix_failed = 0;
				pos_base[X] = location.gps_xy[X];
				pos_base[X] = location.gps_xy[Y];
				pos_correction_ef[X] = pos_correction_ef[Y] = 0.0f;
				pos_error_ef[X] = pos_error_ef[Y] = 0.0f;
			}
			else
			{
				/* 得到xy误差 */
				pos_error_ef[X] = location.gps_xy[X] - location.pos[X];
				pos_error_ef[Y] = location.gps_xy[Y] - location.pos[Y];
			}
		}
		else // GNSS模块输出时间信号,但是无fix,表明GPS信号很差
		{
			gps_fix_failed = 1;
			pos_error_ef[X] *= 0.8f;
			pos_error_ef[Y] *= 0.8f;
		}
		/* 清零timeout标志,重新计数 */
		gps_timeout = 0;
		
		/* 记录本次更新gps时间 */
		last_gps_time = ubx_nav_pvt.time.GPS_time;
	}
	else
	{
		gps_timeout++;
		
		/* GNSS超时检测,超过一定时间GNSS模块未输出误差衰减 */
		if (gps_timeout >= GNSS_FAILED_TIMEOUT)
		{
			/* 重置计数器 */
			gps_timeout = GNSS_FAILED_TIMEOUT;
			
			pos_error_ef[X] *= 0.9f;
			pos_error_ef[Y] *= 0.9f;
		}
	}
}

/*******************************************************************************
函数名:	void Pos_Estimate(void *p_arg)
说明:	惯性导航位置估计
入口:	void *p_arg MPU6050输出
出口:	无
备注:	运行速度 200Hz
		纯惯性高度通道有两个积分环节,一点点小误差会引起系统发散(速度和位置发散)
		因此高度通道通常要引入其他系统提供的高度信息(气压计\超声波\GPS\雷达等)
		使得惯性通道具有阻尼特性
		通常有"回路反馈法"和"Kalman滤波法"
		这里采用"回路反馈法"-->用超声波提供的高度信息反馈给加速度和速率
		假设反馈给加速度的反馈系数为K2,反馈给速度的系数为K1,根据自动控制理论
		有二阶系统: (参见秦永元<惯性导航>第二版 p192)
		自然振荡角频率Wn = sqrt(K2)
		系统阻尼Zeta = K1 / (2 * sqrt(K2))

		这里未采用上述方法,而是进行三阶互补滤波,用气压计与惯导积分的位置误差分别
		反馈至加速度、速度量,从而消除加速度与速度的零偏
		补偿系数由时间常数决定,参见PosEstmate.h
*******************************************************************************/
void Pos_Estimate(void *p_arg)
{
	uint32_t axis;
	
	float ax, ay, az;	// MPU6050三轴加速度
	float pos_error_ef[3] = {0.0f,0.0f,0.0f};		// lat-lon坐标系下的位置误差(在这里lat-lon坐标系与earth frame一致)
//	float pos_error_hbf[3] = {0.0f,0.0f,0.0f};		// 水平坐标系下的位置误差
	float ef_acc[3] = {0.0f,0.0f,0.0f};			// 导航坐标系下的加速度
	
	static float acc_correction_ef[3];	// 加速度校正项,最终加速度location.acc=hbf_acc+acc_correction,earth frame
//	static float acc_correction_hbf[3];	// 加速度计校正项,horizontal body frame
	static float vel_increase[3];		// 速度增量,earth frame
	
	float spitch, cpitch;
	float sroll, croll;
	float syaw, cyaw;
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 获取MPU6050的6轴数据 */
		ax = ((IMU_Def *)p_arg)->accelFilter[X];
		ay = ((IMU_Def *)p_arg)->accelFilter[Y];
		az = ((IMU_Def *)p_arg)->accelFilter[Z];
		
#if defined(NO_MATH_TABLE)
		spitch = sin(att.angle[PITCH] * DEG2RAD);
		cpitch = cos(att.angle[PITCH] * DEG2RAD);
		sroll = sin(att.angle[ROLL] * DEG2RAD);
		croll = cos(att.angle[ROLL] * DEG2RAD);
		syaw = sin(att.angle[YAW] * DEG2RAD);
		cyaw = cos(att.angle[YAW] * DEG2RAD);
#else
		spitch = arm_sin_f32(att.angle[PITCH] * DEG2RAD);
		cpitch = arm_cos_f32(att.angle[PITCH] * DEG2RAD);
		sroll = arm_sin_f32(att.angle[ROLL] * DEG2RAD);
		croll = arm_cos_f32(att.angle[ROLL] * DEG2RAD);
		syaw = arm_sin_f32(att.angle[YAW] * DEG2RAD);
		cyaw = arm_cos_f32(att.angle[YAW] * DEG2RAD);
#endif
		
		/* accZ(n) = accZ[nCb * axyz(b)] - 1g  */
		/* b系中的加速度计输出axyz旋转至n系中的Z轴分量后减去g的输出 */
		/* 这里可以直接采用四元数旋转到n系,这里采用三角函数旋转方法,注意旋转顺序为z-y-x,一般书上为z-x-y */
		ef_acc[X] = croll * cyaw * ax + (spitch * sroll * cyaw - cpitch * syaw) * ay + (cpitch * sroll * cyaw + spitch * syaw) * az;
		ef_acc[Y] = croll * syaw * ax + (spitch * sroll * syaw + cpitch * cyaw ) * ay + (cpitch * sroll * syaw - spitch * cyaw) * az;
		ef_acc[Z] = -sroll * ax + spitch * croll * ay + cpitch * croll * az;
		
		/* 加速度单位转换 --> m/s/s */
		for (axis = 0; axis < 3; axis++)
			ef_acc[axis] *= ACC_1G / ACC_CALIBRATION_COFF;
		
		/* -1g, 得到z轴线性加速度,xy平面无须改动 */
		ef_acc[YAW] -= ACC_1G;
		
		/* 三轴线性加速度m/s/s-->cm/s/s */
		for (axis = 0; axis < 3; axis++)
			ef_acc[axis] *= 100.0f;
		
		/* 去除加速度偏置,在另一任务中已经获取 */
//		for (axis = 0; axis < 3; axis++)
//			ef_acc[axis] -= accoffset[axis] / 100.0f;
		
		/* 获取气压计当前高度 */
		location.baroalt = baro.alt[CURRENT];
		
		/* 气压计提供绝对高度作为惯性导航高度通道的反馈回路 */
		// pos_error_ef[Z]
		pos_error_ef[Z] = location.baroalt - location.pos[Z];
		
		/* 获取GNSS模块的位置信息,得到xy位置误差 */
		// pos_error_ef[X] & pos_error_ef[Y]
		Check_GNSS(pos_error_ef);

//		/* earth frame的位置坐标转换至horizontal body frame下,推导方式利用三角函数法 */
//		// 在z轴方向上,hbf==ef,即两者等价
//		// APM这里之所以转成hbf是因为要记录acc_correction_hbf变量.否则无需旋转
//#if defined(NO_MATH_TABLE)
//		pos_error_hbf[X] = pos_error_ef[Y] * cos(att.angle[YAW] * DEG2RAD) - pos_error_ef[X] * sin(att.angle[YAW] * DEG2RAD);
//		pos_error_hbf[Y] = pos_error_ef[Y] * sin(att.angle[YAW] * DEG2RAD) + pos_error_ef[X] * cos(att.angle[YAW] * DEG2RAD);
//#else
//		pos_error_hbf[X] = pos_error_ef[Y] * arm_cos_f32(att.angle[YAW] * DEG2RAD) - pos_error_ef[X] * arm_sin_f32(att.angle[YAW] * DEG2RAD);
//		pos_error_hbf[Y] = pos_error_ef[Y] * arm_sin_f32(att.angle[YAW] * DEG2RAD) + pos_error_ef[X] * arm_cos_f32(att.angle[YAW] * DEG2RAD);
//#endif
		
		/* 加速度校正 */
		for (axis = 0; axis < 3; axis++)
			if (axis == Z)	// Z
				acc_correction_ef[axis] += pos_error_ef[axis] * K_ACC_Z * CNTLCYCLE;
			else				// XY
				acc_correction_ef[axis] += pos_error_ef[axis] * K_ACC_XY * CNTLCYCLE;
		
		/* 速度校正 */
		for (axis = 0; axis < 3; axis++)
			if (axis == Z)	// Z
				location.vel[axis] += pos_error_ef[axis] * K_VEL_Z * CNTLCYCLE;
			else				// XY
				location.vel[axis] += pos_error_ef[axis] * K_VEL_XY * CNTLCYCLE;
		
		/* 位置校正 */
		for (axis = 0; axis < 3; axis++)
			if (axis == Z) 	// Z
				pos_correction_ef[axis] += pos_error_ef[axis] * K_POS_Z * CNTLCYCLE;
			else				// XY
				pos_correction_ef[axis] += pos_error_ef[axis] * K_POS_XY * CNTLCYCLE;
		
//		/* horizontal body frame校正项旋转至earth frame */
//		// 与ef->hbf相似,yaw取反即可
//#if defined(NO_MATH_TABLE)
//		acc_correction_ef[X] = acc_correction_hbf[Y] * cos(att.angle[YAW] * DEG2RAD) + acc_correction_hbf[X] * sin(att.angle[YAW] * DEG2RAD);
//		acc_correction_ef[Y] = -acc_correction_hbf[Y] * sin(att.angle[YAW] * DEG2RAD) + acc_correction_hbf[X] * cos(att.angle[YAW] * DEG2RAD);
//#else
//		acc_correction_ef[X] = acc_correction_hbf[Y] * arm_cos_f32(att.angle[YAW] * DEG2RAD) + acc_correction_hbf[X] * arm_sin_f32(att.angle[YAW] * DEG2RAD);
//		acc_correction_ef[Y] = -acc_correction_hbf[Y] * arm_sin_f32(att.angle[YAW] * DEG2RAD) + acc_correction_hbf[X] * arm_cos_f32(att.angle[YAW] * DEG2RAD);
//#endif
		
		/* 速度增量 */
		for (axis = 0; axis < 3; axis++)
			if (axis == Z)	// Z
				vel_increase[axis] = (ef_acc[axis] + acc_correction_ef[axis]) * CNTLCYCLE;
			else				// XY
				vel_increase[axis] = (ef_acc[axis] + acc_correction_ef[axis]) * CNTLCYCLE;
		
		/* 惯性导航下的位置基值(待校正)*/
		// s = v0*t + (1/2)*a*t*t
		for (axis = 0; axis < 3; axis++)
			pos_base[axis] += (location.vel[axis] + 0.5f * vel_increase[axis]) * CNTLCYCLE;
		
		/* 位置估计(校正基值) */
		for (axis = 0; axis < 3; axis++)
			location.pos[axis] = pos_base[axis] + pos_correction_ef[axis];
		
		/* 速度更新 */
		for (axis = 0; axis < 3; axis++)
			location.vel[axis] += vel_increase[axis];
		
		/* 加速度更新 */
		for (axis = 0; axis < 3; axis++)
			location.acc[axis] = ef_acc[axis] + acc_correction_ef[axis];
		
		OSTimeDlyHMSM(0, 0, 0, POSESTIMATE_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}
