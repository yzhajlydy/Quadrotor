#include "includes.h"

#if !defined(COMPLEMENTARY_FILTER) && !defined(GRADIENT_DESCENT) && !defined(KALMAN_FILTER)
	#error "Please select an AHRS algorithm!(In Config.h)"
#endif

/* 姿态解算任务 */
// 运行速度 200Hz
#if defined(COMPLEMENTARY_FILTER)	// 互补滤波
	OS_TCB	AHRSUpdate_AllTCB;
	CPU_STK AHRSUpdate_AllStk[AHRS_CFG_TASK_STK_SIZE];
	void 	AHRSUpdate_All(void *p_arg);
#elif defined(GRADIENT_DESCENT)		// 梯度下降法
	OS_TCB 	AHRSUpdate_GraDes_AllTCB;
	CPU_STK AHRSUpdate_GraDes_AllStk[AHRS_CFG_TASK_STK_SIZE];
	void 	AHRSUpdate_GraDes_All(void *p_arg);
#elif defined(KALMAN_FILTER)		// 卡尔曼滤波
	OS_TCB 	Kalman_FilterTCB;
	CPU_STK Kalman_FilterStk[AHRS_CFG_TASK_STK_SIZE];
	void 	Kalman_Filter(void *p_arg);
#endif

//-----姿态融合算法选择(见Config.h)-----//
/* 互补滤波 */
#if defined(COMPLEMENTARY_FILTER)
	float twoKp = 2.0f * 13.0f;	// 2倍Kp
	float twoKi = 2.0f * 0.008f;// 2倍Ki
	float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;	// 载体坐标系上的积分误差
	
/* 梯度下降 */
#elif defined(GRADIENT_DESCENT)
	/* 梯度下降法的步长 */
	/*
		* 步长过短,静态性能增强,动态性能减弱
		* 步长过长,静态性能减弱,动态性能增强
		*一般范围在0.03~0.1左右
	*/
	#define BETADEF	0.04f
	
/* Kalman滤波器 */
#elif defined(KALMAN_FILTER)
/*************************************************************************************************
状态变量X:	四元数q
转移矩阵F:	四元数微分方程的矩阵形式
观测变量Z:	由梯度下降法得到的观测四元数sq
观测矩阵H:	4x4单位矩阵
过程噪声Q:	Q_NOISE
观测噪声R:	R_NOISE

由梯度下降法得到的观测四元数sq,设计了自适应系数ADAPTIVE_COFF:
最终的梯度步长g_Beta = Beta_base + ADAPTIVE_COFF * ||W||
其中,	g_Beta_base为静止状态时的梯度基值
		||W||为三轴陀螺仪输出的合角速度的2范数
这个式子的意思是:
当合角速度较小时(物体处于相对静止状态),此时用很小的梯度来计算观测四元数,从而得到更为稳定的静态姿态
当合角速度较大时(物体处于高速运动),此时用较大的梯度来计算观测四元数,增强观测四元数的动态性能

设计了变动观测噪声R_NOISE消除了外部加速度对于姿态解算的影响
结果表明在有外部加速运动时,解算误差在2°以内(可以达到更高精度,但是算法实时性会降低)
处理方式为当前加计输出a - g,求得的结果即可额外的加速度
根据此加速度的值设计了自适应变动的R_NOISE:
当ext_Acc增大时,增大R使得Kalman filter更加相信陀螺仪,用于消除外部加速度的影响
当ext_Acc减小时,减小R使得Kalman filter更加相信加速度计,用加速度计补偿陀螺仪的漂移

**************************************************************************************************/
/*
	* 离散系统方程
	* x(k) = F * x(k-1) + w(k-1)
	* z(k) = H * x(k) + v(k)
	* 
	* x(k)		--- k时刻的真实状态
	* x(k-1)	--- k-1时刻的真实状态
	* F			--- k-1时刻到k时刻的一步转移矩阵
	* w(k-1)	--- k-1时刻的系统噪声(E(w)=0,E(w*wT)=Qk)
	* 
	* z(k)		--- k时刻的测量值
	* H			--- 测量转移矩阵
	* v(k)		--- k时刻的测量噪声(E(v)=0,E(v*vT)=Rk)
	*--------------------------------------------
	* Kalman Filter
	* ^              ^
	* x(k|k-1) = F * x(k-1|k-1)				(1)
	* 							   T
	* P(k|k-1) = F * P(k-1|k-1) * F + Qk	(2)
	* 
	* ^        ^                 ~
	* x(k|k) = x(k|k-1) + K(k) * y(k)		(3)
	* 
	* P(k|k) = (I - K(k) * H) * P(k|k-1)	(4)
	*     
	* 其中:
	* 						T
	* 			P(k|k-1) * H
	* K(k) =  --------------				(5)
	* 			   S(k)
	* 						 T
	* S(k) = H * P(k|k-1) * H + Rk			(6)
	* ~
	* y(k) = z(k) - H * x(k|k-1)			(7)
	* 
	* x(k|k-1)	--- 先验状态估计
	* ^
	* x(k|k)	--- 后验状态估计
	* P(k|k-1)	--- 先验协方差估计
	* P(k|k)	--- 后验协方差估计
	* K(k)		--- k时刻的卡尔曼滤波增益
	* S(k)		--- k时刻的测量余量方差
	* ~
	* y(k)		--- k时刻的测量余量
	*-------------------------------------------
*/
	#define DIM 4				// 系统维数
	#define Q_NOISE 1e-6f		// 过程噪声方差初始值
	#define R_NOISE 5e-5f		// 观测噪声方差初始值
	#define R_NOISE_MAX 5e-4f	// 观测噪声方差最大值
	#define R_NOISE_RATE 900.0f	// 外部加速度对观测噪声的影响因子,值越大,R变动越小,外部加速度对姿态影响大;反之,R变动大,外部加速度对姿态影响小
	
	//----系统模型参数-----//
	arm_matrix_instance_f32 Kalman_q;		// Kalman四元数估计
	arm_matrix_instance_f32 Kalman_q_pre;	// Kalman四元数上次估计
	arm_matrix_instance_f32 z_q;			// 梯度下降法观测四元数
	arm_matrix_instance_f32 z_q_pre;		// 上次梯度下降法观测四元数
	arm_matrix_instance_f32 F;				// 转移矩阵
	
	float Init_Kalman_q[DIM]		= {1,0,0,0};			// 四元数状态变量初始值
	float Init_Kalman_q_pre[DIM]	= {1,0,0,0};			// 上次四元数状态变量初始值
	float Init_z_q[DIM]				= {1,0.1f,0.1f,0.1f};	// 梯度下降法观测四元数初始值
	float Init_z_q_pre[DIM]			= {1,0.1f,0.1f,0.1f};	// 上次梯度下降法观测四元数初始值
	float Init_F[DIM*DIM]			= {						// 转移矩阵初始值
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f
									  };
	
	//-----Kalman预测与更新参数-----//
	arm_matrix_instance_f32 P;				// 估计协方差
	arm_matrix_instance_f32 S;				// 测量余量方差
	arm_matrix_instance_f32 K;				// Kalman增益
	arm_matrix_instance_f32 y;				// 测量余量
	arm_matrix_instance_f32 Unit_Mat;		// 4x4单位矩阵

	float Init_P[DIM*DIM] = {				// 估计协方差初始值
								1.0f,  0.0f, 0.0f, 0.0f,
								0.0f,  1.0f, 0.0f, 0.0f,
								0.0f,  0.0f, 1.0f, 0.0f,
								0.0f,  0.0f, 0.0f, 1.0f
							};
	float Init_S[DIM*DIM] = {				// 测量余量方差初始值
								0.0f, 0.0f, 0.0f, 0.0f,
								0.0f, 0.0f, 0.0f, 0.0f,
								0.0f, 0.0f, 0.0f, 0.0f,
								0.0f, 0.0f, 0.0f, 0.0f
							};
	float Init_K[DIM*DIM] = {				// Kalman增益初始值
								0.0f, 0.0f, 0.0f, 0.0f,
								0.0f, 0.0f, 0.0f, 0.0f,
								0.0f, 0.0f, 0.0f, 0.0f,
								0.0f, 0.0f, 0.0f, 0.0f
							};
	float Init_y[DIM] = {0,0,0,0};			// 测量余量初始值
	float Init_Unit_Mat[DIM*DIM] = {		// 单位矩阵初始值
										1.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 1.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 1.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 1.0f
								   };

	//-----噪声参数-----//
	float R_noise = R_NOISE;				// 当前观测噪声方差
	arm_matrix_instance_f32 Q;				// 过程噪声矩阵
	arm_matrix_instance_f32 R;				// 观测噪声矩阵
	
	float Init_Q[DIM*DIM] = {				// 过程噪声矩阵初始值
								Q_NOISE, 0.0f, 0.0f, 0.0f,
								0.0f, Q_NOISE, 0.0f, 0.0f,
								0.0f, 0.0f, Q_NOISE, 0.0f,
								0.0f, 0.0f, 0.0f, Q_NOISE
							};
	float Init_R[DIM*DIM] = {				// 观测噪声矩阵初始值
								R_NOISE, 0.0f, 0.0f, 0.0f,
								0.0f, R_NOISE, 0.0f, 0.0f,
								0.0f, 0.0f, R_NOISE, 0.0f,
								0.0f, 0.0f, 0.0f, R_NOISE
							};						  

	//-----梯度下降法参数-----//
	#define ADAPTIVE_COFF 0.05f		// 自适应梯度步长系数						  
	float Beta_base = 0.006f;		// 梯度下降法步长

	//-----DSP矩阵运算中间矩阵-----//
	arm_matrix_instance_f32 temp_MatA;
	arm_matrix_instance_f32 temp_MatB;
	arm_matrix_instance_f32 temp_MatC;
	float Init_temp_MatA[DIM*DIM] = {
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f
									};
	float Init_temp_MatB[DIM*DIM] = {
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f,
										0.0f, 0.0f, 0.0f, 0.0f
									};
	float Init_temp_MatC[DIM] = {0,0,0,0};
#endif

//-----机体姿态-----//
struct _Attitude_Tag att = 
{
	{1.0f, 0.0f, 0.0f, 0.0f},		// 姿态四元数
	{0.0f, 0.0f, 0.0f}				// 三轴欧拉角
};									// pitch范围-180°~+180°	-->上正下负
									// roll范围-90°~+90°	-->左负右正
									// yaw范围-180°~+180°	-->逆时针为正,顺时针为负

#if defined(COMPLEMENTARY_FILTER)	// 互补滤波
/*******************************************
函数名:	void AHRSUpdate(void *p_arg)
说明:	陀螺仪+加速度计互补滤波姿态融合算法
入口:	void *p_arg MPU6050输出
出口:	无
备注:	运行速度 500Hz
		http://blog.csdn.net/nemol1990
********************************************/
void AHRSUpdate(void *p_arg)
{
	float ax, ay, az, gx, gy, gz;		// 6轴传感器输入
	float recipNorm;					// 平方根
	float halfvx, halfvy, halfvz;		// 当前姿态在竖直方向上的分量
	float halfex, halfey, halfez;		// 加速度计测得的重力加速度与当前姿态在竖直方向上的分量的向量积误差
	float qa, qb, qc;
	float delta;						// 二阶毕卡法求解微分方程
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 获取MPU6050的6轴数据 */
		ax = ((IMU_Def *)p_arg)->accelFilter[X];
		ay = ((IMU_Def *)p_arg)->accelFilter[Y];
		az = ((IMU_Def *)p_arg)->accelFilter[Z];
		gx = ((IMU_Def *)p_arg)->gyroFilter[X];
		gy = ((IMU_Def *)p_arg)->gyroFilter[Y];
		gz = ((IMU_Def *)p_arg)->gyroFilter[Z];
		
		/* 转换为弧度制 */
		gx = gx * DEG2RAD;
		gy = gy * DEG2RAD;
		gz = gz * DEG2RAD;
		
		/* 加速度计输出有效时,利用加速度计补偿陀螺仪 */
		if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
		{
			/* 单位化加速度计 */
			arm_sqrt_f32(ax * ax + ay * ay + az * az, &recipNorm);
			ax /= recipNorm;
			ay /= recipNorm;
			az /= recipNorm; 
			
			/* 导航坐标系中的重力输出[001]旋转至载体坐标系中vxyz */
			/* 就是方向余弦旋转矩阵的第三列,注意是导航坐标系(n系)到载体坐标系(b系)的,不要弄反了.如果书上是b系到n系,转置即可 */
			halfvx = att.q[1] * att.q[3] - att.q[0] * att.q[2];
			halfvy = att.q[0] * att.q[1] + att.q[2] * att.q[3];
			halfvz = att.q[0] * att.q[0] - 0.5f + att.q[3] * att.q[3];
			
			/* 加速度计测得的重力加速度与当前姿态在竖直方向上的分量的向量积误差 */
			/* 计算公式由矩阵运算推导而来 公式参见http://en.wikipedia.org/wiki/Cross_product 中的Mnemonic部分 */
			halfex = (ay * halfvz - az * halfvy);
			halfey = (az * halfvx - ax * halfvz);
			halfez = (ax * halfvy - ay * halfvx);
			
			/* PI比例积分控制器消除误差 */
			if(twoKi > 0.0f) 
			{
				integralFBx += twoKi * halfex * CNTLCYCLE;		// Ki积分
				integralFBy += twoKi * halfey * CNTLCYCLE;
				integralFBz += twoKi * halfez * CNTLCYCLE;
				gx += integralFBx;		// 将积分误差反馈到陀螺仪上,修正陀螺仪的值
				gy += integralFBy;
				gz += integralFBz;
			}
			else	// 不进行积分运算,只进行比例调节
			{
				integralFBx = 0.0f;
				integralFBy = 0.0f;
				integralFBz = 0.0f;
			}
			
			/* 直接应用比例调节,修正陀螺仪的值 */
			gx += twoKp * halfex;
			gy += twoKp * halfey;
			gz += twoKp * halfez;
		}
		/*
			* 以下为四元数微分方程.将陀螺仪和四元数结合起来,是姿态更新的核心算子
			* 计算方法由矩阵运算推导而来
			* .	  1      
			* q	= - * q x Omega    式中左边是四元数的导数,右边的x是四元数乘法,Omega是陀螺仪的值(即角速度)
			*	  2
			*  .
			* [q0] [0  -wx	-wy	-wz] [q0]
			*  .				
			* [q1] [wx   0	 wz	-wy] [q1]
			*  .  =  				* 
			* [q2] [wy -wz	 0	 wx] [q2]
			*   . 			
			* [q3] [wz	wy	-wx  0 ] [q3]
		*/
		gx *= (0.5f * CNTLCYCLE);
		gy *= (0.5f * CNTLCYCLE);
		gz *= (0.5f * CNTLCYCLE);
		qa = att.q[0];
		qb = att.q[1];
		qc = att.q[2];
		/* 二阶毕卡求解微分方程 */
		delta = (CNTLCYCLE * gx) * (CNTLCYCLE * gx) + (CNTLCYCLE * gy) * (CNTLCYCLE * gy) + (CNTLCYCLE * gz) * (CNTLCYCLE * gz);
		att.q[0] = (1.0f - delta / 8.0f) * att.q[0] + (-qb * gx - qc * gy - att.q[3] * gz);
		att.q[1] = (1.0f - delta / 8.0f) * att.q[1] + ( qa * gx + qc * gz - att.q[3] * gy);
		att.q[2] = (1.0f - delta / 8.0f) * att.q[2] + ( qa * gy - qb * gz + att.q[3] * gx);
		att.q[3] = (1.0f - delta / 8.0f) * att.q[3] + ( qa * gz + qb * gy -   qc * gx);
		
		/* 单位化四元数 */
		arm_sqrt_f32(att.q[0] * att.q[0] + att.q[1] * att.q[1] + att.q[2] * att.q[2] + att.q[3] * att.q[3], &recipNorm);
		att.q[0] /= recipNorm;
		att.q[1] /= recipNorm;
		att.q[2] /= recipNorm;
		att.q[3] /= recipNorm;
		
		/* 四元数到欧拉角转换,转换顺序为Z-Y-X,参见<Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors>.pdf一文,P24 */
		att.angle[PITCH] = atan2(2.0f * att.q[2] * att.q[3] + 2.0f * att.q[0] * att.q[1], -2.0f * att.q[1] * att.q[1] - 2.0f * att.q[2]* att.q[2] + 1.0f) * RAD2DEG;	// Pitch
		att.angle[ROLL] = asin(-2.0f * att.q[1] * att.q[3] + 2.0f * att.q[0]* att.q[2]) * RAD2DEG;																		// Roll
		att.angle[YAW] = atan2(2.0f * att.q[1] * att.q[2] + 2.0f * att.q[0] * att.q[3], -2.0f * att.q[3] * att.q[3] - 2.0f * att.q[2] * att.q[2] + 1.0f) * RAD2DEG;		// Yaw
		
		OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

/****************************************************
函数名:	void AHRSUpdate_All(void *p_arg)
说明:	陀螺仪+加速度计+地磁计互补滤波全姿态融合算法
入口:	void *p_arg MPU6050输出
出口:	无
备注:	运行速度 500Hz
		http://blog.csdn.net/nemol1990
*****************************************************/
void AHRSUpdate_All(void *p_arg)
{
	float ax, ay, az, gx, gy, gz, mx, my ,mz;	// 9轴传感器输入
	float recipNorm;							// 平方根
	float halfvx, halfvy, halfvz;				// 当前姿态在竖直方向上的分量
	float halfex, halfey, halfez;				// 加速度计测得的重力加速度与当前姿态在竖直方向上的分量的向量积误差
	float hx, hy, by, bz;						// hx,hy地磁计在n系中的分量值;by,bz地磁计在n系中的参考值
	float halfwx, halfwy, halfwz;				// 电子罗盘测得的磁力线误差
	float qa, qb, qc;
	float q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;
	float delta;								// 二阶毕卡法求解微分方程
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 获取MPU6050,HMC5883的9轴数据 */
		ax = ((IMU_Def *)p_arg)->accelFilter[X];
		ay = ((IMU_Def *)p_arg)->accelFilter[Y];
		az = ((IMU_Def *)p_arg)->accelFilter[Z];
		gx = ((IMU_Def *)p_arg)->gyroFilter[X];
		gy = ((IMU_Def *)p_arg)->gyroFilter[Y];
		gz = ((IMU_Def *)p_arg)->gyroFilter[Z];
		mx = mag.magFilter[X];
		my = mag.magFilter[Y];
		mz = mag.magFilter[Z];
		
		/* 转换为弧度制 */
		gx = gx * DEG2RAD;
		gy = gy * DEG2RAD;
		gz = gz * DEG2RAD;
		
		/* 只有当电子罗盘有效输出时才进行地磁计的融合,否则只用加速度计融合 */
		if((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f)) 
		{
			/* 加速度计输出有效时,利用加速度计补偿陀螺仪 */
			if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
			{
				/* 单位化加速度计 */
				arm_sqrt_f32(ax * ax + ay * ay + az * az, &recipNorm);
				ax /= recipNorm;
				ay /= recipNorm;
				az /= recipNorm; 
				
				/* 导航坐标系中的重力输出[001]旋转至载体坐标系中vxyz */
				/* 就是方向余弦旋转矩阵的第三列,注意是导航坐标系(n系)到载体坐标系(b系)的,不要弄反了.如果书上是b系到n系,转置即可 */
				halfvx = att.q[1] * att.q[3] - att.q[0] * att.q[2];
				halfvy = att.q[0] * att.q[1] + att.q[2] * att.q[3];
				halfvz = att.q[0] * att.q[0] - 0.5f + att.q[3] * att.q[3];
				
				/* 加速度计测得的重力加速度与当前姿态在竖直方向上的分量的向量积误差 */
				/* 计算公式由矩阵运算推导而来 公式参见http://en.wikipedia.org/wiki/Cross_product 中的Mnemonic部分 */
				halfex = (ay * halfvz - az * halfvy);
				halfey = (az * halfvx - ax * halfvz);
				halfez = (ax * halfvy - ay * halfvx);
				
				/* PI比例积分控制器消除误差 */
				if(twoKi > 0.0f) 
				{
					integralFBx += twoKi * halfex * CNTLCYCLE;		// Ki积分
					integralFBy += twoKi * halfey * CNTLCYCLE;
					integralFBz += twoKi * halfez * CNTLCYCLE;
					gx += integralFBx;		// 将积分误差反馈到陀螺仪上,修正陀螺仪的值
					gy += integralFBy;
					gz += integralFBz;
				}
				else	// 不进行积分运算,只进行比例调节
				{
					integralFBx = 0.0f;
					integralFBy = 0.0f;
					integralFBz = 0.0f;
				}
				
				/* 直接应用比例调节,修正陀螺仪的值 */
				gx += twoKp * halfex;
				gy += twoKp * halfey;
				gz += twoKp * halfez;
			}
			/*
				* 以下为四元数微分方程.将陀螺仪和四元数结合起来,是姿态更新的核心算子
				* 计算方法由矩阵运算推导而来
				* .	1      
				* q	= - * q x Omega    式中左边是四元数的导数,右边的x是四元数乘法,Omega是陀螺仪的值(即角速度)
				*	2
				*  .
				* [q0] [0  -wx	-wy	-wz] [q0]
				*  .				
				* [q1] [wx   0	 wz	-wy] [q1]
				*  .  =  				* 
				* [q2] [wy -wz	 0	 wx] [q2]
				*   . 			
				* [q3] [wz	wy	-wx  0 ] [q3]
			*/
			gx *= (0.5f * CNTLCYCLE);
			gy *= (0.5f * CNTLCYCLE);
			gz *= (0.5f * CNTLCYCLE);
			qa = att.q[0];
			qb = att.q[1];
			qc = att.q[2];
			/* 二阶毕卡求解微分方程 */
			delta = (CNTLCYCLE * gx) * (CNTLCYCLE * gx) + (CNTLCYCLE * gy) * (CNTLCYCLE * gy) + (CNTLCYCLE * gz) * (CNTLCYCLE * gz);
			att.q[0] = (1.0f - delta / 8.0f) * att.q[0] + (-qb * gx - qc * gy - att.q[3] * gz);
			att.q[1] = (1.0f - delta / 8.0f) * att.q[1] + ( qa * gx + qc * gz - att.q[3] * gy);
			att.q[2] = (1.0f - delta / 8.0f) * att.q[2] + ( qa * gy - qb * gz + att.q[3] * gx);
			att.q[3] = (1.0f - delta / 8.0f) * att.q[3] + ( qa * gz + qb * gy -   qc * gx);
			
			/* 单位化四元数 */
			arm_sqrt_f32(att.q[0] * att.q[0] + att.q[1] * att.q[1] + att.q[2] * att.q[2] + att.q[3] * att.q[3], &recipNorm);
			att.q[0] /= recipNorm;
			att.q[1] /= recipNorm;
			att.q[2] /= recipNorm;
			att.q[3] /= recipNorm;
			
			/* 四元数到欧拉角转换,转换顺序为Z-Y-X,参见<Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors>.pdf一文,P24 */
			att.angle[PITCH] = atan2(2.0f * att.q[2] * att.q[3] + 2.0f * att.q[0] * att.q[1], -2.0f * att.q[1] * att.q[1] - 2.0f * att.q[2]* att.q[2] + 1.0f) * RAD2DEG;	// Pitch
			att.angle[ROLL] = asin(-2.0f * att.q[1] * att.q[3] + 2.0f * att.q[0]* att.q[2]) * RAD2DEG;																		// Roll
			att.angle[YAW] = atan2(2.0f * att.q[1] * att.q[2] + 2.0f * att.q[0] * att.q[3], -2.0f * att.q[3] * att.q[3] - 2.0f * att.q[2] * att.q[2] + 1.0f) * RAD2DEG;		// Yaw
			
			OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
		}
		
		/* 加速度计输出有效时,利用加速度计补偿陀螺仪 */
		if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
		{
			/* 单位化加速度计 */
			arm_sqrt_f32(ax * ax + ay * ay + az * az, &recipNorm);
			ax /= recipNorm;
			ay /= recipNorm;
			az /= recipNorm; 
			
			/* 单位化地磁计 */
			arm_sqrt_f32(mx * mx + my * my + mz * mz, &recipNorm);
			mx /= recipNorm;
			my /= recipNorm;
			mz /= recipNorm;
			
			/* 避免重复运算 */
			q0q1 = att.q[0] * att.q[1];
			q0q2 = att.q[0] * att.q[2];
			q0q3 = att.q[0] * att.q[3];
			q1q1 = att.q[1] * att.q[1];
			q1q2 = att.q[1] * att.q[2];
			q1q3 = att.q[1] * att.q[3];
			q2q2 = att.q[2] * att.q[2];
			q2q3 = att.q[2] * att.q[3];
			q3q3 = att.q[3] * att.q[3]; 
			
			/* 由电子罗盘测得的值计算出电子罗盘在n系中XOY平面上的理论参考值by,bz */
			hx = 2.0f * (mx * (0.5f - q2q2 - q3q3) + my * (q1q2 - q0q3) + mz * (q1q3 + q0q2));
			hy = 2.0f * (mx * (q1q2 + q0q3) + my * (0.5f - q1q1 - q3q3) + mz * (q2q3 - q0q1));
			arm_sqrt_f32(hx * hx + hy * hy, &by);
			bz = 2.0f * (mx * (q1q3 - q0q2) + my * (q2q3 + q0q1) + mz * (0.5f - q1q1 - q2q2));
			
			/* 导航坐标系中的重力输出[001]旋转至载体坐标系中vxyz */
			/* 就是方向余弦旋转矩阵的第三列,注意是导航坐标系(n系)到载体坐标系(b系)的,不要弄反了.如果书上是b系到n系,转置即可 */
			halfvx = att.q[1] * att.q[3] - att.q[0] * att.q[2];
			halfvy = att.q[0] * att.q[1] + att.q[2] * att.q[3];
			halfvz = att.q[0] * att.q[0] - 0.5f + att.q[3] * att.q[3];
			
			/* 将b系中的理论参考值通过旋转矩阵转到b系中准备和当前电子罗盘输出做向量积 */
			halfwx = by * (q1q2 + q0q3) + bz * (q1q3 - q0q2);
			halfwy = by * (0.5f - q1q1 - q3q3) + bz * (q0q1 + q2q3);
			halfwz = by * (q2q3 - q0q1) + bz * (0.5f - q1q1 - q2q2);
			
			/* 将加速度计的向量积与电子罗盘的向量积综合求误差 */
			/* 计算公式由矩阵运算推导而来 公式参见http://en.wikipedia.org/wiki/Cross_product 中的Mnemonic部分 */
			halfex = (ay * halfvz - az * halfvy) + (my * halfwz - mz * halfwy);
			halfey = (az * halfvx - ax * halfvz) + (mz * halfwx - mx * halfwz);
			halfez = (ax * halfvy - ay * halfvx) + (mx * halfwy - my * halfwx);
			
			/* PI比例积分控制器消除误差 */
			if(twoKi > 0.0f) 
			{
				integralFBx += twoKi * halfex * CNTLCYCLE;		// Ki积分
				integralFBy += twoKi * halfey * CNTLCYCLE;
				integralFBz += twoKi * halfez * CNTLCYCLE;
				gx += integralFBx;		// 将积分误差反馈到陀螺仪上,修正陀螺仪的值
				gy += integralFBy;
				gz += integralFBz;
			}
			else	// 不进行积分运算,只进行比例调节
			{
				integralFBx = 0.0f;
				integralFBy = 0.0f;
				integralFBz = 0.0f;
			}
			
			/* 直接应用比例调节,修正陀螺仪的值 */
			gx += twoKp * halfex;
			gy += twoKp * halfey;
			gz += twoKp * halfez;
		}
		
		/*
			* 以下为四元数微分方程.将陀螺仪和四元数结合起来,是姿态更新的核心算子
			* 计算方法由矩阵运算推导而来
			* .	1      
			* q	= - * q x Omega    式中左边是四元数的导数,右边的x是四元数乘法,Omega是陀螺仪的值(即角速度)
			*	2
			*  .
			* [q0] [0  -wx	-wy	-wz] [q0]
			*  .				
			* [q1] [wx   0	 wz	-wy] [q1]
			*  .  =  				* 
			* [q2] [wy -wz	 0	 wx] [q2]
			*   . 			
			* [q3] [wz	wy	-wx  0 ] [q3]
		*/
		gx *= (0.5f * CNTLCYCLE);
		gy *= (0.5f * CNTLCYCLE);
		gz *= (0.5f * CNTLCYCLE);
		qa = att.q[0];
		qb = att.q[1];
		qc = att.q[2];
		/* 二阶毕卡求解微分方程 */
		delta = (CNTLCYCLE * gx) * (CNTLCYCLE * gx) + (CNTLCYCLE * gy) * (CNTLCYCLE * gy) + (CNTLCYCLE * gz) * (CNTLCYCLE * gz);
		att.q[0] = (1.0f - delta / 8.0f) * att.q[0] + (-qb * gx - qc * gy - att.q[3] * gz);
		att.q[1] = (1.0f - delta / 8.0f) * att.q[1] + ( qa * gx + qc * gz - att.q[3] * gy);
		att.q[2] = (1.0f - delta / 8.0f) * att.q[2] + ( qa * gy - qb * gz + att.q[3] * gx);
		att.q[3] = (1.0f - delta / 8.0f) * att.q[3] + ( qa * gz + qb * gy -   qc * gx);
		
		/* 单位化四元数 */
		arm_sqrt_f32(att.q[0] * att.q[0] + att.q[1] * att.q[1] + att.q[2] * att.q[2] + att.q[3] * att.q[3], &recipNorm);
		att.q[0] /= recipNorm;
		att.q[1] /= recipNorm;
		att.q[2] /= recipNorm;
		att.q[3] /= recipNorm;
		
		/* 四元数到欧拉角转换,转换顺序为Z-Y-X,参见<Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors>.pdf一文,P24 */
		att.angle[PITCH] = atan2(2.0f * att.q[2] * att.q[3] + 2.0f * att.q[0] * att.q[1], -2.0f * att.q[1] * att.q[1] - 2.0f * att.q[2]* att.q[2] + 1.0f) * RAD2DEG;	// Pitch
		att.angle[ROLL] = asin(-2.0f * att.q[1] * att.q[3] + 2.0f * att.q[0]* att.q[2]) * RAD2DEG;																		// Roll
		att.angle[YAW] = atan2(2.0f * att.q[1] * att.q[2] + 2.0f * att.q[0] * att.q[3], -2.0f * att.q[3] * att.q[3] - 2.0f * att.q[2] * att.q[2] + 1.0f) * RAD2DEG;		// Yaw
		
		OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

#elif defined(GRADIENT_DESCENT)
/*******************************************
函数名:	void AHRSUpdate_GraDes(void *p_arg)
说明:	陀螺仪+加速度计梯度下降姿态融合算法
入口:	void *p_arg MPU6050输出
出口:	无
备注:	运行速度 500Hz
		http://blog.csdn.net/nemol1990
********************************************/
void AHRSUpdate_GraDes(void *p_arg)
{
	float ax, ay, az, gx, gy, gz;		// 6轴传感器输入
	float recipNorm;					// 平方根
	float s0, s1, s2, s3;				// 梯度下降算子求出来的姿态
	float qDot1, qDot2, qDot3, qDot4;	// 四元数微分方程求得的姿态
	float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2, q0q0, q1q1, q2q2, q3q3;
	float delta;						// 二阶毕卡法求解微分方程
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 获取MPU6050的6轴数据 */
		ax = ((IMU_Def *)p_arg)->accelFilter[X];
		ay = ((IMU_Def *)p_arg)->accelFilter[Y];
		az = ((IMU_Def *)p_arg)->accelFilter[Z];
		gx = ((IMU_Def *)p_arg)->gyroFilter[X];
		gy = ((IMU_Def *)p_arg)->gyroFilter[Y];
		gz = ((IMU_Def *)p_arg)->gyroFilter[Z];
		
		/* 转换为弧度制 */
		gx = gx * DEG2RAD;
		gy = gy * DEG2RAD;
		gz = gz * DEG2RAD;
		
		/* 四元数微分方程计算本次待矫正四元数 */
		qDot1 = 0.5f * (-att.q[1] * gx - att.q[2] * gy - att.q[3] * gz);
		qDot2 = 0.5f * (att.q[0] * gx + att.q[2] * gz - att.q[3] * gy);
		qDot3 = 0.5f * (att.q[0] * gy - att.q[1] * gz + att.q[3] * gx);
		qDot4 = 0.5f * (att.q[0] * gz + att.q[1] * gy - att.q[2] * gx);

		/* 加速度计输出有效时,利用加速度计补偿陀螺仪 */
		if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
		{
			/* 单位化加速度计 */
			arm_sqrt_f32(ax * ax + ay * ay + az * az, &recipNorm);
			ax /= recipNorm;
			ay /= recipNorm;
			az /= recipNorm;
			
			/* 避免重复运算 */
			_2q0 = 2.0f * att.q[0];
			_2q1 = 2.0f * att.q[1];
			_2q2 = 2.0f * att.q[2];
			_2q3 = 2.0f * att.q[3];
			_4q0 = 4.0f * att.q[0];
			_4q1 = 4.0f * att.q[1];
			_4q2 = 4.0f * att.q[2];
			_8q1 = 8.0f * att.q[1];
			_8q2 = 8.0f * att.q[2];
			q0q0 = att.q[0] * att.q[0];
			q1q1 = att.q[1] * att.q[1];
			q2q2 = att.q[2] * att.q[2];
			q3q3 = att.q[3] * att.q[3];
			
			/* 梯度下降算法,计算误差函数的梯度 */
			s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
			s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * att.q[1] - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
			s2 = 4.0f * q0q0 * att.q[2] + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
			s3 = 4.0f * q1q1 * att.q[3] - _2q1 * ax + 4.0f * q2q2 * att.q[3] - _2q2 * ay;
			
			/* 梯度归一化 */
			arm_sqrt_f32(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3, &recipNorm);
			s0 /= recipNorm;
			s1 /= recipNorm;
			s2 /= recipNorm;
			s3 /= recipNorm;
			
			/* 补偿由四元数微分方程引入的姿态误差 */
			qDot1 -= BETADEF * s0;
			qDot2 -= BETADEF * s1;
			qDot3 -= BETADEF * s2;
			qDot4 -= BETADEF * s3;
		}
		
		/* 将四元数姿态导数积分,得到当前四元数姿态 */
		/* 二阶毕卡求解微分方程 */
		delta = (CNTLCYCLE * gx) * (CNTLCYCLE * gx) + (CNTLCYCLE * gy) * (CNTLCYCLE * gy) + (CNTLCYCLE * gz) * (CNTLCYCLE * gz);
		att.q[0] = (1.0f - delta / 8.0f) * att.q[0] + qDot1 * CNTLCYCLE;
		att.q[1] = (1.0f - delta / 8.0f) * att.q[1] + qDot2 * CNTLCYCLE;
		att.q[2] = (1.0f - delta / 8.0f) * att.q[2] + qDot3 * CNTLCYCLE;
		att.q[3] = (1.0f - delta / 8.0f) * att.q[3] + qDot4 * CNTLCYCLE;

		/* 单位化四元数 */
		arm_sqrt_f32(att.q[0] * att.q[0] + att.q[1] * att.q[1] + att.q[2] * att.q[2] + att.q[3] * att.q[3], &recipNorm);
		att.q[0] /= recipNorm;
		att.q[1] /= recipNorm;
		att.q[2] /= recipNorm;
		att.q[3] /= recipNorm;
		
		/* 四元数到欧拉角转换,转换顺序为Z-Y-X,参见<Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors>.pdf一文,P24 */
		att.angle[PITCH] = atan2(2.0f * att.q[2] * att.q[3] + 2.0f * att.q[0] * att.q[1], -2.0f * att.q[1] * att.q[1] - 2.0f * att.q[2]* att.q[2] + 1.0f) * RAD2DEG;	// Pitch
		att.angle[ROLL] = asin(-2.0f * att.q[1] * att.q[3] + 2.0f * att.q[0]* att.q[2]) * RAD2DEG;																		// Roll
		att.angle[YAW] = atan2(2.0f * att.q[1] * att.q[2] + 2.0f * att.q[0] * att.q[3], -2.0f * att.q[3] * att.q[3] - 2.0f * att.q[2] * att.q[2] + 1.0f) * RAD2DEG;		// Yaw
		
		OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

/***************************************************
函数名:	void AHRSUpdate_GraDes_All(void *p_arg)
说明:	陀螺仪+加速度计+地磁计梯度下降全姿态融合算法
入口:	void *p_arg MPU6050输出
出口:	无
备注:	运行速度 500Hz
		http://blog.csdn.net/nemol1990
****************************************************/
void AHRSUpdate_GraDes_All(void *p_arg)
{
	float ax, ay, az, gx, gy, gz, mx, my ,mz;	// 9轴传感器输入
	float recipNorm;							// 平方根
	float s0, s1, s2, s3;						// 梯度下降算子求出来的姿态
	float qDot1, qDot2, qDot3, qDot4;			// 四元数微分方程求得的姿态		
	float hx, hy;								// 电子罗盘转换到地理坐标系后的x分量和y分量
	float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2, q0q0, q1q1, q2q2, q3q3;
	float delta;								// 二阶毕卡法求解微分方程
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 获取MPU6050,HMC5883的9轴数据 */
		ax = ((IMU_Def *)p_arg)->accelFilter[X];
		ay = ((IMU_Def *)p_arg)->accelFilter[Y];
		az = ((IMU_Def *)p_arg)->accelFilter[Z];
		gx = ((IMU_Def *)p_arg)->gyroFilter[X];
		gy = ((IMU_Def *)p_arg)->gyroFilter[Y];
		gz = ((IMU_Def *)p_arg)->gyroFilter[Z];
		mx = mag.magFilter[X];
		my = mag.magFilter[Y];
		mz = mag.magFilter[Z];
		
		/* 转换为弧度制 */
		gx = gx * DEG2RAD;
		gy = gy * DEG2RAD;
		gz = gz * DEG2RAD;
		
		/* 四元数微分方程计算本次待矫正四元数 */
		qDot1 = 0.5f * (-att.q[1] * gx - att.q[2] * gy - att.q[3] * gz);
		qDot2 = 0.5f * (att.q[0] * gx + att.q[2] * gz - att.q[3] * gy);
		qDot3 = 0.5f * (att.q[0] * gy - att.q[1] * gz + att.q[3] * gx);
		qDot4 = 0.5f * (att.q[0] * gz + att.q[1] * gy - att.q[2] * gx);
		
		/* 只有当电子罗盘有效输出时才进行地磁计的融合,否则只用加速度计融合 */
		if((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f))
		{
			/* 加速度计输出有效时,利用加速度计补偿陀螺仪 */
			if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
			{
				/* 单位化加速度计 */
				arm_sqrt_f32(ax * ax + ay * ay + az * az, &recipNorm);
				ax /= recipNorm;
				ay /= recipNorm;
				az /= recipNorm;
				
				/* 避免重复运算 */
				_2q0 = 2.0f * att.q[0];
				_2q1 = 2.0f * att.q[1];
				_2q2 = 2.0f * att.q[2];
				_2q3 = 2.0f * att.q[3];
				_4q0 = 4.0f * att.q[0];
				_4q1 = 4.0f * att.q[1];
				_4q2 = 4.0f * att.q[2];
				_8q1 = 8.0f * att.q[1];
				_8q2 = 8.0f * att.q[2];
				q0q0 = att.q[0] * att.q[0];
				q1q1 = att.q[1] * att.q[1];
				q2q2 = att.q[2] * att.q[2];
				q3q3 = att.q[3] * att.q[3];
				
				/* 梯度下降算法,计算误差函数的梯度 */
				s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
				s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * att.q[1] - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
				s2 = 4.0f * q0q0 * att.q[2] + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
				s3 = 4.0f * q1q1 * att.q[3] - _2q1 * ax + 4.0f * q2q2 * att.q[3] - _2q2 * ay;
				
				/* 梯度归一化 */
				arm_sqrt_f32(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3, &recipNorm);
				s0 /= recipNorm;
				s1 /= recipNorm;
				s2 /= recipNorm;
				s3 /= recipNorm;

				/* 补偿由四元数微分方程引入的姿态误差 */
				qDot1 -= BETADEF * s0;
				qDot2 -= BETADEF * s1;
				qDot3 -= BETADEF * s2;
				qDot4 -= BETADEF * s3;
			}
			
			/* 将四元数姿态导数积分,得到当前四元数姿态 */
			/* 二阶毕卡求解微分方程 */
			delta = (CNTLCYCLE * gx) * (CNTLCYCLE * gx) + (CNTLCYCLE * gy) * (CNTLCYCLE * gy) + (CNTLCYCLE * gz) * (CNTLCYCLE * gz);
			att.q[0] = (1.0f - delta / 8.0f) * att.q[0] + qDot1 * CNTLCYCLE;
			att.q[1] = (1.0f - delta / 8.0f) * att.q[1] + qDot2 * CNTLCYCLE;
			att.q[2] = (1.0f - delta / 8.0f) * att.q[2] + qDot3 * CNTLCYCLE;
			att.q[3] = (1.0f - delta / 8.0f) * att.q[3] + qDot4 * CNTLCYCLE;

			/* 单位化四元数 */
			arm_sqrt_f32(att.q[0] * att.q[0] + att.q[1] * att.q[1] + att.q[2] * att.q[2] + att.q[3] * att.q[3], &recipNorm);
			att.q[0] /= recipNorm;
			att.q[1] /= recipNorm;
			att.q[2] /= recipNorm;
			att.q[3] /= recipNorm;
			
			/* 四元数到欧拉角转换,转换顺序为Z-Y-X,参见<Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors>.pdf一文,P24 */
			att.angle[PITCH] = atan2(2.0f * att.q[2] * att.q[3] + 2.0f * att.q[0] * att.q[1], -2.0f * att.q[1] * att.q[1] - 2.0f * att.q[2]* att.q[2] + 1.0f) * RAD2DEG;	// Pitch
			att.angle[ROLL] = asin(-2.0f * att.q[1] * att.q[3] + 2.0f * att.q[0]* att.q[2]) * RAD2DEG;																		// Roll
			att.angle[YAW] = atan2(2.0f * att.q[1] * att.q[2] + 2.0f * att.q[0] * att.q[3], -2.0f * att.q[3] * att.q[3] - 2.0f * att.q[2] * att.q[2] + 1.0f) * RAD2DEG;		// Yaw
			
			OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
		}
		
		/* 加速度计输出有效时,利用加速度计补偿陀螺仪 */
		if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
		{
			/* 单位化加速度计 */
			arm_sqrt_f32(ax * ax + ay * ay + az * az, &recipNorm);
			ax /= recipNorm;
			ay /= recipNorm;
			az /= recipNorm; 
			
			/* 单位化电子罗盘 */
			arm_sqrt_f32(mx * mx + my * my + mz * mz, &recipNorm);
			mx /= recipNorm;
			my /= recipNorm;
			mz /= recipNorm;
			
			/* 避免重复运算 */
			_2q0 = 2.0f * att.q[0];
			_2q1 = 2.0f * att.q[1];
			_2q2 = 2.0f * att.q[2];
			_2q3 = 2.0f * att.q[3];
			_4q0 = 4.0f * att.q[0];
			_4q1 = 4.0f * att.q[1];
			_4q2 = 4.0f * att.q[2];
			_8q1 = 8.0f * att.q[1];
			_8q2 = 8.0f * att.q[2];
			q0q0 = att.q[0] * att.q[0];
			q1q1 = att.q[1] * att.q[1];
			q2q2 = att.q[2] * att.q[2];
			q3q3 = att.q[3] * att.q[3];
			
			/* 梯度下降算法,计算误差函数的梯度 */
			s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
			s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * att.q[1] - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
			s2 = 4.0f * q0q0 * att.q[2] + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
			s3 = 4.0f * q1q1 * att.q[3] - _2q1 * ax + 4.0f * q2q2 * att.q[3] - _2q2 * ay;
			
			/* 梯度归一化 */
			arm_sqrt_f32(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3, &recipNorm);
			s0 /= recipNorm;
			s1 /= recipNorm;
			s2 /= recipNorm;
			s3 /= recipNorm;

			/* 补偿由四元数微分方程引入的姿态误差 */
			qDot1 -= BETADEF * s0;
			qDot2 -= BETADEF * s1;
			qDot3 -= BETADEF * s2;
			qDot4 -= BETADEF * s3;
		}
		
		/* 将四元数姿态导数积分,得到当前四元数姿态 */
		/* 二阶毕卡求解微分方程 */
		delta = (CNTLCYCLE * gx) * (CNTLCYCLE * gx) + (CNTLCYCLE * gy) * (CNTLCYCLE * gy) + (CNTLCYCLE * gz) * (CNTLCYCLE * gz);
		att.q[0] = (1.0f - delta / 8.0f) * att.q[0] + qDot1 * CNTLCYCLE;
		att.q[1] = (1.0f - delta / 8.0f) * att.q[1] + qDot2 * CNTLCYCLE;
		att.q[2] = (1.0f - delta / 8.0f) * att.q[2] + qDot3 * CNTLCYCLE;
		att.q[3] = (1.0f - delta / 8.0f) * att.q[3] + qDot4 * CNTLCYCLE;

		/* 单位化四元数 */
		arm_sqrt_f32(att.q[0] * att.q[0] + att.q[1] * att.q[1] + att.q[2] * att.q[2] + att.q[3] * att.q[3], &recipNorm);
		att.q[0] /= recipNorm;
		att.q[1] /= recipNorm;
		att.q[2] /= recipNorm;
		att.q[3] /= recipNorm;
		
		/* 四元数到欧拉角转换,外在转换顺序为X-Y-Z(内在旋转顺序为Z-Y-X),参见<Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors>.pdf一文,P24 */
		att.angle[PITCH] = atan2(2.0f * att.q[2] * att.q[3] + 2.0f * att.q[0] * att.q[1], -2.0f * att.q[1] * att.q[1] - 2.0f * att.q[2]* att.q[2] + 1.0f) * RAD2DEG;	// Pitch
		att.angle[ROLL] = asin(-2.0f * att.q[1] * att.q[3] + 2.0f * att.q[0]* att.q[2]) * RAD2DEG;																		// Roll
//		att.angle[YAW] = atan2(2.0f * att.q[1] * att.q[2] + 2.0f * att.q[0] * att.q[3], -2.0f * att.q[3] * att.q[3] - 2.0f * att.q[2] * att.q[2] + 1.0f) * RAD2DEG;		// Yaw

		/* Yaw单独计算 */
		/*
			* 通过旋转地磁计向量到地理坐标系的XOY平面得到hx和hy,利用他们的夹角计算偏航
			* 转换公式由旋转矩阵得来,注意角度的符号
			* 前面的四元数转欧拉角的顺序为X-Y-Z,所以这里转回去必定是Y-X,才能得到正确的yaw
		*/
		hx = mx * arm_cos_f32(-att.angle[ROLL] * DEG2RAD) - mz * arm_sin_f32(-att.angle[ROLL] * DEG2RAD);
		hy = mx * arm_sin_f32(-att.angle[PITCH] * DEG2RAD) * arm_sin_f32(-att.angle[ROLL] * DEG2RAD) + my * arm_cos_f32(-att.angle[PITCH] * DEG2RAD) + mz * arm_sin_f32(-att.angle[PITCH] * DEG2RAD) * arm_cos_f32(-att.angle[ROLL] * DEG2RAD);
		att.angle[YAW] = atan2(hx, hy) * RAD2DEG;
		
		OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

#elif defined(KALMAN_FILTER)
/*************************************
函数名:	void Init_Kalman_Filter(void)
说明:	卡尔曼滤波参数初始化
入口:	无
出口:	无
备注:	无
*************************************/
void Init_Kalman_Filter(void)
{
	arm_mat_init_f32(&Kalman_q, DIM, 1, Init_Kalman_q);				// 四元数状态变量初始化
	arm_mat_init_f32(&Kalman_q_pre, DIM, 1, Init_Kalman_q_pre);		// 上次四元数状态变量初始化
	arm_mat_init_f32(&z_q, DIM, 1, Init_z_q);						// 观测四元数初始化
	arm_mat_init_f32(&z_q_pre, DIM, 1, Init_z_q_pre);				// 上次观测四元数初始化
	arm_mat_init_f32(&F, DIM, DIM, Init_F);							// 转移矩阵初始化
	arm_mat_init_f32(&P, DIM, DIM, Init_P);							// 估计协方差初始化
	arm_mat_init_f32(&S, DIM, DIM, Init_S);							// 测量余量方差初始化
	arm_mat_init_f32(&K, DIM, DIM, Init_K);							// Kalman增益初始化
	arm_mat_init_f32(&y, DIM, 1, Init_y);							// 测量余量初始化
	arm_mat_init_f32(&Unit_Mat, DIM, DIM, Init_Unit_Mat);			// 单位矩阵初始化
	arm_mat_init_f32(&Q, DIM, DIM, Init_Q);							// 过程噪声矩阵初始化
	arm_mat_init_f32(&R, DIM, DIM, Init_R);							// 观测噪声矩阵初始化
	
	arm_mat_init_f32(&temp_MatA, DIM, DIM, Init_temp_MatA);			// 中间矩阵初始化
	arm_mat_init_f32(&temp_MatB, DIM, DIM, Init_temp_MatB);
	arm_mat_init_f32(&temp_MatC, DIM, 1, Init_temp_MatC);
}

/********************************************************************************************************************
函数名:	void Kalman_Filter(void *p_arg)
说明:	卡尔曼滤波器
入口:	void *p_arg MPU6050输出
出口:	无
备注:	运行速度 500Hz
		状态变量:四元数
		过程方程:四元数微分方程的矩阵形式
		观测变量:由梯度下降法求得的观测四元数
				 设计了自适应梯度补偿系数,增强了滤波器的静态和动态性能
		观测方程:单位矩阵H
		过程噪声:Wq = -(Ts/2)*delta(k)*vg
				其中,Xq=deltax --> 公式左边的X是还有x变量的矩阵,公式右边x是含有x变量的矩阵,delta就是含有四元数的矩阵.
				该公式将四元数列矩阵与其他变量的乘积拆分开
				vg为陀螺仪测量噪声,满足E(vg)=0,E(vg*vgT)=Sigma_v^2*I
				Qk=(Ts/2)^2*delta(k)*Sigma_v^2*I*delta(k)T
		观测噪声:Rk为梯度下降法的观测噪声,调整此系数用以改善滤波器性能

		电子罗盘不由卡尔曼滤波器给出,直接计算偏航角Yaw
*********************************************************************************************************************/
void Kalman_Filter(void *p_arg)
{
	float ax, ay, az, gx, gy, gz, mx, my ,mz;	// 9轴传感器输入
	float recipNorm;							// 平方根
	float hx, hy;								// 电子罗盘转换到地理坐标系后的x分量和y分量
	float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2, q0q0, q1q1, q2q2, q3q3;
	float omega;								// 合角速度
	float delta;								// 二阶毕卡法求解微分方程
	float ext_Acc;								// 外部线性加速度
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 获取MPU6050,HMC5883的9轴数据 */
		ax = ((IMU_Def *)p_arg)->accelFilter[X];
		ay = ((IMU_Def *)p_arg)->accelFilter[Y];
		az = ((IMU_Def *)p_arg)->accelFilter[Z];
		gx = ((IMU_Def *)p_arg)->gyroFilter[X];
		gy = ((IMU_Def *)p_arg)->gyroFilter[Y];
		gz = ((IMU_Def *)p_arg)->gyroFilter[Z];
		mx = mag.magFilter[X];
		my = mag.magFilter[Y];
		mz = mag.magFilter[Z];
		
		/* 防止加速度计输出0,造成数据溢出 */
		if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) 
		{
			/* 单位化加速度计 */
			arm_sqrt_f32(ax * ax + ay * ay + az * az, &recipNorm);
			ax /= recipNorm;
			ay /= recipNorm;
			az /= recipNorm;
			
			/* 转换为弧度制 */
			gx = gx * DEG2RAD;
			gy = gy * DEG2RAD;
			gz = gz * DEG2RAD;
			
			/* 二阶毕卡法求解微分方程 */
			delta = (CNTLCYCLE * gx) * (CNTLCYCLE * gx) + (CNTLCYCLE * gy) * (CNTLCYCLE * gy) + (CNTLCYCLE * gz) * (CNTLCYCLE * gz);
			
			/* 自适应梯度步长 */
			arm_sqrt_f32(gx * gx + gy * gy + gz * gz, &recipNorm);
			omega = recipNorm;		// 合角速度=三轴角速度的2范数
			
			/* 为计算转移矩阵F,将陀螺仪数据乘以控制周期的一半 */
			gx = gx * CNTLCYCLE / 2.0f;
			gy = gy * CNTLCYCLE / 2.0f;
			gz = gz * CNTLCYCLE / 2.0f;
			
			/* 更新转移矩阵F */
			F.pData[0]  =   0.0f;	F.pData[1]  =	 -gx;	F.pData[2]  =	 -gy;	F.pData[3]  =    -gz;
			F.pData[4]  =	  gx;	F.pData[5]  =	0.0f;	F.pData[6]  =	  gz;	F.pData[7]  =	 -gy;
			F.pData[8]  =	  gy;	F.pData[9]  =    -gz;	F.pData[10] =   0.0f;	F.pData[11] =	  gx;
			F.pData[12] =	  gz;	F.pData[13] =	  gy;	F.pData[14] =    -gx;	F.pData[15] =	0.0f;
			
			/* 时间更新 */
			arm_mat_mult_f32(&F, &Kalman_q_pre, &Kalman_q);		// 先验状态估计,公式(1)
			
			/* 先验协方差估计 */
			arm_mat_mult_f32(&F, &P, &temp_MatA);				// temp_MatA=F*P
			arm_mat_trans_f32(&F, &temp_MatB);					// temp_MatB=FT转置
			arm_mat_mult_f32(&temp_MatA, &temp_MatB, &P);		// P=temp_MatA*temp_MatB=F*P*FT
			arm_mat_add_f32(&P, &Q, &P);						// P=F*P*FT+Q,公式(2)

			/* 梯度下降求解观测四元数 */
			/* 避免重复运算 */
			_2q0 = 2.0f * z_q_pre.pData[0];
			_2q1 = 2.0f * z_q_pre.pData[1];
			_2q2 = 2.0f * z_q_pre.pData[2];
			_2q3 = 2.0f * z_q_pre.pData[3];
			_4q0 = 4.0f * z_q_pre.pData[0];
			_4q1 = 4.0f * z_q_pre.pData[1];
			_4q2 = 4.0f * z_q_pre.pData[2];
			_8q1 = 8.0f * z_q_pre.pData[1];
			_8q2 = 8.0f * z_q_pre.pData[2];
			q0q0 = z_q_pre.pData[0] * z_q_pre.pData[0];
			q1q1 = z_q_pre.pData[1] * z_q_pre.pData[1];
			q2q2 = z_q_pre.pData[2] * z_q_pre.pData[2];
			q3q3 = z_q_pre.pData[3] * z_q_pre.pData[3];
			
			/* 梯度下降算法,计算误差函数的梯度 */
			z_q.pData[0] = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
			z_q.pData[1] = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * z_q_pre.pData[1] - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
			z_q.pData[2] = 4.0f * q0q0 * z_q_pre.pData[2] + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
			z_q.pData[3] = 4.0f * q1q1 * z_q_pre.pData[3] - _2q1 * ax + 4.0f * q2q2 * z_q_pre.pData[3] - _2q2 * ay;
			
			arm_sqrt_f32(z_q.pData[0] * z_q.pData[0] + z_q.pData[1] * z_q.pData[1] + z_q.pData[2] * z_q.pData[2] + z_q.pData[3] * z_q.pData[3], &recipNorm);
			/* 梯度下降法计算本次观测四元数 */
			z_q.pData[0] = z_q_pre.pData[0] - (Beta_base + omega * ADAPTIVE_COFF) * z_q.pData[0] / recipNorm;
			z_q.pData[1] = z_q_pre.pData[1] - (Beta_base + omega * ADAPTIVE_COFF) * z_q.pData[1] / recipNorm;
			z_q.pData[2] = z_q_pre.pData[2] - (Beta_base + omega * ADAPTIVE_COFF) * z_q.pData[2] / recipNorm;
			z_q.pData[3] = z_q_pre.pData[3] - (Beta_base + omega * ADAPTIVE_COFF) * z_q.pData[3] / recipNorm;
			
			/* 本次观测四元数归一化 */
			arm_sqrt_f32(z_q.pData[0] * z_q.pData[0] + z_q.pData[1] * z_q.pData[1] + z_q.pData[2] * z_q.pData[2] + z_q.pData[3] * z_q.pData[3], &recipNorm);
			z_q.pData[0] /= recipNorm;
			z_q.pData[1] /= recipNorm;
			z_q.pData[2] /= recipNorm;
			z_q.pData[3] /= recipNorm;
			
			/* 四元数积分更新(二阶毕卡求解微分方程) */
			/*
				* 这里与标准的EKF算法有不同之处
				* 需要将本次预测的四元数g_Kalman_q经过积分处理并归一化之后才能与梯度下降法求出的观测四元数g_z_q做减法运算(y=z-H*x,公式(7))
				* 否则观测矩阵H就不是4x4单位阵
				* 因为积分之前的预测四元数是四元数增量,而非本次四元数
			*/
			arm_mat_scale_f32(&Kalman_q_pre, (1.0f-delta/8.0f), &temp_MatA);
			arm_mat_add_f32(&Kalman_q, &temp_MatA, &Kalman_q);
			arm_sqrt_f32(Kalman_q.pData[0] * Kalman_q.pData[0] + Kalman_q.pData[1] * Kalman_q.pData[1] + Kalman_q.pData[2] * Kalman_q.pData[2] + Kalman_q.pData[3] * Kalman_q.pData[3], &recipNorm);	
			Kalman_q.pData[0] /= recipNorm;
			Kalman_q.pData[1] /= recipNorm;
			Kalman_q.pData[2] /= recipNorm;
			Kalman_q.pData[3] /= recipNorm;
			
			/* 外部加速度处理 */
			/* 当有外部加速度时,根据外部加速度的大小,调整R的值:当acc增大时,增大R使得滤波器更加相信陀螺仪;acc减小时,减小R使得滤波器更加相信加速度计 */
			arm_sqrt_f32(imu.accelFilter[X] * imu.accelFilter[X] + imu.accelFilter[Y] * imu.accelFilter[Y] + imu.accelFilter[Z] * imu.accelFilter[Z], &ext_Acc);
			ext_Acc = fabs(ext_Acc - ACC_CALIBRATION_COFF) / 1000.0f;	// 加计测得的a - g = ext_Acc
			R_noise = R_NOISE + ext_Acc / R_NOISE_RATE;					// 核心式子: R_noise = R_noise_init_values + k * ext_Acc
			if (R_noise >= R_NOISE_MAX)
				R_noise = R_NOISE_MAX;
			R.pData[0] = R.pData[5] = R.pData[10] = R.pData[15] = R_noise;
			
			/* 测量余量方差S,Kalman滤波增益K,测量余量计算y */
			arm_mat_add_f32(&P, &R, &S);							// S=H*P*HT+R,公式(6)
			arm_mat_inverse_f32(&S, &temp_MatA);					// temp_MatA-1=inv(S),求逆得到S-1
			arm_mat_mult_f32(&P, &temp_MatA, &K);					// K=P*HT*S-1,公式(5)
			arm_mat_sub_f32(&z_q, &Kalman_q, &y);					// y=z-H*x,公式(7)
			
			/* 测量更新 */
			arm_mat_mult_f32(&K, &y, &temp_MatC);					// temp_MatC=K*y
			arm_mat_add_f32(&Kalman_q, &temp_MatC, &Kalman_q);		// x=x+K*y,公式(3)
			arm_mat_sub_f32(&Unit_Mat, &K, &K);						// K=I-K*H,暂存在K中
			arm_mat_mult_f32(&K, &P, &temp_MatA);					// temp_MatA=K*P
			arm_mat_scale_f32(&temp_MatA, 1.0f, &P);				// P=(I-K*H)*P,公式(4)
			
			/* 四元数归一化 */
			arm_sqrt_f32(Kalman_q.pData[0] * Kalman_q.pData[0] + Kalman_q.pData[1] * Kalman_q.pData[1] + Kalman_q.pData[2] * Kalman_q.pData[2] + Kalman_q.pData[3] * Kalman_q.pData[3], &recipNorm);
			Kalman_q.pData[0] /= recipNorm;
			Kalman_q.pData[1] /= recipNorm;
			Kalman_q.pData[2] /= recipNorm;
			Kalman_q.pData[3] /= recipNorm;
			
			/* 数据保存 */
			Kalman_q_pre.pData[0] = Kalman_q.pData[0];
			Kalman_q_pre.pData[1] = Kalman_q.pData[1];
			Kalman_q_pre.pData[2] = Kalman_q.pData[2];
			Kalman_q_pre.pData[3] = Kalman_q.pData[3];
			z_q_pre.pData[0] = z_q.pData[0];
			z_q_pre.pData[1] = z_q.pData[1];
			z_q_pre.pData[2] = z_q.pData[2];
			z_q_pre.pData[3] = z_q.pData[3];
			
			/* 转欧拉角 */
			/* 四元数到欧拉角转换,转换顺序为Z-Y-X,参见<Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors>.pdf一文,P24 */
			att.angle[PITCH] = atan2(2.0f * Kalman_q.pData[2] * Kalman_q.pData[3] + 2.0f * Kalman_q.pData[0] * Kalman_q.pData[1], -2.0f * Kalman_q.pData[1] * Kalman_q.pData[1] - 2.0f * Kalman_q.pData[2]* Kalman_q.pData[2] + 1) * RAD2DEG;		// Pitch
			att.angle[ROLL] = asin(-2.0f * Kalman_q.pData[1] * Kalman_q.pData[3] + 2.0f * Kalman_q.pData[0]* Kalman_q.pData[2]) * RAD2DEG;																													// Roll
			
			/* Yaw单独计算 */
			/*
				* 通过旋转地磁计向量到地理坐标系的XOY平面得到hx和hy,利用他们的夹角计算偏航
				* 转换公式由旋转矩阵得来,注意角度的符号
				* 前面的四元数转欧拉角的顺序为X-Y-Z,所以这里转回去必定是Y-X,才能得到正确的yaw
			*/
#if defined(NO_MATH_TABLE)
			hx = mx * cos(-att.angle[ROLL] * DEG2RAD) - mz * sin(-att.angle[ROLL] * DEG2RAD);
			hy = mx * sin(-att.angle[PITCH] * DEG2RAD) * sin(-att.angle[ROLL] * DEG2RAD) + my * cos(-att.angle[PITCH] * DEG2RAD) + mz * sin(-att.angle[PITCH] * DEG2RAD) * cos(-att.angle[ROLL] * DEG2RAD);
			att.angle[YAW] = atan2(hx, hy) * RAD2DEG;
#else
			hx = mx * arm_cos_f32(-att.angle[ROLL] * DEG2RAD) - mz * arm_sin_f32(-att.angle[ROLL] * DEG2RAD);
			hy = mx * arm_sin_f32(-att.angle[PITCH] * DEG2RAD) * arm_sin_f32(-att.angle[ROLL] * DEG2RAD) + my * arm_cos_f32(-att.angle[PITCH] * DEG2RAD) + mz * arm_sin_f32(-att.angle[PITCH] * DEG2RAD) * arm_cos_f32(-att.angle[ROLL] * DEG2RAD);
			att.angle[YAW] = atan2(hx, hy) * RAD2DEG;
#endif
			OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
		}
		else
			OSTimeDlyHMSM(0, 0, 0, AHRS_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}
#endif
