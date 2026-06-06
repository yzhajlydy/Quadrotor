#include "includes.h"

//-----Butterworth 2-order-----//
static struct _ButterWorth2d_Coff_Tag Butter2dCoff[BUTTER2DITEMS] = 
{
	/* 3轴加速度计 */
	/* Accelerometor (PosEstimate) */
	/* Sample Rate: 200Hz */
	/* Order: 2 */
	/* Cutoff Frequency: 30Hz */
	{0.1311f, 0.2622f, 0.1311f,
	1.0f, -0.7478f, 0.2722f},

	/* 气压计高度 */
	/* BaroAlt (MS5611) */
	/* Sample Rate: 50Hz */
	/* Order: 2 */
	/* Cutoff Frequency: 2Hz */
	{0.0134f, 0.0267f, 0.0134f,
	1.0f, -1.6475f, 0.7009f}
};

//-----Butterworth 1-order-----//
static struct _ButterWorth1d_Coff_Tag Butter1dCoff[BUTTER1DITEMS] = 
{
	/* 3轴陀螺仪 */
	/* Gyroscope (PosEstimate) */
	/* Sample Rate: 200Hz */
	/* Order: 1 */
	/* Cutoff Frequency: 40Hz */
	{0.4208f, 0.4208f,
	1.0f, -0.1584f},

	/* 速度误差 */
	/* Vel Error (PosControl) */
	/* Sample Rate: 200Hz */
	/* Order: 1 */
	/* Cutoff Frequency: 2Hz */
	{0.0305f, 0.0305f,
	1.0f, -0.9391f},

	/* 加速度误差 */
	/* Acc Error (PosControl) */
	/* Sample Rate: 200Hz */
	/* Order: 1 */
	/* Cutoff Frequency: 2Hz */
	{0.0305f, 0.0305f,
	1.0f, -0.9391f},
	
	/* 陀螺仪D项 */
	/* Gyroscope (AttControl) */
	/* Sample Rate: 200Hz */
	/* Order: 1 */
	/* Cutoff Frequency: 20Hz */
	{0.2452f, 0.2452f,
	1.0f, -0.5095f}
};

//-----Butterworth变量-----//
static struct _ButterWorth2d_Acc_Tag accButter[3] = 
{
	/* input[3] output[3] */
	{0, 0, 0, 0, 0, 0},		// X-axis
	{0, 0, 0, 0, 0, 0},		// Y-axis
	{0, 0, 0, 0, 0, 0},		// Z-axis
};
static struct _ButterWorth1d_Gyro_Tag gyroButter[3] = 
{
	/* input[2] output[2] */
	{0, 0, 0, 0},		// X-axis
	{0, 0, 0, 0},		// Y-axis
	{0, 0, 0, 0},		// Z-axis
};

/**************************************************************
函数名:	void IMU_Filter(void)
说明:	IMU滤波
入口:	无
出口:	无
备注:	加速度计:2-order Low-pass Butterworth+零偏校正
		陀螺仪:1-order Low-pass BButterworth+零偏校正+系数转化
**************************************************************/
void IMU_Filter(void)
{
	uint8_t axis;

	/* 加速度计Butterworth滤波 */
	/* 获取最新x(n) */
	for (axis = 0; axis < 3; axis++)
		accButter[axis].input[2] = imu.accelRaw[axis];
	
	/* Butterworth滤波 */
	for (axis = 0; axis < 3; axis++)
	{
		accButter[axis].output[2] = Butter2dCoff[BUTTERACC].b[0] * accButter[axis].input[2] + Butter2dCoff[BUTTERACC].b[1] * accButter[axis].input[1]
		+ Butter2dCoff[BUTTERACC].b[2] * accButter[axis].input[0] - Butter2dCoff[BUTTERACC].a[1] * accButter[axis].output[1] - Butter2dCoff[BUTTERACC].a[2] * accButter[axis].output[0];
		imu.accelFilter[axis] = accButter[axis].output[2];
	}
	
	for (axis = 0; axis < 3; axis++)
	{
		/* x(n) 序列保存 */
		accButter[axis].input[0] = accButter[axis].input[1];
		accButter[axis].input[1] = accButter[axis].input[2];
		/* y(n) 序列保存 */
		accButter[axis].output[0] = accButter[axis].output[1];
		accButter[axis].output[1] = accButter[axis].output[2];
	}

	/* 加速度计零偏校正 */
	/* 注释部分：校正只有在飞机处于绝对水平时才需要校正 */
	/* 这里采用离线加速度计校正,数据由离线6位置矫正法得来 */
//	for (axis = 0; axis < 3; axis++)
//		imu.accelFilter[axis] -= imuOffset.accOffset[axis];
	imu.accelFilter[X] -= XOFFSETA;
	imu.accelFilter[Y] -= YOFFSETA;
	imu.accelFilter[Z] -= ZOFFSETA;
	
	/* 陀螺仪Butterworth滤波 */
	/* 获取最新x(n) */
	for (axis = 0; axis < 3; axis++)
		gyroButter[axis].input[1] = imu.gyroRaw[axis];
	
	/* Butterworth滤波 */
	for (axis = 0; axis < 3; axis++)
	{
		gyroButter[axis].output[1] = Butter1dCoff[BUTTERGYRO].b[0] * gyroButter[axis].input[1] + Butter1dCoff[BUTTERGYRO].b[1] * gyroButter[axis].input[0] - Butter1dCoff[BUTTERGYRO].a[1] * gyroButter[axis].output[0];
		imu.gyroFilter[axis] = gyroButter[axis].output[1];
	}
	
	for (axis = 0; axis < 3; axis++)
	{
		/* x(n) 序列保存 */
		gyroButter[axis].input[0] = gyroButter[axis].input[1];
		/* y(n) 序列保存 */
		gyroButter[axis].output[0] = gyroButter[axis].output[1];
	}
	
	/* 陀螺仪零偏校正 */
	for (axis = 0; axis < 3; axis++)
		imu.gyroFilter[axis] -= imuOffset.gyroOffset[axis];
	
	/* 这里可以手动标定,即让飞机水平旋转90度,找到一个参数使得Yaw刚好也是90度 */
	/* 该参数也可以直接查看MPU6050的数据手册中给定的量程增益 */
	for (axis = 0; axis < 3; axis++)
		imu.gyroFilter[axis] *= GYRO_CALIBRATION_COFF;
}

/******************************
函数名:	void MAG_Filter(void)
说明:	电子罗盘滤波
入口:	无
出口:	无
备注:	窗口平均滑动滤波
*******************************/
void MAG_Filter(void)
{
	int32_t resultmx = 0;
	static int32_t resulttmpmx[FILTER_DELAY_MAG] = {0};
	static uint8_t bufferCountermx = 0;
	static int32_t totalmx = 0;
	
	int32_t resultmy = 0;
	static int32_t resulttmpmy[FILTER_DELAY_MAG] = {0};
	static uint8_t bufferCountermy = 0;
	static int32_t totalmy = 0;
	
	int32_t resultmz = 0;
	static int32_t resulttmpmz[FILTER_DELAY_MAG] = {0};
	static uint8_t bufferCountermz = 0;
	static int32_t totalmz = 0;
	
	/* 电子罗盘滑动滤波 */
	totalmx -= resulttmpmx[bufferCountermx];
	resulttmpmx[bufferCountermx] = mag.magRaw[X];
	totalmx += mag.magRaw[X];
	
	resultmx = totalmx / FILTER_DELAY_MAG;
	bufferCountermx++;
	if (bufferCountermx == FILTER_DELAY_MAG)
		bufferCountermx = 0;
	mag.magFilter[X] = resultmx;	
	
	totalmy -= resulttmpmy[bufferCountermy];
	resulttmpmy[bufferCountermy] = mag.magRaw[Y];
	totalmy += mag.magRaw[Y];
	
	resultmy = totalmy / FILTER_DELAY_MAG;
	bufferCountermy++;
	if (bufferCountermy == FILTER_DELAY_MAG)
		bufferCountermy = 0;
	mag.magFilter[Y] = resultmy;
	
	totalmz -= resulttmpmz[bufferCountermz];
	resulttmpmz[bufferCountermz] = mag.magRaw[Z];
	totalmz += mag.magRaw[Z];
	
	resultmz = totalmz / FILTER_DELAY_MAG;
	bufferCountermz++;
	if (bufferCountermz == FILTER_DELAY_MAG)
		bufferCountermz = 0;
	mag.magFilter[Z] = resultmz;
	
	/* 电子罗盘硬校正 */
	mag.magFilter[X] -= XOFFSETM;
	mag.magFilter[Y] -= YOFFSETM;
	mag.magFilter[Z] -= ZOFFSETM;
}

/*************************************************
函数名:	float LPButter_Vel_Error(float curr_input)
说明:	垂直速度误差低通滤波
入口:	float curr_input	当前输入速度误差
出口:	无
备注:	1阶Butterworth低通滤波器
		Cutoff Fre. 2Hz
*************************************************/
float LPButter_Vel_Error(float curr_input)
{
	static float input[2];
	static float output[2];
	
	/* 获取最新x(n) */
	input[1] = curr_input;
	
	/* Butterworth滤波 */
	output[1] = Butter1dCoff[BUTTERVELER].b[0] * input[1] + Butter1dCoff[BUTTERVELER].b[1] * input[0] - Butter1dCoff[BUTTERVELER].a[1] * output[0];
	
	/* x(n) 序列保存 */
	input[0] = input[1];
	/* y(n) 序列保存 */
	output[0] = output[1];
	
	return output[1];
}

/*************************************************
函数名:	float LPButter_Acc_Error(float curr_input)
说明:	垂直加速度误差低通滤波
入口:	float curr_input	当前输入加速度误差
出口:	无
备注:	1阶Butterworth低通滤波器
		Cutoff Fre. 2Hz
*************************************************/
float LPButter_Acc_Error(float curr_input)
{
	static float input[2];
	static float output[2];
	
	/* 获取最新x(n) */
	input[1] = curr_input;
	
	/* Butterworth滤波 */
	output[1] = Butter1dCoff[BUTTERACCER].b[0] * input[1] + Butter1dCoff[BUTTERACCER].b[1] * input[0] - Butter1dCoff[BUTTERACCER].a[1] * output[0];
	
	/* x(n) 序列保存 */
	input[0] = input[1];
	/* y(n) 序列保存 */
	output[0] = output[1];
	
	return output[1];
}

/*************************************************
函数名:	float LPButter_BaroAlt(float curr_input)
说明:	气压计高度低通滤波器
入口:	float curr_input	当前输入气压计高度
出口:	无
备注:	2阶Butterworth低通滤波器
		Cutoff Fre. 2Hz
*************************************************/
float LPButter_BaroAlt(float curr_input)
{
	static float input[3];
	static float output[3];
	
	/* 气压计高度Butterworth滤波 */
	/* 获取最新x(n) */
	input[2] = curr_input;
	
	/* Butterworth滤波 */
	output[2] = Butter2dCoff[BUTTERBAROALT].b[0] * input[2] + Butter2dCoff[BUTTERBAROALT].b[1] * input[1]
	+ Butter2dCoff[BUTTERBAROALT].b[2] * input[0] - Butter2dCoff[BUTTERBAROALT].a[1] * output[1] - Butter2dCoff[BUTTERBAROALT].a[2] * output[0];
	
	/* x(n) 序列保存 */
	input[0] = input[1];
	input[1] = input[2];
	/* y(n) 序列保存 */
	output[0] = output[1];
	output[1] = output[2];
	
	return output[2];
}
