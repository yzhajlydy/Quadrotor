#include "includes.h"

/* MPU6050采集任务 */
// 运行速度 200Hz
OS_TCB 	MPU6050TCB;
CPU_STK MPU6050Stk[MPU6050_CFG_TASK_STK_SIZE];
void 	ReadFromIMU(void *p_arg);

//-----IMU-----//
IMU_Def imu;

//-----IMU标定参数-----//
IMUOffset_Def imuOffset;

/*******************************
函数名:	uint8_t MPU6050_Init(void)
说明:	MPU6050初始化
入口:	无
出口:	无
备注:	无
********************************/
uint8_t MPU6050_Init(void)
{
	uint8_t status;
	
	status = IIC_ReadByte(MPU6050_DEVICE, MPU6050_WHO_AM_I);
	if (status != MPU6050_DEVICE_ID)
		return ERROR;
	
	IIC_WriteByte(MPU6050_DEVICE, PWR_MGMT_1, 0x00);		// 解除休眠状态,使能温度传感器
	IIC_WriteByte(MPU6050_DEVICE, SMPLRT_DIV, 0x04);		// 陀螺仪和加速度计采样率,Gyro Output Rate/(SMPLRT_DIV + 1) = 200Hz,陀螺仪输出频率为1KHz<DLPF 使能>
	IIC_WriteByte(MPU6050_DEVICE, MPU6050_CONFIG, 0x03);	// Acc 44Hz, Gyro 42Hz
	IIC_WriteByte(MPU6050_DEVICE, GYRO_CONFIG, 0x10);		// 量程为1000°/s
	IIC_WriteByte(MPU6050_DEVICE, ACCEL_CONFIG, 0x08);		// 量程为+/-4g,1g=8192
	
	IIC_WriteByte(MPU6050_DEVICE, USER_CTRL, 0x00);			// 失能MPU6050的MasterIIC模式,准备开启电子罗盘
	IIC_WriteByte(MPU6050_DEVICE, INT_PIN_CFG, 0x02);		// 打开旁路模式,直接读取电子罗盘
		
	return SUCCESS;
}

/******************************************************
函数名:	void ReadFromIMU(void *p_arg)
说明:	读取MPU6050的值,包括加速度计和陀螺仪,一共6个值
入口:	void *p_arg 空
出口:	无
备注:	运行速度 200Hz
******************************************************/
void ReadFromIMU(void *p_arg)
{
	uint8_t mpu6050_buf[14];
	
	OS_ERR err;
	
	while(DEF_ON)
	{
		/* 连续读取6DOF+2TEMP数据 */
		IIC_ReadBytes(MPU6050_DEVICE, ACCEL_XOUT_H, mpu6050_buf, sizeof(mpu6050_buf));
		
		imu.accelRaw[X] = ((int16_t)mpu6050_buf[0] << 8) | mpu6050_buf[1];
		imu.accelRaw[Y] = ((int16_t)mpu6050_buf[2] << 8) | mpu6050_buf[3];
		imu.accelRaw[Z] = ((int16_t)mpu6050_buf[4] << 8) | mpu6050_buf[5];
		imu.gyroRaw[X] = ((int16_t)mpu6050_buf[8] << 8) | mpu6050_buf[9];
		imu.gyroRaw[Y] = ((int16_t)mpu6050_buf[10]<< 8) | mpu6050_buf[11];
		imu.gyroRaw[Z] = ((int16_t)mpu6050_buf[12] << 8) | mpu6050_buf[13];
		
		/* 加计滤波与陀螺标定输出 */
		IMU_Filter();
		
		OSTimeDlyHMSM(0, 0, 0, MPU6050_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}

/**********************************************
函数名:	void IMU_Calibration(void)
说明:	MPU6050标定
入口:	无
出口:	无
备注:	飞控静止时标定陀螺仪和加速度计输出零偏
**********************************************/
void IMU_Calibration(void)
{
	uint8_t i;
	uint8_t mpu6050_buf[14];
	
	for (i = 0; i < 30; i++)	// 连续采样30次,一共耗时30*10=300ms
	{
		/* 连续读取6DOF+2TEMP数据 */
		IIC_ReadBytes(MPU6050_DEVICE, ACCEL_XOUT_H, mpu6050_buf, sizeof(mpu6050_buf));
		
		imu.accelRaw[X] = ((int16_t)mpu6050_buf[0] << 8) | mpu6050_buf[1];
		imu.accelRaw[Y] = ((int16_t)mpu6050_buf[2] << 8) | mpu6050_buf[3];
		imu.accelRaw[Z] = ((int16_t)mpu6050_buf[4] << 8) | mpu6050_buf[5];
		imu.gyroRaw[X] = ((int16_t)mpu6050_buf[8] << 8) | mpu6050_buf[9];
		imu.gyroRaw[Y] = ((int16_t)mpu6050_buf[10]<< 8) | mpu6050_buf[11];
		imu.gyroRaw[Z] = ((int16_t)mpu6050_buf[12] << 8) | mpu6050_buf[13];
		
		imuOffset.gyroOffset[X] += imu.gyroRaw[X];
		imuOffset.gyroOffset[Y] += imu.gyroRaw[Y];
		imuOffset.gyroOffset[Z] += imu.gyroRaw[Z];
		Delay_ms(10);
	}
	imuOffset.gyroOffset[X] /= 30;	// 得到标定偏移
	imuOffset.gyroOffset[Y] /= 30;
	imuOffset.gyroOffset[Z] /= 30;
}
