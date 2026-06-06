#ifndef __MPU6050_H
#define __MPU6050_H

#include "includes.h"

//-----MPU6050设备地址-----//
#define	MPU6050_DEVICE			0xD0	// IIC写入时的地址寄存器,+1为读取,AD0接地
#define MPU6050_DEVICE_ID		0x68

//-----MPU6050寄存器-----//
#define	SMPLRT_DIV				0x19	// 陀螺仪采样率,典型值:0x07(125Hz)
#define	MPU6050_CONFIG			0x1A	// 低通滤波频率,典型值:0x06(5Hz)
#define	GYRO_CONFIG				0x1B	// 陀螺仪自检及测量范围,典型值:0x18(不自检,2000deg/s)
#define	ACCEL_CONFIG			0x1C	// 加速度计自检、测量范围及高通滤波频率,典型值:0x00(不自检,2g,5Hz)
#define INT_PIN_CFG				0x37	// 旁路模式,用于读取电子罗盘
#define	ACCEL_XOUT_H			0x3B	// 加速度计寄存器组
#define	ACCEL_XOUT_L			0x3C
#define	ACCEL_YOUT_H			0x3D
#define	ACCEL_YOUT_L			0x3E
#define	ACCEL_ZOUT_H			0x3F
#define	ACCEL_ZOUT_L			0x40
#define	TEMP_OUT_H				0x41	// 温度传感器输出
#define	TEMP_OUT_L				0x42
#define	GYRO_XOUT_H				0x43	// 陀螺仪寄存器组
#define	GYRO_XOUT_L				0x44
#define	GYRO_YOUT_H				0x45
#define	GYRO_YOUT_L				0x46
#define	GYRO_ZOUT_H				0x47
#define	GYRO_ZOUT_L				0x48
#define USER_CTRL				0x6A	// 用户控制,用来失能MasterIIC模式,启用从属IIC模式,即利用MPU6050读取电子罗盘
#define	PWR_MGMT_1				0x6B	// 电源管理,典型值:0x00(正常启用)
#define MPU6050_WHO_AM_I		0x75

//-----陀螺仪标定系数-----//
#define GYRO_CALIBRATION_COFF	0.03049f// 该系数和MPU6050中的量程增益对应

//-----加速度计标定系数-----//
#define ACC_CALIBRATION_COFF	8192
#define ACC_1G	9.80665f

//----加速度计零偏校正-----//
/* 离线6位置校正 */
#define XOFFSETA	-210
#define YOFFSETA	-35
#define ZOFFSETA	420

//-----IMU-----//
typedef struct _IMU_Tag
{
	int16_t accelRaw[3];	// 加速度计原始数据
	int16_t gyroRaw[3];		// 陀螺仪原始数据
	float accelFilter[3];	// 加速度计滤波后数据
	float gyroFilter[3];	// 陀螺仪滤波后数据
}IMU_Def;

//-----IMU零偏校正-----//
typedef struct _IMUOffset_Tag
{
	int32_t accOffset[3];
	int32_t gyroOffset[3];
}IMUOffset_Def;

//-----外部变量声明-----//
extern IMU_Def imu;				// IMU数据
extern IMUOffset_Def imuOffset;	// IMU零偏

//-----外部函数声明-----//
extern uint8_t MPU6050_Init(void);		// 初始化MPU6050
extern void IMU_Calibration(void);		// MPU6050标定

#endif
