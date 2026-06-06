#ifndef __CONFIG_H
#define __CONFIG_H

#include "includes.h"

// 定义之后所有的三角函数均为math.h自带库函数,避免V1.5.0需要下载大量的表格数据到ROM中
#define NO_MATH_TABLE

//-----姿态融合算法选择(3选1)-----//
//#define COMPLEMENTARY_FILTER		// 互补滤波
//#define GRADIENT_DESCENT			// 梯度下降法
#define KALMAN_FILTER				// Kalman滤波

//-----飞行模式选择(2选1)-----//
//#define QUADP		// 十字飞行模式 --> +模式
#define QUADX		// X飞行模式 --> X模式

//-----串口选择-----//
#define USART1_DEBUG	// 串口1为无线调试,外接无线串口模块,用于接收和发送指令和参数
#define USART2_GNSS		// 串口2为BD/GPS模块
#define USART4_DEBUG	// 串口4为有线调试

//-----PID控制-----//
#define YAW_DIRECTION 1		// 偏航角方向,与电机旋转方向有关
//#define YAW_DIRECTION -1

#endif
