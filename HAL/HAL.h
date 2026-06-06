#ifndef __HAL_H
#define __HAL_H

#include "includes.h"

//-----各个内部硬件模块的配置函数-----//
/* RCC */
extern void RCC_Configuration(void);
/* NVIC */
extern void NVIC_Configuration(void);
/* GPIO */
extern void GPIO_Configuration(void);
/* TIM */
extern void TIM_Configuration(void);
/* USART */
extern void USART_Configuration(void);
/* SPI */
extern void SPI_Configuration(void);		// 初始化SPI口
extern void SPI_WriteByte(uint8_t txData);	// SPI总线写一个字节
/* IIC */
extern void IIC_Init(void);																		// 初始化IIC的IO口
extern void IIC_Start(void);																	// 发送IIC开始信号
extern void IIC_Stop(void);																		// 发送IIC停止信号
extern void IIC_SendByte(uint8_t txd);															// IIC发送一个字节
extern void IIC_WriteByte(const uint8_t addr, const uint8_t reg, const uint8_t dat);			// IIC写一个字节
extern uint8_t IIC_ReadByte(const uint8_t addr, const uint8_t reg);								// IIC读一个字节
extern void IIC_ReadBytes(const uint8_t addr, const uint8_t reg, uint8_t *data, uint8_t len);	// IIC读取多个字节


//-----硬件初始化-----//
extern void ChipHal_Init(void);				// 片内硬件初始化
extern void ChipOutHal_Init(void);			// 片外硬件初始化

#endif
