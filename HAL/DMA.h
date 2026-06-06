#ifndef __DMA_H
#define __DMA_H

#include "includes.h"

//-----外部函数声明-----//
extern void DMA_USART1TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize);	// USART1的DMA发送初始化
extern void DMA_USART1RX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize);	// USART1的DMA接收初始化
extern void DMA_USART2TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize);	// USART2的DMA发送初始化
extern void DMA_USART2RX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize);	// USART2的DMA接收初始化
extern void DMA_USART4TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize);	// USART4的DMA发送初始化

#endif
