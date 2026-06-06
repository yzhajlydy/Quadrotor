#ifndef __USART_H
#define __USART_H

#include "includes.h"

//-----USART变量-----//
#define USART1_BAUD	115200
#define USART2_BAUD	115200
#define USART4_BAUD	115200

//-----串口缓冲区长度-----//
/* 无线调试 */
#define USART1_REVBUF_SIZE	30
#define USART1_SENBUF_SIZE	100
/* GNSS */
#define USART2_REVBUF_SIZE	126
#define USART2_SENBUF_SIZE	12
/* 有线调试 */
#define USART4_REVBUF_SIZE	1
#define USART4_SENBUF_SIZE	29

//-----外部变量声明-----//
extern uint8_t USART1_RevBuf[USART1_REVBUF_SIZE];
extern uint8_t USART1_SenBuf[USART1_SENBUF_SIZE];
extern uint8_t USART2_RevBuf[USART2_REVBUF_SIZE];
extern uint8_t USART2_SenBuf[USART2_SENBUF_SIZE];
extern uint8_t USART4_RevBuf[USART4_REVBUF_SIZE];
extern uint8_t USART4_SenBuf[USART4_SENBUF_SIZE];

//-----外部函数声明-----//
extern void USART_PutChar(USART_TypeDef* USARTx, const uint8_t ch);							// 串口x发送字符
extern void USART_PutString(USART_TypeDef* USARTx, const uint8_t * buf, const uint8_t len);	// 串口x发送字符串

#endif
