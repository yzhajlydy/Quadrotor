#include "includes.h"

//-----串口接收缓冲区-----//
#if defined(USART1_DEBUG)
	uint8_t USART1_RevBuf[USART1_REVBUF_SIZE] = {0};
	uint8_t USART1_SenBuf[USART1_SENBUF_SIZE] = {0};
#endif
	
#if defined(USART2_GNSS)
	uint8_t USART2_RevBuf[USART2_REVBUF_SIZE] = {0};
	uint8_t USART2_SenBuf[USART2_SENBUF_SIZE] = {0};
#endif

#if defined(USART4_DEBUG)
	uint8_t USART4_RevBuf[USART4_REVBUF_SIZE] = {0};
	uint8_t USART4_SenBuf[USART4_SENBUF_SIZE] = {0};
#endif

/*************************************
函数名:	void USART_Configuration(void)
说明:	USART初始化
入口:	无
出口:	无
备注:	配置USART2和USART1
*************************************/
void USART_Configuration(void)
{
	USART_InitTypeDef USART_InitStructure;

#if defined(USART1_DEBUG)
	/* USART1 无线调试 */
	USART_InitStructure.USART_BaudRate = USART1_BAUD;									// 波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;							// 数据长度,如果有奇偶校验,则字长必须为9bits,参见stm32f10x_usart.h Line63
	USART_InitStructure.USART_StopBits = USART_StopBits_1;								// 停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;									// 奇偶校验
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;		// 硬件控制流
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;						// 发送/接收模式
	USART_Init(USART1, &USART_InitStructure);											// 初始化USART1
	
	USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE); 										// 使能串口1的DMA发送
	USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE); 										// 使能串口1的DMA接收
	
	/* 使能USART1 */
	// 防止开机有数据进入打乱程序,延迟开启USART
//	USART_Cmd(USART1, ENABLE);
#endif

#if defined(USART2_GNSS)
	/* USART2 GNSS */
	USART_InitStructure.USART_BaudRate = USART2_BAUD;									// 波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;							// 数据长度,如果有奇偶校验,则字长必须为9bits,参见stm32f10x_usart.h Line63
	USART_InitStructure.USART_StopBits = USART_StopBits_1;								// 停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;									// 奇偶校验
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;		// 硬件控制流
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;						// 发送/接收模式
	USART_Init(USART2, &USART_InitStructure);											// 初始化USART2
	
	USART_DMACmd(USART2, USART_DMAReq_Tx, ENABLE);										// 使能串口2的DMA发送
	USART_DMACmd(USART2, USART_DMAReq_Rx, ENABLE); 										// 使能串口2的DMA接收
	
	/* 使能USART2 */
	// 防止开机有数据进入打乱程序,延迟开启USART
//	USART_Cmd(USART2, ENABLE);
#endif
	
#if defined(USART4_DEBUG)
	/* USART4 有线调试 */
	USART_InitStructure.USART_BaudRate = USART4_BAUD;									// 波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;							// 数据长度,如果有奇偶校验,则字长必须为9bits,参见stm32f10x_usart.h Line63
	USART_InitStructure.USART_StopBits = USART_StopBits_1;								// 停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;									// 奇偶校验
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;		// 硬件控制流
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;						// 发送/接收模式
	USART_Init(UART4, &USART_InitStructure);											// 初始化USART4
	
	USART_DMACmd(UART4, USART_DMAReq_Tx, ENABLE);										// 使能串口4的DMA发送
//	USART_DMACmd(UART4, USART_DMAReq_Rx, ENABLE); 										// 使能串口4的DMA接收
	
	/* 使能USART4 */
	USART_Cmd(UART4, ENABLE);
#endif
}

#if defined(USART2_GNSS) || defined(USART1_DEBUG)
/******************************************************************
函数名:	void USART_PutChar(USART_TypeDef* USARTx, const uint8_t ch)
说明:	串口x发送字符
入口:	USART_TypeDef* USARTx	串口x
		uint8_t	ch				需要发送的字符
出口:	无
备注:	无
*******************************************************************/
void USART_PutChar(USART_TypeDef* USARTx, const uint8_t ch)
{
	USART_SendData(USARTx, (uint8_t)ch);
	while(USART_GetFlagStatus(USARTx, USART_FLAG_TXE) == RESET);
}

/******************************************************************************************
函数名:	void USART_PutString(USART_TypeDef* USARTx, const uint8_t * buf, const uint8_t len)
说明: 	串口x发送字符串
入口:	USART_TypeDef* USARTx	串口x
		const uint8_t * buf		字符串数组
		const uint8_t len		字符个数
出口:	无
备注:	无
*******************************************************************************************/
void USART_PutString(USART_TypeDef* USARTx, const uint8_t * buf, const uint8_t len)
{
	uint8_t i;
	
	for (i = 0; i < len; i++)
		USART_PutChar(USARTx, *buf++);
}
#endif
