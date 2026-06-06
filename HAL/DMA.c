#include "includes.h"

#if defined(USART1_DEBUG)
/*******************************************************************************
函数名:	void DMA_USART1TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
说明:	USART1的DMA发送初始化
入口:	uint32_t	pbase		外围器件基址
		uint32_t	mbase		内存基址
		uint16_t	bufsize		缓冲区大小
出口:	无
备注:	无
*******************************************************************************/
void DMA_USART1TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
{
	DMA_InitTypeDef DMA_InitStructure;

	DMA_InitStructure.DMA_Channel = DMA_Channel_4;								// 通道4
	DMA_InitStructure.DMA_PeripheralBaseAddr = pbase;							// DMA外设基地址
	DMA_InitStructure.DMA_Memory0BaseAddr = mbase;								// DMA内存基地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;						// 数据传输方向,内存到外设
	DMA_InitStructure.DMA_BufferSize = bufsize;									// DMA通道的DMA缓存的大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;			// 外设地址寄存器不变
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;						// 内存地址寄存器递增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;		// 外围器件数据宽度为8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;				// 内存数据宽度为8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;								// 工作在正常缓存模式,不循环
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;							// DMA通道x拥有高优先级 
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;						// 失能FIFO模式
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;			// FIFO阈值
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;					// 内存触发,单次
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;			// 外围器件触发,单次
	DMA_Init(DMA2_Stream7, &DMA_InitStructure);									// DMA2_Stream7,将USART1_TX连接到DMA2的Stream7上

	DMA_ITConfig(DMA2_Stream7, DMA_IT_TC, ENABLE);								// 使能传输完成中断
}

/*******************************************************************************
函数名:	void DMA_USART1RX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
说明:	USART1的DMA接收初始化
入口:	uint32_t pbase		外围器件基址
		uint32_t mbase		内存基址
		uint16_t bufsize	缓冲区大小
出口:	无
备注:	无
*******************************************************************************/
void DMA_USART1RX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
{
	DMA_InitTypeDef DMA_InitStructure;
	
	DMA_InitStructure.DMA_Channel = DMA_Channel_4;								// 通道4
	DMA_InitStructure.DMA_PeripheralBaseAddr = pbase;							// DMA外设基地址
	DMA_InitStructure.DMA_Memory0BaseAddr = mbase;								// DMA内存基地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;						// 数据传输方向,外设到内存
	DMA_InitStructure.DMA_BufferSize = bufsize;									// DMA通道的DMA缓存的大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;			// 外设地址寄存器不变
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;						// 内存地址寄存器递增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;		// 外围器件数据宽度为8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte; 			// 内存数据宽度为8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;								// 工作在正常缓存模式,不循环
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;							// DMA通道x拥有高优先级 
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;						// 失能FIFO模式
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;			// FIFO阈值
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;					// 内存触发,单次
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;			// 外围器件触发,单次
	DMA_Init(DMA2_Stream2, &DMA_InitStructure);									// DMA2_Stream2,将USART1_RX连接到DMA2的Stream2上
	
	DMA_ITConfig(DMA2_Stream2, DMA_IT_TC, ENABLE);								// 使能传输完成中断
}
#endif

#if defined(USART2_GNSS)
/*******************************************************************************
函数名:	void DMA_USART2TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
说明:	USART2的DMA发送初始化
入口:	uint32_t	pbase		外围器件基址
		uint32_t	mbase		内存基址
		uint16_t	bufsize		缓冲区大小
出口:	无
备注:	无
********************************************************************************/
void DMA_USART2TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
{
	DMA_InitTypeDef DMA_InitStructure;

	DMA_InitStructure.DMA_Channel = DMA_Channel_4;								// 通道4
	DMA_InitStructure.DMA_PeripheralBaseAddr = pbase;							// DMA外设基地址
	DMA_InitStructure.DMA_Memory0BaseAddr = mbase;								// DMA内存基地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;						// 数据传输方向,内存到外设
	DMA_InitStructure.DMA_BufferSize = bufsize;									// DMA通道的DMA缓存的大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;			// 外设地址寄存器不变
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;						// 内存地址寄存器递增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;		// 外围器件数据宽度为8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;				// 内存数据宽度为8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;								// 工作在正常缓存模式,不循环
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;							// DMA通道x拥有高优先级 
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;						// 失能FIFO模式
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;			// FIFO阈值
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;					// 内存触发,单次
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;			// 外围器件触发,单次
	DMA_Init(DMA1_Stream6, &DMA_InitStructure);									// DMA1_Stream6,将USART2_TX连接到DMA1的Stream6上
	
	DMA_ITConfig(DMA1_Stream6, DMA_IT_TC, ENABLE);								// 使能传输完成中断
}

/*******************************************************************************
函数名:	void DMA_USART1RX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
说明:	USART2的DMA接收初始化
入口:	uint32_t pbase		外围器件基址
		uint32_t mbase		内存基址
		uint16_t bufsize	缓冲区大小
出口:	无
备注:	无
*******************************************************************************/
void DMA_USART2RX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
{
	DMA_InitTypeDef DMA_InitStructure;
	
	DMA_InitStructure.DMA_Channel = DMA_Channel_4;								// 通道4
	DMA_InitStructure.DMA_PeripheralBaseAddr = pbase;							// DMA外设基地址
	DMA_InitStructure.DMA_Memory0BaseAddr = mbase;								// DMA内存基地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;						// 数据传输方向,外设到内存
	DMA_InitStructure.DMA_BufferSize = bufsize;									// DMA通道的DMA缓存的大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;			// 外设地址寄存器不变
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;						// 内存地址寄存器递增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;		// 外围器件数据宽度为8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte; 			// 内存数据宽度为8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;								// 工作在正常缓存模式,不循环
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;							// DMA通道x拥有高优先级 
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;						// 失能FIFO模式
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;			// FIFO阈值
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;					// 内存触发,单次
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;			// 外围器件触发,单次
	DMA_Init(DMA1_Stream5, &DMA_InitStructure);									// DMA1_Stream5,将USART1_RX连接到DMA1的Stream5上
	
	DMA_ITConfig(DMA1_Stream5, DMA_IT_TC, ENABLE);								// 使能传输完成中断
}
#endif

#if defined(USART4_DEBUG)
/*******************************************************************************
函数名:	void DMA_USART4TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
说明:	USART4的DMA发送初始化
入口:	uint32_t	pbase		外围器件基址
		uint32_t	mbase		内存基址
		uint16_t	bufsize		缓冲区大小
出口:	无
备注:	无
*******************************************************************************/
void DMA_USART4TX_Init(uint32_t pbase, uint32_t mbase, uint16_t bufsize)
{
	DMA_InitTypeDef DMA_InitStructure;

	DMA_InitStructure.DMA_Channel = DMA_Channel_4;								// 通道4
	DMA_InitStructure.DMA_PeripheralBaseAddr = pbase;							// DMA外设基地址
	DMA_InitStructure.DMA_Memory0BaseAddr = mbase;								// DMA内存基地址
	DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;						// 数据传输方向,内存到外设
	DMA_InitStructure.DMA_BufferSize = bufsize;									// DMA通道的DMA缓存的大小
	DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;			// 外设地址寄存器不变
	DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;						// 内存地址寄存器递增
	DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;		// 外围器件数据宽度为8位
	DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;				// 内存数据宽度为8位
	DMA_InitStructure.DMA_Mode = DMA_Mode_Normal;								// 工作在正常缓存模式,不循环
	DMA_InitStructure.DMA_Priority = DMA_Priority_High;							// DMA通道x拥有高优先级 
	DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;						// 失能FIFO模式
	DMA_InitStructure.DMA_FIFOThreshold = DMA_FIFOThreshold_HalfFull;			// FIFO阈值
	DMA_InitStructure.DMA_MemoryBurst = DMA_MemoryBurst_Single;					// 内存触发,单次
	DMA_InitStructure.DMA_PeripheralBurst = DMA_PeripheralBurst_Single;			// 外围器件触发,单次
	DMA_Init(DMA1_Stream4, &DMA_InitStructure);									// DMA1_Stream4,将USART4_TX连接到DMA1的Stream4上

	DMA_ITConfig(DMA1_Stream4, DMA_IT_TC, ENABLE);								// 使能传输完成中断
}
#endif
