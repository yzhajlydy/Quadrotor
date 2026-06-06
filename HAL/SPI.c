#include "includes.h"

/************************************
函数名：void SPI_Configuration(void)
说明：SPI配置
入口：无
出口：无
备注：配置SPI1
************************************/
void SPI_Configuration(void)
{
	SPI_InitTypeDef SPI_InitStructure;
	
	SPI_InitStructure.SPI_Direction = SPI_Direction_1Line_Tx; 					// SPI设置为单向发送模式
	SPI_InitStructure.SPI_Mode = SPI_Mode_Master;								// 设置SPI工作模式:设置为主SPI
	SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;							// 设置SPI的数据大小:SPI发送接收8位帧结构
	SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;									// 串行同步时钟的空闲状态为低电平
	SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;								// 串行同步时钟的第一个跳变沿（上升或下降）数据被采样
	SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;									// NSS信号由硬件（NSS管脚）还是软件（使用SSI位）管理:内部NSS信号有SSI位控制
	SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_2;			// 定义波特率预分频的值:
	SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;							// 指定数据传输从MSB位还是LSB位开始:数据传输从MSB位开始
	SPI_InitStructure.SPI_CRCPolynomial = 7;									// CRC值计算的多项式:仅在全双工模式中有效,CRC作为最后一个字节发送出去
	SPI_Init(SPI3, &SPI_InitStructure);  										// 根据SPI_InitStruct中指定的参数初始化外设SPIx寄存器
 
	SPI_Cmd(SPI3, ENABLE); 														// 使能SPI3外设
}

/*************************************
函数名：void SPI_WriteByte(u8 txData)
说明：	SPI写一个字节
入口：	uint8_t txData MOSI写出的字节
出口：	无
备注：	无
*************************************/
void SPI_WriteByte(uint8_t txData)
{
	uint8_t wait_cnt = 0;
	
	/* 检查发送寄存器是否空 */
	while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_TXE) == RESET)
	{
		if (wait_cnt++ >= 200)
			return ;
	}
	SPI_I2S_SendData(SPI3, txData);
	wait_cnt = 0;
	
	/* 由于OLED的特殊性,必须等待数据发送完成 */
	while (SPI_I2S_GetFlagStatus(SPI3, SPI_I2S_FLAG_TXE) == RESET)
	{
		if (wait_cnt++ >= 200)
			return ;
	}
}
