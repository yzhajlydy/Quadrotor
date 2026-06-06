#include "includes.h"

/**************************************
函数名:	static void delay(uint32_t cnt)
说明:	IIC 延迟
入口:	无
出口:	无
备注:	无
**************************************/
static void delay(uint32_t cnt)
{
	uint32_t i, j;
	
	for (j = 0; j < 10; j++)
		for (i = 0; i < cnt; i++)
			;
}

/***************************
函数名:	void IIC_Init(void)
说明:	IIC初始化
入口:	无
出口:	无
备注:	均输出高电平
****************************/
void IIC_Init(void)
{
	GPIO_SetBits(GPIOB, GPIO_Pin_10 | GPIO_Pin_11);
}

/****************************
函数名:	void IIC_Start(void)
说明:	产生IIC起始信号
入口:	无
出口:	无
备注:	无
****************************/
void IIC_Start(void)
{
	SDA_OUT();		// SDA线输出
	IIC_SDA_H;
	IIC_SCL_H;
	delay(4);
	IIC_SDA_L;
	delay(1);
	IIC_SCL_L;		// 钳住I2C总线,准备发送或接收数据 
}

/**************************
函数名:	void IIC_Stop(void)
说明:	产生IIC停止信号
入口:	无
出口:	无
备注:	无
**************************/
void IIC_Stop(void)
{
	SDA_OUT();		// SDA线输出
	IIC_SDA_L;
	delay(4);
	IIC_SCL_H;
	delay(1);
	IIC_SDA_H;		// 发送I2C总线结束信号
	delay(5);		// 再次启动需要4.7us
}

/****************************************
函数名:	static uint8_t IIC_Wait_Ack(void)
说明:	等待应答信号到来
入口:	无
出口:	uint8_t 1,接收应答失败
				0,接收应答成功
备注:	无
****************************************/
static uint8_t IIC_Wait_Ack(void)
{
	uint8_t ucErrTime = 0;
	
	SDA_IN();					// SDA设置为输入  
	IIC_SDA_H;
	delay(1);	   
	IIC_SCL_H;
	delay(1);	 
	while (READ_SDA)			// SDA为高,等待IIC器件拉低
	{
		ucErrTime++;
		if (ucErrTime > 250)	//	40*250=1ms未答复,IIC发出停止信号
		{
			IIC_Stop();
			return 1;
		}
	}
	IIC_SCL_L;
	return 0;
}

/********************************
函数名:	static void IIC_Ack(void)
说明:	产生ACK应答
入口:	无
出口:	无
备注:	无
********************************/
static void IIC_Ack(void)
{
	IIC_SCL_L;
	SDA_OUT();
	IIC_SDA_L;
	delay(1);
	IIC_SCL_H;
	delay(1);
	IIC_SCL_L;
}

/*********************************
函数名:	static void IIC_NAck(void)
说明:	不产生ACK应答
入口:	无
出口:	无
备注:	无
*********************************/
static void IIC_NAck(void)
{
	IIC_SCL_L;
	SDA_OUT();
	IIC_SDA_H;
	delay(1);
	IIC_SCL_H;
	delay(1);
	IIC_SCL_L;
}

/*************************************
函数名:	void IIC_SendByte(uint8_t txd)
说明:	IIC发送一个字节
入口:	uint8_t	txd
出口:	无
备注:	无
*************************************/
void IIC_SendByte(uint8_t txd)
{
	uint8_t t;
	
	SDA_OUT();
	IIC_SCL_L;	// 拉低时钟开始数据传输
	for (t = 0; t < 8; t++)
	{
		if ((txd & 0x80) >> 7)
			IIC_SDA_H;
		else
			IIC_SDA_L;
		txd <<= 1;
		delay(1);
		IIC_SCL_H;
		delay(1); 
		IIC_SCL_L;
	}
		IIC_Wait_Ack();
}

/**********************************************
函数名:	static uint8_t IIC_RevByte(uint8_t ack)
说明:	IIC接收一个字节
入口:	uint8_t	ack	ack=1,发送ACK
				ack=0,发送nACK
出口:	uint8_t	1,有应答
				0,无应答
备注:	返回接收到的字节
**********************************************/
static uint8_t IIC_RevByte(uint8_t ack)
{
	uint8_t i, receive = 0;
	
	SDA_IN();		// SDA设置为输入
	for (i = 0; i < 8; i++)
	{
		IIC_SCL_L;
		delay(1);
		IIC_SCL_H;
		receive <<= 1;
		if (READ_SDA)	// 收到1
			receive++;
		delay(1); 
	}
	if (!ack)
		IIC_NAck();		// 发送nACK
	else
		IIC_Ack(); 		// 发送ACK
	return receive;
}

/************************************************************************************
函数名:	void IIC_WriteByte(const uint8_t addr, const uint8_t reg, const uint8_t dat)
说明:	IIC写一个字节
入口:	uint8_t addr	器件地址
		uint8_t reg		寄存器地址
		uint8_t dat		写入的数据
出口:	无
备注:	无
************************************************************************************/
void IIC_WriteByte(const uint8_t addr, const uint8_t reg, const uint8_t dat)
{
	IIC_Start();
	IIC_SendByte(addr);		// 发送器件地址+写信号
	IIC_SendByte(reg);		// 寄存器地址
	IIC_SendByte(dat);		// 需要写入的数据
	IIC_Stop();
}

/******************************************************************
函数名:	uint8_t IIC_ReadByte(const uint8_t addr, const uint8_t reg)
说明:	IIC读取一个字节
入口:	uint8_t addr	器件地址
		uint8_t reg		寄存器地址
出口:	uint8_t			读取的数据
备注:	返回读取到的字节
******************************************************************/
uint8_t IIC_ReadByte(const uint8_t addr, const uint8_t reg)
{
	uint8_t tmp;
	
	IIC_Start();
	IIC_SendByte(addr);			// 发送器件地址+写信号
	IIC_SendByte(reg);			// 需要读取的寄存器地址
	IIC_Start();
	IIC_SendByte(addr + 1);		// 发送器件地址+读信号
	tmp = IIC_RevByte(0);		// 读取数据不产生应答
	IIC_Stop();
	
	return tmp;
}

/********************************************************************************************
函数名:	void IIC_ReadBytes(const uint8_t addr, const uint8_t reg, uint8_t *data, uint8_t len)
说明:	IIC读取多个字节
入口:	const uint8_t addr	器件地址
		const uint8_t reg	寄存器地址
		uint8_t *data		读取字节的缓冲区
		uint8_t len			读取字节的长度
出口:	无
备注:	无
********************************************************************************************/
void IIC_ReadBytes(const uint8_t addr, const uint8_t reg, uint8_t *data, uint8_t len)
{
	
	IIC_Start();
	IIC_SendByte(addr);			// 发送器件地址+写信号
	IIC_SendByte(reg);			// 需要读取的寄存器地址
	IIC_Start();
	IIC_SendByte(addr + 1);		// 发送器件地址+读信号
	
	while (len)
	{
		if (len == 1)
		{
			*data = IIC_RevByte(0);	// 读取数据不产生应答
			 break;
		}
		*data = IIC_RevByte(1);
		data++;
		len--;
	}
	
	IIC_Stop();
}
