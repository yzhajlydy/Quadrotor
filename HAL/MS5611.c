#include "includes.h"

/* MS5611气压采集任务 */
// 运行速度 50Hz
OS_TCB	MS5611TCB;
CPU_STK MS5611Stk[MS5611_CFG_TASK_STK_SIZE];
void 	Get_BaroAlt(void *p_arg);

//-----气压计-----//
struct _Baro_Tag baro = 
{
	/* Home Current */
	{  		0, 		0},		// 压强
	{	 0.0f, 	 0.0f},		// 高度(cm)
	{	 	0, 	 	0}		// 温度(x100)
};

//-----MS5611的PROM中的128bits数据-----//
/*****************************
0:		工厂数据和启动数据
1~6:	标定数据
7:		串口代码和CRC
*****************************/
static uint16_t g_MS5611PromDat[8] = {0};

/*************************************************************
函数名:	static void IIC_MS5611WriteOneByte(const uint8_t reg)
说明:	MS5611的IIC写字节函数
入口:	const uint8_t reg	寄存器地址
出口:	无
备注:	由于MS5611并非标准IIC通讯协议,写字节只需写入寄存器即可
**************************************************************/
static void IIC_MS5611WriteOneByte(const uint8_t reg)
{
	IIC_Start();
	IIC_SendByte(MS5611_DEVICE);	// 发送器件地址+写信号
	IIC_SendByte(reg);				// 寄存器地址
	IIC_Stop();
}

/*******************************************
函数名:	uint8_t MS5611_Init(void)
说明:	MS5611初始化
入口:	无
出口:	uint8_t	初始化状态
		ERROR		失败
		SUCCESS		成功
备注:	在复位MS5611之后必须进行一次读取工作
*******************************************/
uint8_t MS5611_Init(void)
{
	uint8_t ms5611_buf[2], i;
	int16_t cnt;
    uint16_t n_rem = 0;
    uint16_t crc_read;
    uint8_t n_bit;
	
	IIC_MS5611WriteOneByte(MS5611_RST);	// 复位
	Delay_ms(3);						// 大约需要2.8ms重装
	for (i = 0; i < 8; i++)				// 这里的时序就是PROM的时序
	{
		IIC_ReadBytes(MS5611_DEVICE, MS5611_PROM_RD + i * 2, ms5611_buf, sizeof(ms5611_buf));
		g_MS5611PromDat[i] = ((uint16_t)ms5611_buf[0] << 8) | ms5611_buf[1];
	}
	
    /* CRC校验 */
	/* 参见MS5611 Application Note */
    crc_read = g_MS5611PromDat[7];
    g_MS5611PromDat[7] = (0xFF00 & (g_MS5611PromDat[7]));

    for (cnt = 0; cnt < 16; cnt++)
	{
        if (cnt & 1)
            n_rem ^= (uint8_t)((g_MS5611PromDat[cnt >> 1]) & 0x00FF);
        else
            n_rem ^= (uint8_t)(g_MS5611PromDat[cnt >> 1] >> 8);

        for (n_bit = 8; n_bit > 0; n_bit--)
		{
            if (n_rem & 0x8000)
                n_rem = (n_rem << 1) ^ 0x3000;
			else
                n_rem = (n_rem << 1);
        }
    }

    n_rem = (0x000F & (n_rem >> 12));
    g_MS5611PromDat[7] = crc_read;

	if ((0x000F & crc_read) != (n_rem ^ 0x00))
		return ERROR;
	else
		return SUCCESS;
}

/******************************************
函数名:	static uint32_t Get_MS5611ADC(void)
说明:	获取ADC的值
入口:	uint8_t command	命令代码
出口:	无
备注:	无
******************************************/
static uint32_t Get_MS5611ADC(void)
{	
	uint8_t ms5611_buf[3];
	
	/* 准备读取ADC的值 */
	IIC_ReadBytes(MS5611_DEVICE, MS5611_ADC_RD, ms5611_buf, sizeof(ms5611_buf));

	return (((uint32_t)ms5611_buf[0]<< 16) | ((uint32_t)ms5611_buf[1] << 8) | (uint32_t)ms5611_buf[2]);
}

/************************************************************************
函数名:	void Get_BaroAlt(void *p_arg)
说明:	通过气压计计算当前高度
入口:	void *p_arg 空
出口:	无
备注:	运行速度 100Hz <气压计实际更新速度 50Hz>
		Tropospheric properties (0-11km) for standard atmosphere
		T0 = 15.0 + 273.15;	 	temperature at base height in Kelvin
		a  = -6.5 / 1000;	 	temperature gradient in degrees per meter
		g  = 9.80665;	 		gravity constant in m/s/s
		R  = 287.05;	 		ideal gas constant in J/kg/K
		p0 = 1013.25			pressure at sea level in mbar

		h1 = (T0 / a) * [1 - (p / p0) ^ (a * R / g)] + h0

MS5611读取状态:
1	->	读取温度ADC转换值并开启压强ADC转换
2	->	读取压强ADC转换值,计算高度并开启下次温度ADC转换

如上处理,气压计更新周期缩短为2*10ms=20ms

转换时间:
		OSR		4096	8.22ms
		OSR		2048	4.13ms
		OSR		1024	2.08ms
		OSR		512		1.06ms
		OSR		256		0.54ms
*************************************************************************/
void Get_BaroAlt(void *p_arg)
{
	uint8_t status = 1;		// 气压计读取状态
	
	uint32_t D1, D2;
	int32_t dT, TEMP, TEMP2;
	int64_t aux, OFF, SENS, OFF2, SENS2;
	
	static float temp;
	static uint32_t cnt = 0;
	
	OS_ERR err;
	
	while (DEF_ON)
	{
		if (status == 1)
		{	// 读取温度ADC转换值并开启压强ADC转换
			status++;
			D2 = Get_MS5611ADC();
			/* 开启压强ADC转换 */
			IIC_MS5611WriteOneByte(MS5611_D1_OSR_4096);
		}
		else if (status == 2)
		{	// 读取压强ADC转换值,计算高度并开启下次温度ADC转换
			status = 1;
			D1 = Get_MS5611ADC();
			/* 开启温度ADC转换 */
			IIC_MS5611WriteOneByte(MS5611_D2_OSR_4096);
			
			/* 前5次数据丢弃 */
			if (cnt <= 5)
			{
				cnt++;
			}
			else
			{
				dT = (int32_t)D2 - ((int32_t)g_MS5611PromDat[5] << 8);
				TEMP = 2000 + (int32_t)((int64_t)dT * g_MS5611PromDat[6] >> 23);
				
				OFF = ((int64_t)g_MS5611PromDat[2] << 16) + ((int64_t)g_MS5611PromDat[4] * dT >> 7);
				SENS = ((int64_t)g_MS5611PromDat[1] << 15) + ((int64_t)g_MS5611PromDat[3] * dT >> 8);
				
				if (TEMP < 2000)
				{
					TEMP2 = dT * dT >> 31;
					aux = ((int64_t)TEMP - 2000) * ((int64_t)TEMP - 2000);
					OFF2 = 5 * aux >> 1;
					SENS2 = 5 * aux >> 2;
					if (TEMP < -1500)
					{
						OFF2 += 7 * ((int64_t)TEMP + 1500) * ((int64_t)TEMP + 1500);
						SENS2 += 11 * ((int64_t)TEMP + 1500) * ((int64_t)TEMP + 1500) >> 1;
					}
					TEMP -= TEMP2;
					OFF -= OFF2;
					SENS -= SENS2;
				}
				baro.temp[CURRENT] = TEMP;
				baro.pre[CURRENT] = ((D1 * SENS >> 21) - OFF) >> 15;
				
				/* 当且仅当地面温度与压强有效才计算高度 */
				if (baro.temp[HOME] && baro.pre[HOME])
				{
					/* 获取地面开尔文温度 */
					temp = baro.temp[HOME] / 100.0f + 273.15f;
					
					/* 根据气压公式计算海拔高度(cm) */
					// 根据海平面气压和温度计算海拔高度
//					baro.alt[CURRENT] = 4433076.9231f * (1.0f - powf((float)baro.pre[CURRENT] / 101325.0f, 0.19026f));
					// 根据地面采集的初始气压和温度计算相对于地面的绝对高度
					baro.alt[CURRENT] = 15834.615f * temp * (1.0f - powf((float)baro.pre[CURRENT] / baro.pre[HOME], 0.19026f));
					
					/* Butterworth低通滤波 */
					baro.alt[CURRENT] = LPButter_BaroAlt(baro.alt[CURRENT]);
					
					/* 得到相对地面高度 */
					// 相对于海平面高度下需要这句话
//					baro.alt[CURRENT] -= baro.alt[HOME];
				}

			}
		}
		
		OSTimeDlyHMSM(0, 0, 0, MS5611_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}
