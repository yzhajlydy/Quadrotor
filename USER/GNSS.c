#include "includes.h"

/* GNSS解析与定位任务 */
// 运行速度 5Hz
OS_TCB	GNSS_ParseTCB;
CPU_STK GNSS_ParseStk[GNSSPARSE_CFG_TASK_STK_SIZE];
void 	GNSS_Parse(void *p_arg);

//-----GNSS结构体数据-----//
struct _GNSS_Tag GNSS;
struct _ubx_nav_PVT_Tag ubx_nav_pvt;
struct _ubx_nav_DOP_Tag ubx_nav_dop;

#if defined (USART2_GNSS)
/*******************************************************************************************
函数名:	uint8_t ubx_header_Parse(uint8_t *offset, ublox_header_Def *pDst, ubx_msg_Index msg)
说明:	ubx协议帧头解析
入口:	uint8_t *offset			USART2中的缓冲区指针
		ublox_header_Def *pDst	解析结果指针
		ubx_msg_Index msg		解析协议类型
出口:	uint8_t					成功:1失败:0
备注:	解析ublox协议帧头
*******************************************************************************************/
uint8_t ubx_header_Parse(uint8_t *offset, ublox_header_Def *pDst, ubx_msg_Index msg)
{
	uint8_t i;

	switch (msg)
	{
		case UBX_NAV_PVT:
			{
				for (i = 0; i < USART2_REVBUF_SIZE; i++)
				{
					// ubx_nav_pvt
					// 0xB5 0x62 0x01 0x07
					// little endian
					if (USART2_RevBuf[(*offset + i) % USART2_REVBUF_SIZE] == 0xB5 && USART2_RevBuf[(*offset + i + 1) % USART2_REVBUF_SIZE] == 0x62 && 
						USART2_RevBuf[(*offset + i + 2) % USART2_REVBUF_SIZE] == 0x01 && USART2_RevBuf[(*offset + i + 3) % USART2_REVBUF_SIZE] == 0x07)
					{
						pDst->preamble1 = 0xB5;
						pDst->preamble2 = 0x62;
						pDst->msg_class = 0x01;
						pDst->msg_id = 0x07;
						pDst->length = ((uint16_t)USART2_RevBuf[(*offset + i + 5) % USART2_REVBUF_SIZE] << 8) + (uint16_t)USART2_RevBuf[(*offset + i + 4) % USART2_REVBUF_SIZE];
						
						/* 保存当前索引位置 */
						*offset = (*offset + i + 6) % USART2_REVBUF_SIZE;
						return SUCCESS; // 检测到帧头
					}
				}
			}break;
		case UBX_NAV_DOP:
			{
				for (i = 0; i < USART2_REVBUF_SIZE; i++)
				{
					// ubx_nav_dop
					// 0xB5 0x62 0x01 0x04
					// little endian
					if (USART2_RevBuf[(*offset + i) % USART2_REVBUF_SIZE] == 0xB5 && USART2_RevBuf[(*offset + i + 1) % USART2_REVBUF_SIZE] == 0x62 && 
						USART2_RevBuf[(*offset + i + 2) % USART2_REVBUF_SIZE] == 0x01 && USART2_RevBuf[(*offset + i + 3) % USART2_REVBUF_SIZE] == 0x04)
					{
						pDst->preamble1 = 0xB5;
						pDst->preamble2 = 0x62;
						pDst->msg_class = 0x01;
						pDst->msg_id = 0x04;
						pDst->length = ((uint16_t)USART2_RevBuf[(*offset + i + 5) % USART2_REVBUF_SIZE] << 8) + (uint16_t)USART2_RevBuf[(*offset + i + 4) % USART2_REVBUF_SIZE];
						
						/* 保存当前索引位置 */
						*offset = (*offset + i + 6) % USART2_REVBUF_SIZE;
						return SUCCESS; // 检测到帧头
					}
				}

			}break;
		default:;
	}
	
	return ERROR;
}

/*************************************************************************
函数名:	static uint32_t Parse_to_Unsigned(uint8_t *offset, uint8_t length)
说明:	解析协议无符号数
入口:	uint8_t *offset	USART2中的缓冲区指针
		uint8_t length	待解析的协议无符号数长度
出口:	uint32_t		解析后的无符号数
备注:	little endian
*************************************************************************/
static uint32_t Parse_to_Unsigned(uint8_t *offset, uint8_t length)
{
	int8_t i;
	uint32_t ret = 0;

	for (i = length - 1; i >= 0; i--)
		ret = (ret << 8) + (uint32_t)USART2_RevBuf[(*offset + i) % USART2_REVBUF_SIZE];
	
	/* 更新指针位置 */
	*offset += length;

	return ret;
}

/*************************************************************************
函数名:	static uint32_t Parse_to_Signed(uint8_t *offset, uint8_t length)
说明:	解析协议有符号数
入口:	uint8_t *offset	USART2中的缓冲区指针
		uint8_t length	待解析的协议有符号数长度
出口:	uint32_t		解析后的有符号数
备注:	little endian
*************************************************************************/
static int32_t Parse_to_Signed(uint8_t *offset, uint8_t length)
{
	int8_t i;
	int32_t ret = 0;

	for (i = length - 1; i >= 0; i--)
		ret = (ret << 8) + (int32_t)USART2_RevBuf[(*offset + i) % USART2_REVBUF_SIZE];
	
	/* 更新指针位置 */
	*offset += length;
	
	return ret;
}

/***********************************
函数名:	void GNSS_Parse(void *p_arg)
说明:	GNSS数据解析与定位任务
入口:	void *p_arg 空
出口:	无
备注:	解析ublox协议
		原始数据在ubx_xxx_xxx中
		转换后数据在GNSS中
***********************************/
void GNSS_Parse(void *p_arg)
{
	uint8_t i = 0, t, toggle = 0;
	uint8_t ubx_MSG_detected = 0;
	
	OS_ERR err;
	CPU_TS ts;
	
	while (DEF_ON)
	{
		/* 等待任务信号量 */
		// 等待来自BSP_IntHandlerDMA1_CH5的信号量,准备数据包解析
		OSTaskSemPend((OS_TICK 	 )0u,						// 超时时间
					  (OS_OPT 	 )OS_OPT_PEND_BLOCKING,		// 选项
					  (CPU_TS 	*)&ts,						// 时间戳
					  (OS_ERR 	*)&err);					// 返回错误代码

		/* 识别ubx帧头 */
		// UBX_NAV_PVT
		ubx_MSG_detected = ubx_header_Parse(&i, &ubx_nav_pvt.header, UBX_NAV_PVT);
		
		if (ubx_MSG_detected)
		{
			ubx_nav_pvt.time.GPS_time = Parse_to_Unsigned(&i, 4);
			ubx_nav_pvt.time.UTC_time[YEAR] = (uint16_t)Parse_to_Unsigned(&i, 2);
			ubx_nav_pvt.time.UTC_time[MONTH] = (uint8_t)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.time.UTC_time[DAY] = (uint8_t)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.time.UTC_time[HOUR] = (uint8_t)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.time.UTC_time[MIN] = (uint8_t)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.time.UTC_time[SEC] = (uint8_t)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.time.UTC_flags.validity_flags = (uint8_t)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.time.tAcc = Parse_to_Unsigned(&i, 4);
			ubx_nav_pvt.time.nano = Parse_to_Signed(&i, 4);
			ubx_nav_pvt.fix_type = (GNSS_FixType_Def)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.fix_status.Fix_Status_Flags = (uint8_t)Parse_to_Unsigned(&i, 1);
			i = (i + 1) % USART2_REVBUF_SIZE;	// Reserved1
			ubx_nav_pvt.numSVs = (uint8_t)Parse_to_Unsigned(&i, 1);
			ubx_nav_pvt.lon = Parse_to_Signed(&i, 4);
			ubx_nav_pvt.lat = Parse_to_Signed(&i, 4);
			ubx_nav_pvt.height = Parse_to_Signed(&i, 4);
			ubx_nav_pvt.hMSL = Parse_to_Signed(&i, 4);
			ubx_nav_pvt.hvsAcc[HORIZONTAL] = Parse_to_Unsigned(&i, 4);
			ubx_nav_pvt.hvsAcc[VERTICAL] = Parse_to_Unsigned(&i, 4);
			ubx_nav_pvt.vel_NED[NORTH] = Parse_to_Signed(&i, 4);
			ubx_nav_pvt.vel_NED[EAST] = Parse_to_Signed(&i, 4);
			ubx_nav_pvt.vel_NED[DOWN] = Parse_to_Signed(&i, 4);
			i = (i + 8) % USART2_REVBUF_SIZE;	// Ground Speed(U4) & Heading of motion(U4)
			ubx_nav_pvt.hvsAcc[SPEED] = Parse_to_Unsigned(&i, 4);
			i = (i + 12) % USART2_REVBUF_SIZE;	// headAcc(U4) & pDOP(U2) & Reserved2(U1) & headVeh(I4) & Reserved3(U1)
			i = (i + 2) % USART2_REVBUF_SIZE;	// CK_A & CK_B
			
			/* 保存解析数据 */
			GNSS.lon = ubx_nav_pvt.lon;
			GNSS.lat = ubx_nav_pvt.lat;
			for (t = 0; t < 3; t++)
				GNSS.vel_NED[t] = (int32_t)((float)ubx_nav_pvt.vel_NED[t] / 10.0f);	// mm/s-->cm/s
		}
		
		
		/* 识别ubx帧头 */
		// UBX_NAV_DOP
		ubx_MSG_detected = ubx_header_Parse(&i, &ubx_nav_dop.header, UBX_NAV_DOP);
		
		if (ubx_MSG_detected)
		{
			ubx_nav_dop.time.GPS_time = Parse_to_Unsigned(&i, 4);
			for (t = 0; t < DOP_items; t++)
				ubx_nav_dop.DOP[t] = (uint16_t)Parse_to_Unsigned(&i, 2);	// 0.01
			i = (i + 2) % USART2_REVBUF_SIZE; // CK_A & CK_B
		}
		LED_GPS1(toggle);
		toggle = !toggle;
	}
}
#endif
