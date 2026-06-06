#include "includes.h"

/* HMC5883采集任务 */
// 运行速度 50Hz
OS_TCB 	HMC5883TCB;
CPU_STK HMC5883Stk[HMC5883_CFG_TASK_STK_SIZE];
void 	ReadFromMAG(void *p_arg);

//-----HMC5883L-----//
MAG_Def mag;

/***********************************
函数名:	uint8_t HMC5883L_Init(void)
说明:	HMC5883L初始化
入口:	无
出口:	uint8_t	初始化状态
备注:	初始化测量模式为连续转换模式
************************************/
uint8_t HMC5883L_Init(void)
{
	uint8_t status;
	
	status = IIC_ReadByte(HMC5883L_DEVICE, HMC5883L_Reg0A);
	if (status != HMC5883L_DEVICE_ID)
		return ERROR;
	
	IIC_WriteByte(HMC5883L_DEVICE, HMC5883L_Reg00, 0x78);		// 输出采样频率为75Hz
	IIC_WriteByte(HMC5883L_DEVICE, HMC5883L_Reg01, 0x00);		// 高斯磁场增益,当前为最高
	IIC_WriteByte(HMC5883L_DEVICE, HMC5883L_Reg02, 0x00);		// 连续测量模式
	
	return SUCCESS;
}

/*********************************************************
函数名:	uint8_t ReadFromMAG(void *p_arg)
说明:	读取HMC5883L的值
入口:	void *p_arg 空
出口:	无
备注:	运行速度 50Hz
**********************************************************/
void ReadFromMAG(void *p_arg)
{
	uint8_t status;
	uint8_t hmc5883l_buf[6];
	OS_ERR err;
	
	while (DEF_ON)
	{
		/* 查询数据是否准备好 */
		status = IIC_ReadByte(HMC5883L_DEVICE, HMC5883L_Reg09);
		
		/* 数据准备好 */
		if (status & 0x01)
		{
			/* 连续读取3DOF磁场数据 */
			IIC_ReadBytes(HMC5883L_DEVICE, HMC5883L_Reg03, hmc5883l_buf, sizeof(hmc5883l_buf));
			
			mag.magRaw[X] = ((int16_t)hmc5883l_buf[0] << 8) | hmc5883l_buf[1];
			mag.magRaw[Z] = ((int16_t)hmc5883l_buf[2] << 8) | hmc5883l_buf[3];
			mag.magRaw[Y] = ((int16_t)hmc5883l_buf[4] << 8) | hmc5883l_buf[5];
			
			/* 磁力计平滑滤波 */
			MAG_Filter();
		}
		
		OSTimeDlyHMSM(0, 0, 0, HMC5883_TASK_RATE, OS_OPT_TIME_HMSM_STRICT, &err);
	}
}
