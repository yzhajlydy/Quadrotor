#include "includes.h"

/* 状态通知任务 */
OS_TCB	NotifyTCB;
CPU_STK NotifyStk[NOTIFY_CFG_TASK_STK_SIZE];
void 	Notify(void *p_arg);

/* LED事件标志 */
OS_FLAG_GRP LED_Flags_Grp;

/****************************************
函数名:	void Notify(void *p_arg)
说明:	状态通知,LED_AUX3灯闪烁
入口:	void *p_arg 空
出口:	无
备注:	
		LED灯标志位在其他程序中置位
		表明LED需要工作,这里等待事件标志
*****************************************/
void Notify(void *p_arg)
{
	OS_ERR err;
	CPU_TS ts;
	
	while (DEF_ON)
	{
		/* 等待事件标志 */
		OSFlagPend((OS_FLAG_GRP	*)&LED_Flags_Grp,										// 等待的事件标志组
				   (OS_FLAGS	 )FLY_ENABLE,											// 等待的事件标志
				   (OS_TICK		 )500,													// 500个系统时钟等待时间(500*1ms=500ms)
				   (OS_OPT		 )OS_OPT_PEND_FLAG_SET_ANY + OS_OPT_PEND_FLAG_CONSUME,	// 选项, 任意条件满足+标志清零
				   (CPU_TS		*)&ts,													// 时间戳
				   (OS_ERR		*)&err);												// 返回错误代码
		
		switch (err)
		{
			/* 无错误,在规定时间内接收到事件标志 */
			case OS_ERR_NONE:
			{
				LED_AUX3(0);
				break;
			}
			/* 在规定时间内未收到标志 */
			case OS_ERR_TIMEOUT:
			{
				LED_AUX3(1);
				break;
			}
			default:;
		}
	}
}
