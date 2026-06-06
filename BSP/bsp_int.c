#define  BSP_INT_MODULE
#include <includes.h>

/*
*********************************************************************************************************
*                                            LOCAL DEFINES
*********************************************************************************************************
*/

#define  BSP_INT_SRC_NBR                                 91

/*
*********************************************************************************************************
*                                            LOCAL TABLES
*********************************************************************************************************
*/

static  CPU_FNCT_VOID  BSP_IntVectTbl[BSP_INT_SRC_NBR];

/*
*********************************************************************************************************
*                                      LOCAL FUNCTION PROTOTYPES
*********************************************************************************************************
*/

static  void  BSP_IntHandler     (CPU_DATA  int_id);
static  void  BSP_IntHandlerDummy(void);

/*
*********************************************************************************************************
*                                              BSP_IntClr()
*
* Description : Clear interrupt.
*
* Argument(s) : int_id      Interrupt to clear.
*
* Return(s)   : none.
*
* Caller(s)   : Application.
*
* Note(s)     : (1) An interrupt does not need to be cleared within the interrupt controller.
*********************************************************************************************************
*/

void  BSP_IntClr (CPU_DATA  int_id)
{

}


/*
*********************************************************************************************************
*                                              BSP_IntDis()
*
* Description : Disable interrupt.
*
* Argument(s) : int_id      Interrupt to disable.
*
* Return(s)   : none.
*
* Caller(s)   : Application.
*
* Note(s)     : none.
*********************************************************************************************************
*/

void  BSP_IntDis (CPU_DATA  int_id)
{
    if (int_id < BSP_INT_SRC_NBR) {
        CPU_IntSrcDis(int_id + 16);
    }
}


/*
*********************************************************************************************************
*                                           BSP_IntDisAll()
*
* Description : Disable ALL interrupts.
*
* Argument(s) : none.
*
* Return(s)   : none.
*
* Caller(s)   : Application.
*
* Note(s)     : none.
*********************************************************************************************************
*/

void  BSP_IntDisAll (void)
{
    CPU_IntDis();
}


/*
*********************************************************************************************************
*                                               BSP_IntEn()
*
* Description : Enable interrupt.
*
* Argument(s) : int_id      Interrupt to enable.
*
* Return(s)   : none.
*
* Caller(s)   : Application.
*
* Note(s)     : none.
*********************************************************************************************************
*/

void  BSP_IntEn (CPU_DATA  int_id)
{
    if (int_id < BSP_INT_SRC_NBR) {
        CPU_IntSrcEn(int_id + 16);
    }
}


/*
*********************************************************************************************************
*                                            BSP_IntVectSet()
*
* Description : Assign ISR handler.
*
* Argument(s) : int_id      Interrupt for which vector will be set.
*
*               isr         Handler to assign
*
* Return(s)   : none.
*
* Caller(s)   : Application.
*
* Note(s)     : none.
*********************************************************************************************************
*/

void  BSP_IntVectSet (CPU_DATA       int_id,
                      CPU_FNCT_VOID  isr)
{
    CPU_SR_ALLOC();


    if (int_id < BSP_INT_SRC_NBR) {
        CPU_CRITICAL_ENTER();
        BSP_IntVectTbl[int_id] = isr;
        CPU_CRITICAL_EXIT();
    }
}


/*
*********************************************************************************************************
*                                            BSP_IntPrioSet()
*
* Description : Assign ISR priority.
*
* Argument(s) : int_id      Interrupt for which vector will be set.
*
*               prio        Priority to assign
*
* Return(s)   : none.
*
* Caller(s)   : Application.
*
* Note(s)     : none.
*********************************************************************************************************
*/

void  BSP_IntPrioSet (CPU_DATA    int_id,
                      CPU_INT08U  prio)
{
    CPU_SR_ALLOC();


    if (int_id < BSP_INT_SRC_NBR) {
        CPU_CRITICAL_ENTER();
        CPU_IntSrcPrioSet(int_id + 16, prio);
        CPU_CRITICAL_EXIT();
    }
}


/*
*********************************************************************************************************
*********************************************************************************************************
*                                           INTERNAL FUNCTIONS
*********************************************************************************************************
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                              BSP_IntInit()
*
* Description : Initialize interrupts:
*
* Argument(s) : none.
*
* Return(s)   : none.
*
* Caller(s)   : BSP_Init().
*
* Note(s)     : none.
*********************************************************************************************************
*/

void  BSP_IntInit (void)
{
    CPU_DATA  int_id;


    for (int_id = 0; int_id < BSP_INT_SRC_NBR; int_id++) {
        BSP_IntVectSet(int_id, BSP_IntHandlerDummy);
    }
}


/*
*********************************************************************************************************
*                                        BSP_IntHandler####()
*
* Description : Handle an interrupt.
*
* Argument(s) : none.
*
* Return(s)   : none.
*
* Caller(s)   : This is an ISR.
*
* Note(s)     : none.
*********************************************************************************************************
*/

void  BSP_IntHandlerWWDG               (void)  { BSP_IntHandler(BSP_INT_ID_WWDG);                }
void  BSP_IntHandlerPVD                (void)  { BSP_IntHandler(BSP_INT_ID_PVD);                 }
void  BSP_IntHandlerTAMP_STAMP         (void)  { BSP_IntHandler(BSP_INT_ID_TAMP_STAMP);          }
void  BSP_IntHandlerRTC_WKUP           (void)  { BSP_IntHandler(BSP_INT_ID_RTC_WKUP);            }
void  BSP_IntHandlerFLASH              (void)  { BSP_IntHandler(BSP_INT_ID_FLASH);               }
void  BSP_IntHandlerRCC                (void)  { BSP_IntHandler(BSP_INT_ID_RCC);                 }
void  BSP_IntHandlerEXTI0              (void)  { BSP_IntHandler(BSP_INT_ID_EXTI0);               }
void  BSP_IntHandlerEXTI1              (void)  { BSP_IntHandler(BSP_INT_ID_EXTI1);               }
void  BSP_IntHandlerEXTI2              (void)  { BSP_IntHandler(BSP_INT_ID_EXTI2);               }
void  BSP_IntHandlerEXTI3              (void)  { BSP_IntHandler(BSP_INT_ID_EXTI3);               }
void  BSP_IntHandlerEXTI4              (void)  { BSP_IntHandler(BSP_INT_ID_EXTI4);               }
void  BSP_IntHandlerDMA1_CH0           (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_CH0);            }
void  BSP_IntHandlerDMA1_CH1           (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_CH1);            }
void  BSP_IntHandlerDMA1_CH2           (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_CH2);            }
void  BSP_IntHandlerDMA1_CH3           (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_CH3);            }

#if defined(USART4_DEBUG)
/*******************************************
函数名:	void  BSP_IntHandlerDMA1_CH4 (void)
说明:	DMA1_Stream4中断
入口:	无
出口:	无
备注:	通过USART4,利用DMA发送一次数据
		发送完成,清除传输完成标志
*******************************************/
void  BSP_IntHandlerDMA1_CH4(void)  
{
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();
	
	if (DMA_GetITStatus(DMA1_Stream4, DMA_IT_TCIF4))
	{
		DMA_ClearFlag(DMA1_Stream4, DMA_FLAG_TCIF4);		// 清除DMA传输完成标志
		DMA_ClearITPendingBit(DMA1_Stream4, DMA_IT_TCIF4);	// 清楚DMA传输完成中断标志
	}
	
    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}
#else

void  BSP_IntHandlerDMA1_CH4           (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_CH4);            }

#endif

#if defined(USART2_GNSS)
/*****************************************
函数名:	void  BSP_IntHandlerDMA1_CH5(void)  
说明:	DMA1_Stream5中断
入口:	无
出口:	无
备注:	通过USART2,利用DMA接收一次数据
		接收完成,清除传输完成标志
		开启下一次接收
*****************************************/
void  BSP_IntHandlerDMA1_CH5(void)
{
	OS_ERR err;
	
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();
	
	if (DMA_GetITStatus(DMA1_Stream5, DMA_IT_TCIF5))
	{
		DMA_ClearFlag(DMA1_Stream5, DMA_FLAG_TCIF5);		// 清除DMA接收完成标志
		DMA_ClearITPendingBit(DMA1_Stream5, DMA_IT_TCIF5);	// 清楚DMA传输完成中断标志
		/* 发布任务信号量 */
		// GNSS数据包解析
		OSTaskSemPost((OS_TCB	*)&GNSS_ParseTCB,		// 目标任务的控制块TCB
					  (OS_OPT	 )OS_OPT_POST_NONE, 	// 选项
					  (OS_ERR	*)&err);				// 返回错误代码
		DMA_Cmd(DMA1_Stream5, ENABLE);					// 再次使能USART2的接收
	}
	
    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}
#else

void  BSP_IntHandlerDMA1_CH5           (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_CH5);            }

#endif

#if defined(USART2_GNSS)
/*******************************************
函数名:	void  BSP_IntHandlerDMA1_CH6 (void)
说明:	DMA1_Stream6中断
入口:	无
出口:	无
备注:	通过USART2,利用DMA发送一次数据
		发送完成,清除传输完成标志
*******************************************/
void  BSP_IntHandlerDMA1_CH6 (void)
{
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();
	
	if (DMA_GetITStatus(DMA1_Stream6, DMA_IT_TCIF6))
	{
		DMA_ClearFlag(DMA1_Stream6, DMA_FLAG_TCIF6);		// 清除DMA传输完成标志
		DMA_ClearITPendingBit(DMA1_Stream6, DMA_IT_TCIF6);	// 清楚DMA传输完成中断标志
	}
	
    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}
#else

void  BSP_IntHandlerDMA1_CH6           (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_CH6);            }

#endif

void  BSP_IntHandlerADC                (void)  { BSP_IntHandler(BSP_INT_ID_ADC);                 }
void  BSP_IntHandlerCAN1_TX            (void)  { BSP_IntHandler(BSP_INT_ID_CAN1_TX);             }
void  BSP_IntHandlerCAN1_RX0           (void)  { BSP_IntHandler(BSP_INT_ID_CAN1_RX0);            }
void  BSP_IntHandlerCAN1_RX1           (void)  { BSP_IntHandler(BSP_INT_ID_CAN1_RX1);            }
void  BSP_IntHandlerCAN1_SCE           (void)  { BSP_IntHandler(BSP_INT_ID_CAN1_SCE);            }
void  BSP_IntHandlerEXTI9_5            (void)  { BSP_IntHandler(BSP_INT_ID_EXTI9_5);             }
void  BSP_IntHandlerTIM1_BRK_TIM9      (void)  { BSP_IntHandler(BSP_INT_ID_TIM1_BRK_TIM9);       }
void  BSP_IntHandlerTIM1_UP_TIM10      (void)  { BSP_IntHandler(BSP_INT_ID_TIM1_UP_TIM10);       }
void  BSP_IntHandlerTIM1_TRG_COM_TIM11 (void)  { BSP_IntHandler(BSP_INT_ID_TIM1_TRG_COM_TIM11);  }

/*****************************************
函数名:	void  BSP_IntHandlerTIM1_CC (void)
说明:	TIM1捕获中断
入口:	无
出口:	无
备注:	用于捕获RC遥控器的PPM信号输入
		CH1-->RC_Pitch
		CH2-->RC_Roll
		CH3-->RC_Yaw
		CH4-->RC_Throttle
*****************************************/
void  BSP_IntHandlerTIM1_CC (void)
{
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();
	
	if (TIM_GetITStatus(TIM1, TIM_IT_CC1) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_CC1); 					// 清除中断标志位
		if (RC_Values[PITCH].cap_done)								// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[PITCH].cap_done = 0;	
			RC_Values[PITCH].OnDuty = TIM_GetCapture1(TIM1);		// 读取TIM的CNT
			TIM_OC1PolarityConfig(TIM1, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM1,0);									// CNT=0
			RC_Values[PITCH].cap_done = 1;							// 标记捕获到了上升沿
			TIM_OC1PolarityConfig(TIM1, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}
	}
	if (TIM_GetITStatus(TIM1, TIM_IT_CC2) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_CC2); 					// 清除中断标志位
		if (RC_Values[ROLL].cap_done)								// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[ROLL].cap_done = 0;	
			RC_Values[ROLL].OnDuty = TIM_GetCapture2(TIM1);			// 读取TIM的CNT
			TIM_OC2PolarityConfig(TIM1, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM1,0);									// CNT=0
			RC_Values[ROLL].cap_done = 1;							// 标记捕获到了上升沿
			TIM_OC2PolarityConfig(TIM1, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}
	}
	if (TIM_GetITStatus(TIM1, TIM_IT_CC3) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_CC3); 					// 清除中断标志位
		if (RC_Values[YAW].cap_done)								// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[YAW].cap_done = 0;	
			RC_Values[YAW].OnDuty = TIM_GetCapture3(TIM1);			// 读取TIM的CNT
			TIM_OC3PolarityConfig(TIM1, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM1,0);									// CNT=0
			RC_Values[YAW].cap_done = 1;							// 标记捕获到了上升沿
			TIM_OC3PolarityConfig(TIM1, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}
	}
	if (TIM_GetITStatus(TIM1, TIM_IT_CC4) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_CC4); 					// 清除中断标志位
		if (RC_Values[THROTTLE].cap_done)							// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[THROTTLE].cap_done = 0;	
			RC_Values[THROTTLE].OnDuty = TIM_GetCapture4(TIM1);		// 读取TIM的CNT
			TIM_OC4PolarityConfig(TIM1, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM1,0);									// CNT=0
			RC_Values[THROTTLE].cap_done = 1;						// 标记捕获到了上升沿
			TIM_OC4PolarityConfig(TIM1, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}
	}
	
    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}

void  BSP_IntHandlerTIM2               (void)  { BSP_IntHandler(BSP_INT_ID_TIM2);                }
void  BSP_IntHandlerTIM3               (void)  { BSP_IntHandler(BSP_INT_ID_TIM3);                }
void  BSP_IntHandlerTIM4               (void)  { BSP_IntHandler(BSP_INT_ID_TIM4);                }
void  BSP_IntHandlerI2C1_EV            (void)  { BSP_IntHandler(BSP_INT_ID_I2C1_EV);             }
void  BSP_IntHandlerI2C1_ER            (void)  { BSP_IntHandler(BSP_INT_ID_I2C1_ER);             }
void  BSP_IntHandlerI2C2_EV            (void)  { BSP_IntHandler(BSP_INT_ID_I2C2_EV);             }
void  BSP_IntHandlerI2C2_ER            (void)  { BSP_IntHandler(BSP_INT_ID_I2C2_ER);             }
void  BSP_IntHandlerSPI1               (void)  { BSP_IntHandler(BSP_INT_ID_SPI1);                }
void  BSP_IntHandlerSPI2               (void)  { BSP_IntHandler(BSP_INT_ID_SPI2);                }
void  BSP_IntHandlerUSART1             (void)  { BSP_IntHandler(BSP_INT_ID_USART1);              }
void  BSP_IntHandlerUSART2             (void)  { BSP_IntHandler(BSP_INT_ID_USART2);              }
void  BSP_IntHandlerUSART3             (void)  { BSP_IntHandler(BSP_INT_ID_USART3);              }
void  BSP_IntHandlerEXTI15_10          (void)  { BSP_IntHandler(BSP_INT_ID_EXTI15_10);           }
void  BSP_IntHandlerRTCAlarm           (void)  { BSP_IntHandler(BSP_INT_ID_RTC_ALARM);           }
void  BSP_IntHandlerOTG_FS_WKUP        (void)  { BSP_IntHandler(BSP_INT_ID_OTG_FS_WKUP);         }
void  BSP_IntHandlerTIM8_BRK_TIM12     (void)  { BSP_IntHandler(BSP_INT_ID_TIM8_BRK_TIM12);      }
void  BSP_IntHandlerTIM8_UP_TIM13      (void)  { BSP_IntHandler(BSP_INT_ID_TIM8_UP_TIM13);       }
void  BSP_IntHandlerTIM8_TRG_COM_TIM14 (void)  { BSP_IntHandler(BSP_INT_ID_TIM8_TRG_COM_TIM14);  }

/*****************************************
函数名:	void  BSP_IntHandlerTIM8_CC (void)
说明:	TIM8捕获中断
入口:	无
出口:	无
备注:	用于捕获RC遥控器的PPM信号输入
		CH1-->RC_Aux1
		CH2-->RC_Aux2
		CH3-->RC_Aux3
		CH4-->RC_Aux4
*****************************************/
void  BSP_IntHandlerTIM8_CC (void)
{
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();
	
	if (TIM_GetITStatus(TIM8, TIM_IT_CC1) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM8, TIM_IT_CC1); 					// 清除中断标志位
		if (RC_Values[AUX1].cap_done)								// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[AUX1].cap_done = 0;	
			RC_Values[AUX1].OnDuty = TIM_GetCapture1(TIM8);			// 读取TIM的CNT
			TIM_OC1PolarityConfig(TIM8, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM8,0);									// CNT=0
			RC_Values[AUX1].cap_done = 1;							// 标记捕获到了上升沿
			TIM_OC1PolarityConfig(TIM8, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}
	}
	if (TIM_GetITStatus(TIM8, TIM_IT_CC2) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM8, TIM_IT_CC2); 					// 清除中断标志位
		if (RC_Values[AUX2].cap_done)								// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[AUX2].cap_done = 0;	
			RC_Values[AUX2].OnDuty = TIM_GetCapture2(TIM8);			// 读取TIM的CNT
			TIM_OC2PolarityConfig(TIM8, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM8,0);									// CNT=0
			RC_Values[AUX2].cap_done = 1;							// 标记捕获到了上升沿
			TIM_OC2PolarityConfig(TIM8, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}
	}	
	if (TIM_GetITStatus(TIM8, TIM_IT_CC3) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM8, TIM_IT_CC3); 					// 清除中断标志位
		if (RC_Values[AUX3].cap_done)								// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[AUX3].cap_done = 0;	
			RC_Values[AUX3].OnDuty = TIM_GetCapture3(TIM8);			// 读取TIM的CNT
			TIM_OC3PolarityConfig(TIM8, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM8,0);									// CNT=0
			RC_Values[AUX3].cap_done = 1;							// 标记捕获到了上升沿
			TIM_OC3PolarityConfig(TIM8, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}		
	}
	if (TIM_GetITStatus(TIM8, TIM_IT_CC4) != RESET)					// 捕获到脉冲信号
	{
		TIM_ClearITPendingBit(TIM8, TIM_IT_CC4); 					// 清除中断标志位	
		if (RC_Values[AUX4].cap_done)								// 判断上一次是否捕获到上升沿,如果是,说明本次捕获到下降沿,完成一次捕获
		{
			RC_Values[AUX4].cap_done = 0;	
			RC_Values[AUX4].OnDuty = TIM_GetCapture4(TIM8);			// 读取TIM的CNT
			TIM_OC4PolarityConfig(TIM8, TIM_ICPolarity_Rising); 	// 重新设置为上升沿捕获
		}
		else  														// 捕获到上升沿,重置定时器
		{
			TIM_SetCounter(TIM8,0);									// CNT=0
			RC_Values[AUX4].cap_done = 1;							// 标记捕获到了上升沿
			TIM_OC4PolarityConfig(TIM8, TIM_ICPolarity_Falling);	// 设置为下降沿捕获
		}
	}
	
    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}

void  BSP_IntHandlerDMA1_STREAM7       (void)  { BSP_IntHandler(BSP_INT_ID_DMA1_STREAM7);        }
void  BSP_IntHandlerFSMC               (void)  { BSP_IntHandler(BSP_INT_ID_FSMC);                }
void  BSP_IntHandlerSDIO               (void)  { BSP_IntHandler(BSP_INT_ID_SDIO);                }
void  BSP_IntHandlerTIM5               (void)  { BSP_IntHandler(BSP_INT_ID_TIM5);                }
void  BSP_IntHandlerSPI3               (void)  { BSP_IntHandler(BSP_INT_ID_SPI3);                }
void  BSP_IntHandlerUSART4             (void)  { BSP_IntHandler(BSP_INT_ID_USART4);              }
void  BSP_IntHandlerUSART5             (void)  { BSP_IntHandler(BSP_INT_ID_USART5);              }
void  BSP_IntHandlerTIM6_DAC           (void)  { BSP_IntHandler(BSP_INT_ID_TIM6_DAC);            }
void  BSP_IntHandlerTIM7               (void)  { BSP_IntHandler(BSP_INT_ID_TIM7);                }
void  BSP_IntHandlerDMA2_CH0           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH0);            }
void  BSP_IntHandlerDMA2_CH1           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH1);            }

#if defined(USART1_DEBUG)
/************************************************
函数名:	void  BSP_IntHandlerDMA2_CH2 (void)
说明:	DMA2_Stream2中断
入口:	无
出口:	无
备注:	通过USART1(无线模块),利用DMA接收一次数据
		接收完成,清除传输完成标志
		开启下一次接收
*************************************************/
void  BSP_IntHandlerDMA2_CH2 (void)
{
	OS_ERR err;
	
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();
	
	if (DMA_GetITStatus(DMA2_Stream2, DMA_IT_TCIF2))
	{
		DMA_ClearFlag(DMA2_Stream2, DMA_FLAG_TCIF2);		// 清除DMA接收完成标志
		DMA_ClearITPendingBit(DMA2_Stream2, DMA_IT_TCIF2);	// 清楚DMA传输完成中断标志
		/* 发布任务信号量 */
		// USART1数据包解析
		OSTaskSemPost((OS_TCB	*)&WirelessRxTCB,		// 目标任务的控制块TCB
					  (OS_OPT	 )OS_OPT_POST_NONE, 	// 选项
					  (OS_ERR	*)&err);				// 返回错误代码
		DMA_Cmd(DMA2_Stream2, ENABLE);					// 再次使能USART1的接收
	}
	
    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}
#else

void  BSP_IntHandlerDMA2_CH2           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH2);            }

#endif

void  BSP_IntHandlerDMA2_CH3           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH3);            }
void  BSP_IntHandlerDMA2_CH4           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH4);            }
void  BSP_IntHandlerETH                (void)  { BSP_IntHandler(BSP_INT_ID_ETH);                 }
void  BSP_IntHandlerETHWakeup          (void)  { BSP_IntHandler(BSP_INT_ID_ETH_WKUP);            }
void  BSP_IntHandlerCAN2_TX            (void)  { BSP_IntHandler(BSP_INT_ID_CAN2_TX);             }
void  BSP_IntHandlerCAN2_RX0           (void)  { BSP_IntHandler(BSP_INT_ID_CAN2_RX0);            }
void  BSP_IntHandlerCAN2_RX1           (void)  { BSP_IntHandler(BSP_INT_ID_CAN2_RX1);            }
void  BSP_IntHandlerCAN2_SCE           (void)  { BSP_IntHandler(BSP_INT_ID_CAN2_SCE);            }
void  BSP_IntHandlerOTG_FS             (void)  { BSP_IntHandler(BSP_INT_ID_OTG_FS);              }
void  BSP_IntHandlerDMA2_CH5           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH5);            }
void  BSP_IntHandlerDMA2_CH6           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH6);            }

#if defined(USART1_DEBUG)
/************************************************
函数名:	void  BSP_IntHandlerDMA2_CH7 (void)
说明:	DMA2_Stream7中断
入口:	无
出口:	无
备注:	通过USART1(无线模块),利用DMA发送一次数据
		发送完成,清除传输完成标志
************************************************/
void  BSP_IntHandlerDMA2_CH7 (void)
{
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();
	
	if (DMA_GetITStatus(DMA2_Stream7, DMA_IT_TCIF7))
	{
		DMA_ClearFlag(DMA2_Stream7, DMA_FLAG_TCIF7);		// 清除DMA发送完成标志
		DMA_ClearITPendingBit(DMA2_Stream7, DMA_IT_TCIF7);	// 清楚DMA传输完成中断标志
	}
	
    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}
#else

void  BSP_IntHandlerDMA2_CH7           (void)  { BSP_IntHandler(BSP_INT_ID_DMA2_CH7);            }

#endif

void  BSP_IntHandlerUSART6             (void)  { BSP_IntHandler(BSP_INT_ID_USART6);              }
void  BSP_IntHandlerI2C3_EV            (void)  { BSP_IntHandler(BSP_INT_ID_I2C3_EV);             }
void  BSP_IntHandlerI2C3_ER            (void)  { BSP_IntHandler(BSP_INT_ID_I2C3_ER);             }
void  BSP_IntHandlerOTG_HS_EP1_OUT     (void)  { BSP_IntHandler(BSP_INT_ID_OTG_HS_EP1_OUT);      }
void  BSP_IntHandlerOTG_HS_EP1_IN      (void)  { BSP_IntHandler(BSP_INT_ID_OTG_HS_EP1_IN);       }
void  BSP_IntHandlerOTG_HS_WKUP        (void)  { BSP_IntHandler(BSP_INT_ID_OTG_HS_WKUP);         }
void  BSP_IntHandlerOTG_HS             (void)  { BSP_IntHandler(BSP_INT_ID_OTG_HS);              }
void  BSP_IntHandlerDCMI               (void)  { BSP_IntHandler(BSP_INT_ID_DCMI);                }
void  BSP_IntHandlerCRYP               (void)  { BSP_IntHandler(BSP_INT_ID_CRYP);                }
void  BSP_IntHandlerHASH_RNG           (void)  { BSP_IntHandler(BSP_INT_ID_HASH_RNG);            }
void  BSP_IntHandlerFPU                (void)  { BSP_IntHandler(BSP_INT_ID_FPU);                 }
void  BSP_IntHandlerUART7              (void)  { BSP_IntHandler(BSP_INT_ID_UART7);               }
void  BSP_IntHandlerUART8              (void)  { BSP_IntHandler(BSP_INT_ID_UART8);               }
void  BSP_IntHandlerSPI4               (void)  { BSP_IntHandler(BSP_INT_ID_SPI4);                }
void  BSP_IntHandlerSPI5               (void)  { BSP_IntHandler(BSP_INT_ID_SPI5);                }
void  BSP_IntHandlerSPI6               (void)  { BSP_IntHandler(BSP_INT_ID_SPI6);                }
void  BSP_IntHandlerSAI1               (void)  { BSP_IntHandler(BSP_INT_ID_SAI1);                }
void  BSP_IntHandlerLTDC               (void)  { BSP_IntHandler(BSP_INT_ID_LTDC);                }
void  BSP_IntHandlerLTDC_ER            (void)  { BSP_IntHandler(BSP_INT_ID_LTDC_ER);             }
void  BSP_IntHandlerDMA2D              (void)  { BSP_IntHandler(BSP_INT_ID_DMA2D);               }


/*
*********************************************************************************************************
*********************************************************************************************************
*                                           LOCAL FUNCTIONS
*********************************************************************************************************
*********************************************************************************************************
*/

/*
*********************************************************************************************************
*                                          BSP_IntHandler()
*
* Description : Central interrupt handler.
*
* Argument(s) : int_id          Interrupt that will be handled.
*
* Return(s)   : none.
*
* Caller(s)   : ISR handlers.
*
* Note(s)     : none.
*********************************************************************************************************
*/

static  void  BSP_IntHandler (CPU_DATA  int_id)
{
    CPU_FNCT_VOID  isr;
    CPU_SR_ALLOC();


    CPU_CRITICAL_ENTER();                                       /* Tell the OS that we are starting an ISR            */

    OSIntEnter();

    CPU_CRITICAL_EXIT();

    if (int_id < BSP_INT_SRC_NBR) {
        isr = BSP_IntVectTbl[int_id];
        if (isr != (CPU_FNCT_VOID)0) {
            isr();
        }
    }

    OSIntExit();                                                /* Tell the OS that we are leaving the ISR            */
}


/*
*********************************************************************************************************
*                                        BSP_IntHandlerDummy()
*
* Description : Dummy interrupt handler.
*
* Argument(s) : none.
*
* Return(s)   : none.
*
* Caller(s)   : BSP_IntHandler().
*
* Note(s)     : none.
*********************************************************************************************************
*/

static  void  BSP_IntHandlerDummy (void)
{

}
