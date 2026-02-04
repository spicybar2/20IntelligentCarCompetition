///*********************************************************************************************************************
// * COPYRIGHT NOTICE
// * Copyright (c) 2020,逐飞科技
// * All rights reserved.
// * 技术讨论QQ群：一群：179029047(已满)  二群：244861897(已满)  三群：824575535
// *
// * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
// * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
// *
// * @file       		isr
// * @company	   		成都逐飞科技有限公司
// * @author     		逐飞科技(QQ790875685)
// * @version    		查看doc内version文件 版本说明
// * @Software 			MDK FOR C251 V5.60
// * @Target core		STC32G12K128
// * @Taobao   			https://seekfree.taobao.com/
// * @date       		2020-4-14
// ********************************************************************************************************************/
#include "headfile.h"


//UART1中断
void UART1_Isr() interrupt 4
{
    uint8 res;
	static uint8 dwon_count;
    if(UART1_GET_TX_FLAG)
    {
        UART1_CLEAR_TX_FLAG;
        busy[1] = 0;
    }
    if(UART1_GET_RX_FLAG)
    {
        UART1_CLEAR_RX_FLAG;
        res = SBUF;
        //程序自动下载
        if(res == 0x7F)
        {
            if(dwon_count++ > 20)
                IAP_CONTR = 0x60;
        }
        else
        {
            dwon_count = 0;
        }
    }
}

//UART2中断
void UART2_Isr() interrupt 8
{
    if(UART2_GET_TX_FLAG)
	{
        UART2_CLEAR_TX_FLAG;
		busy[2] = 0;
	}
    if(UART2_GET_RX_FLAG)
	{
        UART2_CLEAR_RX_FLAG;
		//接收数据寄存器为：S2BUF
		gps_uart_callback(S2BUF);
	}
}


//UART3中断
void UART3_Isr() interrupt 17
{
    if(UART3_GET_TX_FLAG)
	{
        UART3_CLEAR_TX_FLAG;
		busy[3] = 0;
	}
    if(UART3_GET_RX_FLAG)
	{
        UART3_CLEAR_RX_FLAG;
		//接收数据寄存器为：S3BUF

	}
}


//UART4中断
void UART4_Isr() interrupt 18
{
    if(UART4_GET_TX_FLAG)
	{
        UART4_CLEAR_TX_FLAG;
		busy[4] = 0;
	}
    if(UART4_GET_RX_FLAG)
	{
        UART4_CLEAR_RX_FLAG;

		//接收数据寄存器为：S4BUF;
		if(wireless_module_uart_handler != NULL)
		{
			// 该函数为函数指针
			// 再初始化无线模块的时候，设置该函数地址
			wireless_module_uart_handler(S4BUF);
		}
	}
}

#define LED P52
void INT0_Isr() interrupt 0
{
	LED = 0;	//点亮LED
}
void INT1_Isr() interrupt 2
{

}
void INT2_Isr() interrupt 10
{
	INT2_CLEAR_FLAG;  //清除中断标志
}
void INT3_Isr() interrupt 11
{
	INT3_CLEAR_FLAG;  //清除中断标志
}

void INT4_Isr() interrupt 16
{
	INT4_CLEAR_FLAG;  //清除中断标志
}

void TM0_Isr() interrupt 1
{

}
//void TM1_Isr() interrupt 3
//{

//}
//void TM2_Isr() interrupt 12
//{
//	
//	TIM2_CLEAR_FLAG;  //清除中断标志
//	
//}
void TM3_Isr() interrupt 19
{
	TIM3_CLEAR_FLAG; //清除中断标志
	
}

void TM4_Isr() interrupt 20
{
	TIM4_CLEAR_FLAG; //清除中断标志
	ccd_collect();	 //CCD采集数据

}
/****************用户代码******************/
extern float  L1_Adc,L2_Adc,L3_Adc,L4_Adc,	M_Adc; //电感值
extern float distance_L,distance_R,distance_enter;
extern int16 BASE_SPEED;
extern float battery_voltage;     //电池电压

// 标志位 变量定义
uint16 in_island_cnt,out_island_cnt;    //出入环岛计数，检测到环岛一段时间后再置标志位

enum {RING_IDLE, //没检测到环岛
RING_ENTERING,   //检测到环岛 正在进入
RING_INSIDE,     //环岛中
RING_EXITING     //检测到出岛点  准备出岛
} ring_state = RING_IDLE;  // 环岛状态机

enum {
    SYS_IDLE,        // 待机状态
    OPEN_LOOP_MOVE,  // 开环右前移动
    TRACKING         // 电磁循迹模式
} sys_state = SYS_IDLE;//无线充电状态机

enum {NORMAL, //直线
RIGHT_ANGLE, 	//右直角
LEFT_ANGLE, 	//左直角
J_ANGLE				//几字弯道降速点
} state=NORMAL;//直角 几字弯道状态机
void TM1_Isr() interrupt 3
{

	TIM1_CLEAR_FLAG;  //清除中断标志
	Battery();			
	ADC_Final_Read_Deal();
	encoderValue_get();
		/**** 检测电压后进入赛道 *****/
//		if(battery_voltage>=12)
//		{
//	sys_state=OPEN_LOOP_MOVE;
////			BEEP_ON();
//		}		
//		else	if(	sys_state==OPEN_LOOP_MOVE)
//		{
//			Battery_Control();
//		}
//		else	if(L1_Adc>20&&L4_Adc>20)//检测到电感
//		{
//			sys_state=TRACKING;
//						BEEP_OFF();

//		}
		/**** 检测电压后进入赛道 *****/
	//紧急停车
	
		 if( L1_Adc<2&&L2_Adc<2&&L3_Adc<3&&L4_Adc<2)  //检测环岛
		{
BASE_SPEED=0;
		}
	
	
	
	
						/***** 环岛标志位 *****/
	 if( M_Adc>90&&L2_Adc<10&&L3_Adc>25&&ring_state==RING_IDLE&&state==NORMAL
		 ||M_Adc>70&&L2_Adc<20&&L3_Adc>45&&ring_state==RING_IDLE&&state==NORMAL
		 ||M_Adc>70&&L2_Adc<20&&L3_Adc>45&&L4_Adc>99&&ring_state==RING_IDLE&&state==NORMAL
	 	 ||M_Adc>80&&L2_Adc<30&&L3_Adc>50&&ring_state==RING_IDLE&&state==NORMAL)  //检测环岛
		{
     ring_state = RING_ENTERING;
		}	
		
		else if(L3_Adc>=90&&L2_Adc>=90&&ring_state==RING_INSIDE
											||L2_Adc>=80&&ring_state==RING_INSIDE
											||L3_Adc>=80&&ring_state==RING_INSIDE) //检测准备出岛                             
	  {
		 ring_state=RING_EXITING;
	  }		
						/***** 环岛标志位 *****/
	
	
								/**** 直角标志位 *****/
		else if(L1_Adc<50&& L4_Adc<50&&L2_Adc<50&&L3_Adc>50)//右直角标志位
			{
	state = RIGHT_ANGLE;   //右直角标志位
			}
		else if(L1_Adc<50&& L4_Adc<50&&L2_Adc>50&&L3_Adc<50)//左直角标志位
			{
	state = LEFT_ANGLE;   //左直角标志位
			}
							/**** 直角标志位 *****/
			
			
			
						/**** 几字弯道标志位 *****/
//	else	if(L1_Adc<30&& L4_Adc>70&&L2_Adc<30&&L3_Adc<15&&state==NORMAL)//几字弯道标志位
//			{
//	state = J_ANGLE;   //几字弯道标志位
//			}	
						/**** 几字弯道标志位 *****/
//			
			

			
		
		

						/***** 环岛处理 *****/

		else if(ring_state == RING_ENTERING) // 已经检测到环岛
					{  
            // 累计编码差值判断退出条件
						if(M_Adc<50) 
							{
            ring_state = RING_INSIDE;

							}
						else
							{
							INIsland_Control();//启用强制差速
							LED_ON();

							}
					}


		else if(ring_state == RING_INSIDE)//环岛内恢复PID控制
		{
        CascadeControl();
        BASE_SPEED = 120;  // 保持原低速
				 LED_OFF();  		

		}	


		else if(ring_state==RING_EXITING)
		{
			
				if(L1_Adc<80&&L4_Adc<90&&L2_Adc<60&&L3_Adc<60
				 ||L1_Adc>50&&L4_Adc>80&&L2_Adc<40&&L3_Adc>50) 
									{
				ring_state = RING_IDLE;//完全出环
				LED_OFF();  // 触发蜂鸣提示		
										
									}
				else
				{
									 LED_ON();  		
							OUTland_Control();
        BASE_SPEED = 120;  // 保持原低速

				
				}
		}			
					/***** 环岛处理 *****/		
			
			
		
								/**** 直角处理 *****/

		if(state==RIGHT_ANGLE&&ring_state == RING_IDLE)  //进入右直角  
		{
					if( L3_Adc<40&&L2_Adc<40)//出直角弯
						{
					state = NORMAL;   //直角标志位
					LED_OFF();
						}
			else
			{
    	//出直角前
		  LED_ON();
			rightangle_Control();
			}
		}
   
			else if(state==LEFT_ANGLE&&ring_state == RING_IDLE)  //进入左直角  
			{
					if( L3_Adc<40&&L2_Adc<40)//出直角弯
						{
					state = NORMAL;   //直角标志位
					LED_OFF();
						}
			else
						{
    	//出直角前
		  LED_ON();
			leftangle_Control();
						}
			}
	        /**** 直角处理 *****/
		
		
		     /**** 几字弯道处理 *****/
				else if(state==J_ANGLE&&ring_state == RING_IDLE)  //即将进入几字弯道  
			{
						  BASE_SPEED=110;	
					    CascadeControl();
		          LED_ON();

          	if( L1_Adc>50&&L4_Adc>50)//出几字弯道
						{
						state=NORMAL;	
		            LED_OFF();

						}
			}
		     /**** 几字弯道处理 *****/

				

			
							/*****  PD ****/
	 else if(state == NORMAL && ring_state == RING_IDLE)
	{
	CascadeControl();
  BASE_SPEED=120;	
	LED_OFF();
	}
							/*****  PD ****/

}



void TM2_Isr() interrupt 12 //LED以及蜂鸣器
{

	TIM2_CLEAR_FLAG;  //清除中断标志
	encoderDistance_get();
	if((distance_enter) > 3000) 
	{
	   ctimer_count_clean(SPEEDL_PLUSE);
		 ctimer_count_clean(SPEEDR_PLUSE);
	}
}
/****************用户代码******************/






//void  INT0_Isr()  interrupt 0;
//void  TM0_Isr()   interrupt 1;
//void  INT1_Isr()  interrupt 2;
//void  TM1_Isr()   interrupt 3;
//void  UART1_Isr() interrupt 4;
//void  ADC_Isr()   interrupt 5;
//void  LVD_Isr()   interrupt 6;
//void  PCA_Isr()   interrupt 7;
//void  UART2_Isr() interrupt 8;
//void  SPI_Isr()   interrupt 9;
//void  INT2_Isr()  interrupt 10;
//void  INT3_Isr()  interrupt 11;
//void  TM2_Isr()   interrupt 12;
//void  INT4_Isr()  interrupt 16;
//void  UART3_Isr() interrupt 17;
//void  UART4_Isr() interrupt 18;
//void  TM3_Isr()   interrupt 19;
//void  TM4_Isr()   interrupt 20;
//void  CMP_Isr()   interrupt 21;
//void  I2C_Isr()   interrupt 24;
//void  USB_Isr()   interrupt 25;
//void  PWM1_Isr()  interrupt 26;
//void  PWM2_Isr()  interrupt 27;