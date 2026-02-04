/*********************************************************************************************************************
 * COPYRIGHT NOTICE
 * Copyright (c) 2020,逐飞科技
 * All rights reserved.
 * 技术讨论QQ群：一群：179029047(已满)  二群：244861897(已满)  三群：824575535
 *
 * 以下所有内容版权均属逐飞科技所有，未经允许不得用于商业用途，
 * 欢迎各位使用并传播本程序，修改内容时必须保留逐飞科技的版权声明。
 *
 * @file       		main
 * @company	   		成都逐飞科技有限公司
 * @author     		逐飞科技(QQ790875685)
 * @version    		查看doc内version文件 版本说明
 * @Software 		MDK FOR C251 V5.60
 * @Target core		STC32G12K128
 * @Taobao   		https://seekfree.taobao.com/
 * @date       		2020-12-18
 ********************************************************************************************************************/

#include "headfile.h"

/*
 * 系统频率，可查看board.h中的 FOSC 宏定义修改。
 * board.h文件中FOSC的值设置为0,则程序自动设置系统频率为33.1776MHZ
 * 在board_init中,已经将P54引脚设置为复位
 * 如果需要使用P54引脚,可以在board.c文件中的board_init()函数中删除SET_P54_RESRT即可
 */


void main()
{	
	DisableGlobalIRQ();								//关闭总中断
	sys_clk = 35000000; 							//初始化内核频率

	board_init();			// 初始化寄存器,勿删除此句代码。
	delay_init();
	// 此处编写用户代码(例如：外设初始化代码等)
				LED_OFF();
//        KEY_init();
//	      servo_init();
	      encoder_init();
	      Motor_init();
	      ips114_init();//初始化1.14寸IPS屏幕
				ADC_allinit();//ADC初始化
//	       imu660ra_init();
					BEEP_OFF();
/**********************初始化代码***************************    */
	
	

//pwm_init(PWM0_P00, 100, 5000); 初始化PWM0使用引脚P0.0  输出PWM频率100HZ   占空比为百分之 5000/PWM_DUTY_MAX*100

//	 定时器周期中断，需要在最后初始化。
//	 打开定时器周期中断，5ms执行一次
//pit_timer_ms(TIM_3,50);
pit_timer_ms(TIM_1,4);	//5ms执行PID定时器1中断
//pit_timer_ms(TIM_2,1);	//4ms执行定时器2中断

EnableGlobalIRQ();				//开启总中断
	


    while(1){


			/*******************调试******************/
											ADC_display();
			/*******************调试******************/	
				
		}
}
//void pit_callback(void)
//{
//	imu660ra_get_acc(); 		//获取加速度数据
//	imu660ra_get_gyro();    	//获取陀螺仪数据
//}
