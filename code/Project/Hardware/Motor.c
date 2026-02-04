#include "headfile.h"

void Motor_init()
{
  pwm_init(PWM_1, 17000, 0); 	//初始化PWM1  使用P60引脚  初始化频率为17Khz
	pwm_init(PWM_2, 17000, 0); 	//初始化PWM2  使用P62引脚  初始化频率为17Khz
	
	gpio_mode(P6_4, GPO_PP);	// P64引脚设置为推挽输出
	gpio_mode(P6_0, GPO_PP);	// P60引脚设置为推挽输出
P64=0;
P60=0;
}

/**
  * @brief  左电机控制                
  * @param  左电机计算出来的占空比
  * @param  无
  * @retval 无       
  */
void Motor1_SetSpeed(float PWM_Left)
{

	        if(PWM_Left >= 0) //正转
        {
			DIR_1 = 0;
			pwm_duty(PWM_1, PWM_Left*10);
			
        }
				
        else         //反转
        {
			DIR_1 = 1;
			pwm_duty(PWM_1, -PWM_Left*10);		
        }
}

/**
  * @brief  右电机控制                
  * @param  右电机计算出来的PWM
  * @param  无
  * @retval 无        
  */
void Motor2_SetSpeed(float PWM_Right)
{

	        if(PWM_Right >= 0) //正转
        {
			DIR_2 = 0;
			pwm_duty(PWM_2, PWM_Right*10);
			
        }
        else         //反转
        {
			DIR_2 = 1;
			pwm_duty(PWM_2, -PWM_Right*10);		
        }
}

void Motor_go()
{
pwm_duty(PWMA_CH4P_P66,1000);
pwm_duty(PWMA_CH2P_P62,1000);
P64=0;//dir1
P60=0;
}
void right()
{
pwm_duty(PWMA_CH4P_P66,1400);
pwm_duty(PWMA_CH2P_P62,1000);
P64=0;//dir1
P60=0;
}
void left()
{
pwm_duty(PWMA_CH4P_P66,1000);
pwm_duty(PWMA_CH2P_P62,1400);
P64=0;//dir1
P60=0;
}