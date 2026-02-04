#include "headfile.h"

void servo_init()
{
pwm_init(PWMB_CH1_P74,50,1200);//初始io和信号线 输出PWM频率50HZ
}

void servo_set_angle(float angle) //角度设置
{
uint16 duty;
duty=((angle/18)+2.5)*100;


	if(duty>1250)
	{duty=1250;
	}
  if(duty<=250)
	{duty=250;
	}
pwm_duty(PWMB_CH1_P74,duty);//设定duty值  占空比为百分之 a/PWM_DUTY_MAX*100
 // uint16 angle = ((duty/100)-2.5)*1.8;// 2.5-12.5  =  0°-180°0.1个占空比对应1.8°
}
