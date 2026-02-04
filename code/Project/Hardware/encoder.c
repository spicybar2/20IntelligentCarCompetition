#include "headfile.h"

int16 templ_pluse = 0;
int16 tempr_pluse = 0;
float distance_L=0,distance_R=0,distance_enter=0;
float velocity_left=0,velocity_right=0;
void encoder_init(void)
{

	ctimer_count_init(SPEEDL_PLUSE);	//初始化定时器0作为外部计数
	ctimer_count_init(SPEEDR_PLUSE);	//初始化定时器3作为外部计数
}

//读编码器数据   1圈2048个脉冲 一个脉冲走0.0076CM  轮胎尺寸：直径4.95CM   车轮宽度1.8CM   周长：15.55CM
void encoderValue_get()
{
        //读取采集到的编码器脉冲数
    templ_pluse = ctimer_count_read(SPEEDL_PLUSE);
		tempr_pluse = ctimer_count_read(SPEEDR_PLUSE);

        //计数器清零
     ctimer_count_clean(SPEEDL_PLUSE);
		 ctimer_count_clean(SPEEDR_PLUSE);

        //采集方向信息
        if(0 == SPEEDL_DIR)    
        {
            templ_pluse = -templ_pluse;
        }

		if(1 == SPEEDR_DIR)    
        {
            tempr_pluse = -tempr_pluse;
        }
  
Get_WheelVelocity_From_Encoders(templ_pluse,tempr_pluse);
}
void encoderDistance_get()//路程计算   没清计数器
{   //读取采集到的编码器脉冲数
    templ_pluse = ctimer_count_read(SPEEDL_PLUSE);
		tempr_pluse = ctimer_count_read(SPEEDR_PLUSE);
        //采集方向信息
        if(0 == SPEEDL_DIR)    
        {
            templ_pluse = -templ_pluse;
        }
		if(1 == SPEEDR_DIR)    
        {
            tempr_pluse = -tempr_pluse;
        }
	  distance_L	= templ_pluse;
		distance_R	= tempr_pluse;
		distance_enter = (distance_L + distance_R) / 2; // 记录初始编码器值

}




void Get_WheelVelocity_From_Encoders(int encoder_left, int encoder_right)
{ 	

    // 计算每个脉冲对应的距离（单位：厘米/脉冲）
float	Distance= 3.14159*4.95/2048;//单位是CM	

    // 计算左右轮线速度（单位：厘米/秒）
  velocity_left = (encoder_left * Distance / 0.005) ;  // 左轮速度（cm/s）
  velocity_right =(encoder_right *Distance / 0.005) ;  // 右轮速度（cm/s）

}

