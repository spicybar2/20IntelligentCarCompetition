#include "headfile.h"


void IMU_display()
{
    ips114_showstr(0, 0, "acc.x=");
		ips114_showstr(0, 1, "acc.y=");
		ips114_showstr(0, 2, "acc.z=");
		ips114_showstr(0, 3, "gyro.x=");
		ips114_showstr(0, 4, "gyro.y=");
		ips114_showstr(0, 5, "gyro.z=");
		ips114_showint16(6*10, 0, imu660ra_acc_x);
		ips114_showint16(6*10, 1, imu660ra_acc_y);
		ips114_showint16(6*10, 2, imu660ra_acc_z);
		ips114_showint16(6*10, 3, imu660ra_gyro_x);
		ips114_showint16(6*10, 4, imu660ra_gyro_y);
		ips114_showint16(6*10, 5, imu660ra_gyro_z);
}


// 函数简介     PIT 的中断处理函数 这个函数将在 PIT 对应的定时器中断调用 详见 isr.c
// 参数说明     void
// 返回参数     void
// 使用示例     pit_hanlder();
//void pit_callback(void)
//{
//	imu660ra_get_acc(); 		//获取加速度数据
//	imu660ra_get_gyro();    	//获取陀螺仪数据
//}



	// 定时器周期中断，需要在最后初始化。
	// 打开定时器周期中断，5ms执行一次
//	pit_timer_ms(TIM_4, 5);//放在主函数的循环外  
