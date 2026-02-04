#include "headfile.h"


//#define KP 1  // 比例系数
//#define KD 0.1  // 微分系数

extern long  L1_Adc,L2_Adc,L3_Adc,L4_Adc; //电感值
extern float AD_Bias4;//为发送的电感值
extern uint8 Straight_Angle_flag;    //直角标志
extern float velocity_left,velocity_right;//为发送的速度
extern float distance_L,distance_R,distance_enter;
extern float K;//电压下降时的动态补偿系数

float previous_error = 0.0;//上一次的误差
float integral = 0.0;
float target_position =0;//期望值  在电磁线中间
int16 BASE_SPEED;
float center_position;//实际值
float Variation;//施加到两边车轮的值
float pwm_L,pwm_R;
float L,R;



//float Speed_PD_Calculate(SpeedPD *spd_pd, float target, float actual) {
//    // 1. 计算增量项Δu(k)
//    float delta = 
//        (target - actual) * spd_pd->KP           // 比例项增量：KP*(e(k)-e(k-1)) 
//        + (target - 2*actual + spd_pd->last_actual) * spd_pd->KD; // 微分项增量：KD*(e(k)-2e(k-1)+e(k-2))
//    
//    // 2. 更新总输出值（增量叠加，避免积分饱和，网页6强调此优势）
//    float pwm = spd_pd->last_output + delta;
//    
//    // 3. PWM限幅保护（防止电机过载，网页8中通过max_output实现）
////    pwm = constrain(pwm, -spd_pd->max_output, spd_pd->max_output);
//    
//    // 4. 保存当前状态（为下次计算准备，参考网页7的状态更新逻辑）
////    spd_pd->last_actual = actual;  // 存储本次实际速度
////    spd_pd->last_output = pwm;     // 存储本次输出PWM
//    
//    return pwm;
//}
/************************************************************************


赛道场景       KP作用	               KP2作用                     KD作用
直道	   1.2主导微调，保持稳定	     0.05 几乎无影响	           0.5 抑制风阻或路面不平的扰动
缓弯	      1.5提供基础转向力	     0.1  辅助增强转向	         1.0平滑入弯过程
直角弯/急弯	1.5 响应初始偏差	      0.3大幅增强转向力度	        预判弯心位置，防止冲出
连续S弯	     维持基础响应	       避免过度转向	             抑制惯性摆动，稳定车身

                       ****** 调试原理 *******/

//void Bias_Turn_Control()
//{
//	//下面是设置电机目标值
//	if(Straight_Angle_flag==1)         //检测到直角
//	{
//		if(L3_Adc>L2_Adc)       //右直角
//		{
//Motor2_SetSpeed(-60);
//Motor1_SetSpeed(100);
//		}
//		else if(L3_Adc<L2_Adc)  //左直角
//		{
//Motor2_SetSpeed(100);
//Motor1_SetSpeed(-60);
//		}
//	}
//}




//float PD_Calculate(IncrementalPD *pd, float current_position) {
//    // 1. 计算增量项：Δoutput = 当前输出 - 上次输出
//	//公式：output = position * KP + abs(position) * position * KP2 
//	//+ (position - position_last) * KD + gro yz * KD2
//    float delta_output = 
//        pd->KP * (current_position - pd->last_position)          // 线性比例增量
//        + pd->KP2 * (fabs(current_position)*current_position - fabs(pd->last_position)*pd->last_position) // 非线性比例增量
//        + pd->KD * (current_position - 2 * pd->last_position);    // 微分项增量（简化二阶差分）

//    // 2. 更新总输出：output(k) = output(k-1) + Δoutput
//    float output = pd->last_output + delta_output;

//    // 3. 保存状态
//    pd->last_position = current_position;
//    pd->last_output = output;

//    return output;
//}




//从低速场景开始调试，逐步增加 KP 直至小车在直道轻微摆动但能稳定循迹
//通常KP 在 0.5~2.0 之间。
//KP → KD → KP2：先通过 KP 建立基础稳定性，
//再用 KD 抑制振荡，最后通过 KP2 优化急弯响应。
//初始值设定：KP2 通常为 KP 的 1/10~1/5（如 KP=1.5 时，KP2=0.1~0.3）
//初始值设定：KD 通常为 KP 的 0.5~2倍（如 KP=1.5 时，KD=0.8~3.0）

//void PD_Control() 
//{ //float P,P2,D;
//	float left_wheel_speed,right_wheel_speed;
//	IncrementalPD steering_pd;//定义PD结构体
//	IncrementalPD_Init(&steering_pd, 1.2, 0, 0.6);
//	
////Bias_Turn_Control();

//	
// Variation =	PD_Calculate(&steering_pd,AD_Bias4);
//     left_wheel_speed  = BASE_SPEED + Variation;
//     right_wheel_speed = BASE_SPEED - Variation;

//    // 确保速度在合理范围内
//	
//    //显示到ISP屏幕
//ips114_showint32(7*9,5 ,left_wheel_speed,4);
//ips114_showint32(7*9,6,right_wheel_speed,4);
//		ips114_showstr(0,5,"speed_L:");	
//		ips114_showstr(0,6,"speed_R:");	

//    // 发送速度到电机驱动器
//Motor1_SetSpeed(left_wheel_speed);
//Motor2_SetSpeed(right_wheel_speed);

//}


//****************位置偏差外环+角速度内环的双闭环控制***********************//
 
// 初始化位置式PID控制器
void PositionPID_Init(PositionPID *pid, float Kp, float Ki, float Kd, float max_out) 
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->max_output = max_out;
    pid->min_output = -max_out;
    pid->iSum = 0;    // 新增积分累加初始化
    pid->e_k = 0;
    pid->e_k1 = 0;
}
// 初始化增量式PID控制器
void PID_Incr_Init(SpeedPID *pid, float Kp, float Ki, float Kd, float max_out) 
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->max_output = max_out;
    pid->min_output = -max_out;
    pid->e_k = 0;
    pid->e_k1 = 0;
    pid->e_k2 = 0;
}


// 位置式PID计算函数
float PositionPID_Compute(PositionPID *pid, int target_Position, int actual_Position) 
{
    float output;
    
    // 误差计算
    pid->e_k1 = pid->e_k;  // 保存上次误差[4](@ref)
    pid->e_k = target_Position - actual_Position;
    
    // 积分项累加（带抗饱和处理）
    pid->iSum += pid->e_k;
    if(pid->iSum > pid->max_output) {
        pid->iSum = pid->max_output;  // 积分上限[5](@ref)
    } else if(pid->iSum < pid->min_output) {
        pid->iSum = pid->min_output;  // 积分下限[5](@ref)
    }
    
    // 位置式计算
    output = pid->Kp * pid->e_k + 
            pid->Ki * pid->iSum + 
            pid->Kd * (pid->e_k - pid->e_k1);
    
    // 输出限幅
    if(output > pid->max_output) {
        output = pid->max_output;
    } else if(output < pid->min_output) {
        output = pid->min_output;
    }
    
    return output;
}


// 增量式PID计算函数
float PID_Incr_Compute(SpeedPID *pid, int target_speed, int actual_speed) 
{
    float delta_output;
    
    // 误差计算
    pid->e_k2 = pid->e_k1;
    pid->e_k1 = pid->e_k;
    pid->e_k = target_speed - actual_speed;
    
    // 增量计算（采用抗积分饱和策略）
    delta_output = pid->Kp * (pid->e_k - pid->e_k1) +
                   pid->Ki * pid->e_k +
                   pid->Kd * (pid->e_k - 2*pid->e_k1 + pid->e_k2);
    
    // 输出限幅
    if(delta_output > pid->max_output) {
        delta_output = pid->max_output;
    pid->e_k = (pid->max_output - pid->Kp*(pid->e_k - pid->e_k1)) / pid->Ki;
			
			// 抗积分饱和处理[4,6](@ref)
    } else if(delta_output < pid->min_output) {
        delta_output = pid->min_output;
        pid->e_k = 0;
    }
    
    return delta_output;
}

// 串级控制初始化
void CascadePID_Init(CascadePID *cpid, //前三个为位置环  后三个为速度环
                    float pos_Kp, float pos_Ki, float pos_Kd,
                    float vel_Kp, float vel_Ki, float vel_Kd,
                    float max_vel, float max_pwm) 
{
    // 位置环初始化（输出为速度目标值）
    PositionPID_Init(&cpid->pos_pid, pos_Kp, pos_Ki, pos_Kd, max_vel);
    
    // 速度环初始化（输出为PWM占空比）
    PID_Incr_Init(&cpid->vel_pid, vel_Kp, vel_Ki, vel_Kd, max_pwm);
    
    cpid->max_vel = max_vel;
}



//典型参数范围
//控制环	Kp范围	Ki范围	Kd范围
//位置环	0.5-5.0	0.001-0.1	0.5-2.0
//速度环	50-200	1.0-20.0	10-100


float Cascade_Compute(CascadePID *cpid, 
                     int target_pos, int actual_pos,
                     int actual_vel) 
{
    // 外环位置计算
    float target_vel = PositionPID_Compute(&cpid->pos_pid, target_pos, actual_pos);
	

    // 内环速度计算
    float pwm = PID_Incr_Compute(&cpid->vel_pid, target_vel, actual_vel);
    
    return pwm;
}
//****************位置偏差外环+角速度内环的双闭环控制***********************//

//控制环    	推荐调整范围	  		特殊场景处理
//位置环Kp		0.15-0.25						弯道处提升至0.3
//位置环Kd		0.5-1.0							直道段降为0.4
//速度环Kp		0.3-0.6							负载变化时自适应
//速度环Kd		0.3-0.5							配合低通滤波器

// 串级控制主函数（定时中断调用）
void CascadeControl()
{
CascadePID cpid;
	
CascadePID_Init(&cpid, 
               0.12, 0, 0.45,    //位置环
               0.5, 0, 0.5,       //速度环
               5000, 7000);       // max_vel=15cm/周期, max_pwm=7000	

pwm_L = 	Cascade_Compute(&cpid,0,AD_Bias4,velocity_left);
pwm_R = 	Cascade_Compute(&cpid,0,AD_Bias4,velocity_right);
	
L=BASE_SPEED*K+pwm_L*K;
R=(BASE_SPEED-14)*K+pwm_R*K;//此处为车轮差速
	
if(R>187)
{R=187;}
if(L>200)//这的200是BASE_speed+PID输出值
{L=200;}
	
	Motor1_SetSpeed(L);
	Motor2_SetSpeed(R);

}

//void Battery_Control()//充满电后的强制差速
//{
//        // 强制固定差速
//					Motor1_SetSpeed();
//					Motor2_SetSpeed();
//}
void INIsland_Control()//进入环岛的强制差速
{
        // 强制固定差速
					Motor1_SetSpeed(115*K);
					Motor2_SetSpeed(55*K);
}
void OUTland_Control()//出环岛的强制差速
{
        // 强制固定差速
					Motor1_SetSpeed(115*K);
					Motor2_SetSpeed(75*K);
}
void rightangle_Control()//进入右直角的强制差速
{
        // 强制固定差速
					Motor1_SetSpeed(120*K);
					Motor2_SetSpeed(0);
}
void leftangle_Control()//进入左直角的强制差速
{
        // 强制固定差速
					Motor1_SetSpeed(0);
					Motor2_SetSpeed(120*K);
}
