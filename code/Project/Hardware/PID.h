#include "headfile.h"

#ifndef __PID_H__
#define __PID_H__
// 增量式位置环PD控制器结构体
//typedef struct {
//    float KP;        // 线性比例系数
//    float KP2;       // 非线性比例系数
//    float KD;        // 微分系数
//    float last_position;  // 上一次位置偏差
//    float last_output;    // 上一次控制输出
//} IncrementalPD;
//enum TrackType { STRAIGHT, CROSSROAD, ROUNDABOUT, L_ANGLE, S_CURVE };
// 速度式PID结构体
typedef struct {
    float Kp;          // 比例系数
    float Ki;          // 积分系数
    float Kd;          // 微分系数
    float max_output;  // 最大输出限幅
    float min_output;  // 最小输出限幅
    int   e_k;         // 当前误差
    int   e_k1;        // 前一次误差
    int   e_k2;        // 前两次误差
} SpeedPID;
// 位置式PID结构体（需新增积分项存储）
typedef struct {
    float Kp;          // 比例系数
    float Ki;          // 积分系数
    float Kd;          // 微分系数
    float max_output;  // 输出上限
    float min_output;  // 输出下限
    float iSum;        // 新增：积分项累加值[3,5](@ref)
    float e_k;         // 当前误差
    float e_k1;        // 前次误差
} PositionPID;


//串级控制器结构体
typedef struct {
    PositionPID pos_pid;  // 位置环控制器
    SpeedPID    vel_pid;   // 速度环控制器
    float       max_vel;   // 最大速度限幅
} CascadePID;


void PositionPID_Init(PositionPID *pid, float Kp, float Ki, float Kd, float max_out) ;
void PID_Incr_Init(SpeedPID *pid, float Kp, float Ki, float Kd, float max_out) ;
float PositionPID_Compute(PositionPID *pid, int target_Position, int actual_Position);
float PID_Incr_Compute(SpeedPID *pid, int target_speed, int actual_speed) ;
void CascadePID_Init(CascadePID *cpid, //前三个为位置环  后三个为速度环
                    float pos_Kp, float pos_Ki, float pos_Kd,
                    float vel_Kp, float vel_Ki, float vel_Kd,
                    float max_vel, float max_pwm) ;

float Cascade_Compute(CascadePID *cpid, 
                     int target_pos, int actual_pos,
                     int actual_vel) ;
void CascadeControl(void);
										 
void Battery_Control(void);
void INIsland_Control(void);
void OUTland_Control(void);
void rightangle_Control(void);
void leftangle_Control(void);
void Jangle_Control(void);
								 
										 
										 
//void PID_Incr_Init(SpeedPID *pid, float Kp, float Ki, float Kd, float max_out);
//float PID_Incr_Compute(SpeedPID *pid, int target_speed, int actual_speed);
// 增量式速度环PD控制器结构体
//typedef struct {
//    float KP;           // 比例系数（建议范围：50-200，参考网页6调试建议）
//    float KD;           // 微分系数（建议范围：10-50）
//    float last_actual;  // 上次实际速度值（编码器反馈）
//    float last_output;  // 上次输出值（PWM占空比）
//    float max_output;   // PWM最大输出限幅（如8000对应100%占空比）
//} SpeedPD;
//void PD_Control(void);
//void IncrementalPD_Init(IncrementalPD *pd, float kp, float kp2, float kd);
//float PD_Calculate(IncrementalPD *pd, float current_position);
//void Bias_Turn_Control(void);




#endif
