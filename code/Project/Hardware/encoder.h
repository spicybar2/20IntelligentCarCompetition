#ifndef __ENCODER_H_
#define __ENCODER_H_
#include "headfile.h"
#define SPEEDL_DIR     P35
#define SPEEDR_DIR     P53
//定义脉冲引脚
#define SPEEDL_PLUSE   CTIM0_P34
#define SPEEDR_PLUSE   CTIM3_P04
void encoder_init(void);
void Get_WheelVelocity_From_Encoders(int encoder_left, int encoder_right);
void encoderValue_get(void);
void encoderDistance_get(void);//路程计算   没清计数器

#endif