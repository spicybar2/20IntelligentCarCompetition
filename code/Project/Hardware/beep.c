#include "headfile.h"

void BEEP_ON()
{    // 配置P5.2为推挽输出模式
gpio_mode(P6_7,GPO_PP);	//将P6.7设置为推挽输出
}
void BEEP_OFF()
{    // 配置P5.2为推挽输出模式
gpio_mode(P6_7,GPO_PP);	//将P6.7设置为推挽输出
P67=0;
}
