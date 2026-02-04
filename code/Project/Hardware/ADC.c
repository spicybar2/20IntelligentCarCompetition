#include "headfile.h"

#define L1 ADC_P00
#define L2 ADC_P01
#define L3 ADC_P05
#define L4 ADC_P06

#define BAT_VOL_PIN ADC_P15

#define FILTER_N 5 //滤波深度
#define BIAS_KP    2.8f  
#define BIAS_KD    10.0f    
  
float  L1_Adc,L2_Adc,L3_Adc,L4_Adc,M_Adc; //电感值
float  adc_deal_last[5];  //储存电感采集值 原始值2个电感  //adc_deal_last[7]
float AD_Bias1=0,AD_Bias2=0,AD_Bias4,AD_Bias_last;    //差比和算法后的偏差值
	float eleSub = 0;  // 分子
  float eleAdd = 0;  // 分母
  float eleValue = 0;  // 差比和
	float distance_b,distance_a,denominator ;
  float K=0;//电压下降时的动态补偿系数
	 
extern float Variation;
extern float pwm_L,pwm_R;
extern float velocity_left,velocity_right;
extern float distance_L,distance_R,distance_enter;

extern int16 BASE_SPEED;

extern int16 temp_left_pluse;
extern float L,R;

double Weight_H,Weight_V;

uint16 ad_result = 0;           //引脚电压
float battery_voltage = 0;     //电池电压
uint32 temp;

//定义归一化电感的阈值
#define ADC_MAX  100
#define ADC_MIN  0
int16  adc_max[4]={2860,2860,2860,2860};      //归一化电感最大值,左1-左2-右2-右1
int8  adc_min[4]={0,0,0,0};                  //归一化电感最小值,左1-左2-右2-右1

float debug_L1,debug_L2,debug_L3,debug_L4; //debug_left2,debug_left3

 	float bias = 0;           //零时保存电感偏差值
	float bias_differential = 0;   //保存电感偏差 - 上一次偏差
	float bias_speed = 0;


void Battery()//电池电压检测   battery_voltage
{
	ad_result = adc_once(BAT_VOL_PIN, ADC_12BIT);
		temp = (((uint32)ad_result * 5000) / 4096);  
	//计算出当前adc引脚的电压 
	//计算公式为 ad_result*VCC/ADC分辨率    VCC单位为mv

		  battery_voltage = temp * 0.734-0.32	;
      K = 1250 / battery_voltage; 
//根据引脚电压  和分压电阻的阻值计算电池电压 
//计算公式为   引脚电压*(R2+R3)/R3   R3为接地端电
}



void ADC_allinit()//初始化所有ADC电磁IO口
{
	  adc_init(L1,ADC_SYSclk_DIV_2);
		adc_init(L2,ADC_SYSclk_DIV_2);
		adc_init(L3,ADC_SYSclk_DIV_2);
		adc_init(L4,ADC_SYSclk_DIV_2);
	  adc_init(BAT_VOL_PIN, ADC_SYSclk_DIV_32);//电池检测

}


void ADC_display()//显示于屏幕上
{
		//在1.14IPS屏幕上显示电感

					ips114_showint32(0*0,  0, L1_Adc,4);
					ips114_showint32(10*4, 0, L2_Adc,4);
					ips114_showint32(10*8, 0, M_Adc ,4);
					ips114_showint32(10*12,0, L3_Adc,4);
					ips114_showint32(10*16,0, L4_Adc,4);
	
					ips114_showint32(0*0,  1,debug_L1,4);
					ips114_showint32(10*4, 1,debug_L2,4);
					ips114_showint32(10*8, 1,debug_L3,4);
					ips114_showint32(10*12,1,debug_L4,4);

			//在1.14IPS屏幕上显示动态权重
			    ips114_showstr  (0,    2,"Weight_H:");	
		      ips114_showfloat(7*10,2,Weight_H,2,1);
					
				  ips114_showstr  (130,    2,"Weight_V:");	
		      ips114_showfloat(20*10,2,Weight_V,2,1);
			//在1.14IPS屏幕上显示基础速度
				  ips114_showstr  (0,    3,"base_speed:");	
		      ips114_showint16(10*10,3,BASE_SPEED);			
			//在1.14IPS屏幕上显示动态位置			
					ips114_showstr  (0,    4,"position:");	
		      ips114_showint32(12*6,4,AD_Bias4,4);	
			//在1.14IPS屏幕上显示小车路程			
					ips114_showstr  (12*9,    4,"distance:");	
		      ips114_showint32(12*15,4,distance_enter,5);					
			//在1.14IPS屏幕上显示速度
						ips114_showstr(0,  5,"L:");	
		        ips114_showstr(100,5,"R:");	
			ips114_showint16(2*10,    5, velocity_left );
		  ips114_showint16(12*10,   5, velocity_right);
			//在1.14IPS屏幕上显示PID计算后施加在左右轮的pwm值
						ips114_showstr(0,    6,"pwmL:");	
						ips114_showstr(100,  6,"pwmR:");	
						ips114_showint32(5*10, 6  ,L,5);
						ips114_showint32(15*10,6  ,R,5);
			//在1.14IPS屏幕上显示电池电压
						ips114_showstr  (0,   7,"battery:");	
						ips114_showint32(6*10,7,battery_voltage,4);

}


void ADC_Final_Read_Deal()
{

	uint8 i;
	float filter_buf_L1[FILTER_N];  //左第一个电感储存数组  
	float filter_buf_L2[FILTER_N];  //右第一个电感储存数组
	float filter_buf_L3[FILTER_N]; 
	float filter_buf_L4[FILTER_N];
	//--------采样--------------
	for(i = 0; i <FILTER_N; i++)   //采值，采样5次 
	{
		filter_buf_L1[i] =adc_once(L1,ADC_12BIT);
		filter_buf_L2[i] =adc_once(L2,ADC_12BIT);  
		filter_buf_L3[i] =adc_once(L3,ADC_12BIT); 
		filter_buf_L4[i] =adc_once(L4,ADC_12BIT);
	}
	//调试变量，前期调试电感显示用
	debug_L1 = filter_buf_L1[3];
	debug_L2 = filter_buf_L2[3];
	debug_L3 = filter_buf_L3[3];
	debug_L4 = filter_buf_L4[3];
	
	//--------去极值求平均---------
	adc_deal_last[0]= ADC_Del_MaxMin_Average_Filter(filter_buf_L1);  //左1电感最终值      
	adc_deal_last[1] =ADC_Del_MaxMin_Average_Filter(filter_buf_L2); //左2电感最终值
	adc_deal_last[2] =ADC_Del_MaxMin_Average_Filter(filter_buf_L3); //右2电感最终值
	adc_deal_last[3] =ADC_Del_MaxMin_Average_Filter(filter_buf_L4);   //右1电感最终值
	
	//归一化电感值


L1_Adc = (	adc_deal_last[0] - adc_min[0]) / (adc_max[0] - adc_min[0]) * 100.0f;  // 计算归一化值 
L2_Adc = (	adc_deal_last[1] - adc_min[1]) / (adc_max[1] - adc_min[1]) * 100.0f;  // 计算归一化值 
L3_Adc = (	adc_deal_last[2] - adc_min[2]) / (adc_max[2] - adc_min[2]) * 100.0f;  // 计算归一化值 
L4_Adc = (	adc_deal_last[3] - adc_min[3]) / (adc_max[3] - adc_min[3]) * 100.0f;  // 计算归一化值 
	
	//电感限幅处理
	L1_Adc  = ADC_Limit(L1_Adc,ADC_MAX,ADC_MIN);
	L2_Adc  = ADC_Limit(L2_Adc,ADC_MAX,ADC_MIN);
	L3_Adc  = ADC_Limit(L3_Adc,ADC_MAX,ADC_MIN);
	L4_Adc  = ADC_Limit(L4_Adc,ADC_MAX,ADC_MIN);
M_Adc=(L1_Adc+L4_Adc)/2;

//电感融合
//Calculate_Error();
                           //方案一//
//eleSub =  Weight_H*(L1_Adc - L4_Adc) +  Weight_V*(L2_Adc - L3_Adc);  // 水平差值和垂直差值的叠加
//eleAdd =  Weight_H*( L1_Adc + L4_Adc )+ Weight_V* ( L2_Adc + L3_Adc );  // 电感的综合总和
//eleValue = (eleSub / eleAdd) * 300.0f;  // 偏差值
//AD_Bias4 =eleValue;  //四电感融合    

                          //方案二//
//AD_Bias1 =(L1_Adc-L7_Adc)*100/(L1_Adc+L7_Adc);  //竖直两电感融合 
	
	
                          //方案三    四电感融合//
 distance_a = sqrt (L1_Adc * L1_Adc + L2_Adc * L2_Adc);//√L1+L2 
 distance_b = sqrt (L3_Adc * L3_Adc + L4_Adc * L4_Adc);// √L6+L7
 denominator = distance_a + distance_b;//√L1+L2  + L6+L7

 AD_Bias4 = (distance_a - distance_b) / denominator * 300.0f;

                           /* 偏差补偿算法*/
//	AD_Bias_last = AD_Bias4;
//	bias = AD_Bias4;             //从差比和得到的偏差值（全局变量）
//	bias_differential = AD_Bias4 - AD_Bias_last;   //计算两次偏差
//	
//	bias_speed = BIAS_KP * bias + BIAS_KD * bias_differential;    //计算给到电机的偏差，电感偏差乘以一定的系数
//	bias_speed = fbs_output(bias_speed);
}



// 函数：动态权重，分配水平循迹和竖直循迹占比 
double Calculate_Weight(double inductance) 
{ 
    double k = 0; 
 
    if(inductance >= 80)  // L1_Adc >= 80，权重为 100% 
    { 
        k = 100.0; 
    } 
    else if (inductance >= 40 && inductance < 80)  // 线性权重 
    { 
        k = 2.5*inductance - 100.0;  // y=kx+b：根据 (40,0) 和 (80,100) 解二元一次方程组 
    } 
    else  // M < 40，权重为 0% 
    { 
        k = 0.0; 
    } 
     
    k *= 0.01;  // 将范围控制在：0.0 ~ 1.0 
    return k >= 1.0 ? 1.0 : (k <= 0.0 ? 0.0 : k);  // 将 k 限幅保护在 0.0 ~ 1.0 之间 
} 
 
void Calculate_Error() 
{ 

    Weight_H = Calculate_Weight(M_Adc);  // M ↑，水平循迹比重 ↑ 
    Weight_V = 1.0 - Weight_H; 
}



/**
  * @brief   取极值滤波函数               
  * @param   读取到的电感数组
  * @param   无
  * @retval  返回去除极值后的平均值        
  */
float ADC_Del_MaxMin_Average_Filter(float *ADC) //去掉最大值和最小值（传进来的是数组，存储的是电感值）
{
	  uint8 i; 
    float max,min,average= 0;  //定义极值以及和
    uint16 sum = 0; 

    max = ADC[0]; //初始化最小值和最大值
    min = ADC[0];

    for(i=0;i<sizeof(ADC);i++) // sizeof(ADC)是传进来的电感数组的长度
    {
        if(max<ADC[i])	max = ADC[i];  //找出最大的电感
        if(min>ADC[i])	min = ADC[i];  //找出最小的电感
        sum += ADC[i];  //累加
    }
    
    average =(sum-max-min)/(sizeof(ADC)-2);    //电感的累加值减去最大值和最小值 再求平均
    return average;       //将去极值的值传回原函数
		
}




/**
  * @brief  电感归一化限幅函数,见电感最终值限幅在0-100范围内                
  * @param   输入的ADC值
  * @param   限幅最大值
  * @retval  最小值    
  */
int16 ADC_Limit(int16 in_adc,int8 max,int8 min)
{
	uint16 Adc_Input;
	Adc_Input = in_adc;
	if(Adc_Input >= max)       Adc_Input = max;
	else if(Adc_Input <= min)  Adc_Input = min;
	return Adc_Input;
}
/**
  * @brief  浮点绝对值返回函数                 
  * @param  输入的浮点值
  * @param  无
  * @retval 取绝对值后的浮点返回值         
  */
float fbs_output(float input)
{
	float output;
	if(input>=0)     output = input;
	else if(input<0) output = -input;
	return output;
}