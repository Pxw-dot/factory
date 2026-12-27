#ifndef USER_LIB_H
#define USER_LIB_H
#include "struct_typedef.h"

typedef __packed struct
{
    fp32 input;        //输入数据
    fp32 out;          //输出数据
    fp32 min_value;    //限幅最小值
    fp32 max_value;    //限幅最大值
    fp32 frame_period; //时间间隔
} ramp_function_source_t;

typedef __packed struct
{
    fp32 input;        //输入数据
    fp32 out;          //滤波输出的数据
    fp32 num[1];       //滤波参数
    fp32 frame_period; //滤波的时间间隔 单位 s
} first_order_filter_type_t;

//S型加减速滤波器停车归零阈值：目标为0且速度误差小于该值时，输出与内部加速度直接置0
#define S_CURVE_FILTER_STOP_EPS  0.01f

//S型加减速滤波器（增量式S-Curve，限制速度/加速度/加加速度）
typedef __packed struct
{
    fp32 input;  //输入数据（目标速度）
    fp32 out;    //滤波输出的数据（平滑后速度）
    fp32 accel;  //内部加速度状态
    fp32 dt;     //控制周期 单位 s
    fp32 v_max;  //速度限幅
    fp32 a_max;  //最大加速度
    fp32 j_max;  //最大加加速度
} s_curve_filter_type_t;

#define FILTER_WINDOW_SIZE 5 // 中值滤波窗口大小，建议取5或7等奇数

// 定义中值滤波器结构体
typedef __packed struct 
{
    uint16_t buffer[FILTER_WINDOW_SIZE];
    uint16_t sorted_buffer[FILTER_WINDOW_SIZE]; // 用于排序的临时数组
    uint16_t index;
    uint8_t N;
} MedianFilter;

//快速开方
extern fp32 invSqrt(fp32 num);

//斜波函数初始化
void ramp_init(ramp_function_source_t *ramp_source_type, fp32 frame_period, fp32 max, fp32 min);

//斜波函数计算
void ramp_calc(ramp_function_source_t *ramp_source_type, fp32 input);
//一阶滤波初始化
extern void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num[1]);
//一阶滤波计算
extern void first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, fp32 input);
//S型加减速滤波器初始化（frame_period单位s，v_max/a_max/j_max分别为速度、加速度、加加速度限幅）
extern void s_curve_filter_init(s_curve_filter_type_t *s_curve_filter_type, fp32 frame_period, fp32 v_max, fp32 a_max, fp32 j_max);
//S型加减速滤波器计算（input为目标速度，平滑后速度存于out）
extern void s_curve_filter_calc(s_curve_filter_type_t *s_curve_filter_type, fp32 input);
//绝对限制
extern void abs_limit(fp32 *num, fp32 Limit);
//判断符号位
extern fp32 sign(fp32 value);
//浮点死区
extern fp32 fp32_deadline(fp32 Value, fp32 minValue, fp32 maxValue);
//int26死区
extern int16_t int16_deadline(int16_t Value, int16_t minValue, int16_t maxValue);
//限幅函数
extern fp32 fp32_constrain(fp32 Value, fp32 minValue, fp32 maxValue);
//限幅函数
extern int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue);
//循环限幅函数
extern fp32 loop_fp32_constrain(fp32 Input, fp32 minValue, fp32 maxValue);
//角度 °限幅 180 ~ -180
extern fp32 theta_format(fp32 Ang);

float Angle_Limit (float angle ,float max);

//求绝对值
fp32 Math_Abs(fp32 x);
//中值滤波
void filter_init(MedianFilter* filter);
uint16_t median_filter(MedianFilter* filter, uint16_t new_value);




// rpm换算到rad/s
#define RPM_TO_RADPS (2.0f * PI / 60.0f)

//弧度格式化为-PI~PI
#define rad_format(Ang) loop_fp32_constrain((Ang), -PI, PI)

#endif
