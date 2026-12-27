#include "user_lib.h"
#include "arm_math.h"

/**
  * @brief          斜波函数初始化(键鼠控制时按键能将0/1直接变化速度减缓，变为斜坡)
  * @author         RM
  * @param[in]      斜波函数结构体
  * @param[in]      间隔的时间，单位 s
  * @param[in]      最大值
  * @param[in]      最小值
  * @retval         返回空
  */
void ramp_init(ramp_function_source_t *ramp_source_type, fp32 frame_period, fp32 max, fp32 min)
{
    ramp_source_type->frame_period = frame_period;
    ramp_source_type->max_value = max;
    ramp_source_type->min_value = min;
    ramp_source_type->input = 0.0f;
    ramp_source_type->out = 0.0f;
}

/**
  * @brief          斜波函数计算，根据输入的值进行叠加， 输入单位为 /s 即一秒后增加输入的值
  * @author         RM
  * @param[in]      斜波函数结构体
  * @param[in]      输入值
  * @param[in]      滤波参数
  * @retval         返回空
  */
void ramp_calc(ramp_function_source_t *ramp_source_type, fp32 input)
{
    ramp_source_type->input = input;
    ramp_source_type->out += ramp_source_type->input * ramp_source_type->frame_period;
    if (ramp_source_type->out > ramp_source_type->max_value)
    {
        ramp_source_type->out = ramp_source_type->max_value;
    }
    else if (ramp_source_type->out < ramp_source_type->min_value)
    {
        ramp_source_type->out = ramp_source_type->min_value;
    }
}
/*
	斜波，类似于即一次函数
	把输入乘一个系数（控制周期）进行累加作为输出
	直到到达最大（最小）值
*/


/**
  * @brief          一阶低通滤波初始化
  * @author         RM
  * @param[in]      一阶低通滤波结构体
  * @param[in]      间隔的时间，单位 s
  * @param[in]      滤波参数
  * @retval         返回空
  */
void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num[1])
{
    first_order_filter_type->frame_period = frame_period;
    first_order_filter_type->num[0] = num[0];
    first_order_filter_type->input = 0.0f;
    first_order_filter_type->out = 0.0f;
}

/**
  * @brief          一阶低通滤波计算
  * @author         RM
  * @param[in]      一阶低通滤波结构体
  * @param[in]      间隔的时间，单位 s
  * @retval         返回空
  */
void first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, fp32 input)
{
  first_order_filter_type->input = input;
  first_order_filter_type->out =
  (first_order_filter_type->num[0] / (first_order_filter_type->num[0] + first_order_filter_type->frame_period))* 
  first_order_filter_type->out + (first_order_filter_type->frame_period / (first_order_filter_type->num[0] + first_order_filter_type->frame_period)) * first_order_filter_type->input;
}

/**
  * @brief          S型加减速滤波器初始化（增量式S-Curve）
  * @param[in]      s_curve_filter_type: 滤波器结构体指针
  * @param[in]      frame_period: 控制周期，单位 s
  * @param[in]      v_max: 速度限幅
  * @param[in]      a_max: 最大加速度
  * @param[in]      j_max: 最大加加速度
  * @retval         返回空
  */
void s_curve_filter_init(s_curve_filter_type_t *s_curve_filter_type, fp32 frame_period, fp32 v_max, fp32 a_max, fp32 j_max)
{
    s_curve_filter_type->dt = frame_period;
    s_curve_filter_type->v_max = v_max;
    s_curve_filter_type->a_max = a_max;
    s_curve_filter_type->j_max = j_max;
    s_curve_filter_type->input = 0.0f;
    s_curve_filter_type->out = 0.0f;
    s_curve_filter_type->accel = 0.0f;
}

/**
  * @brief          S型加减速滤波器计算，输出平滑后的速度
  *                 原理：a_safe = sqrt(2*j_max*|v_err|) 按刹车距离收敛防止超调，
  *                 期望加速度被 a_max 限幅，加速度变化率被 j_max 限幅，实现缓加缓减
  * @param[in]      s_curve_filter_type: 滤波器结构体指针
  * @param[in]      input: 目标速度
  * @retval         返回空
  */
void s_curve_filter_calc(s_curve_filter_type_t *s_curve_filter_type, fp32 input)
{
    fp32 v_err, a_safe, a_des, j_des;

    s_curve_filter_type->input = input;
    v_err = input - s_curve_filter_type->out;

    //目标为0且误差足够小：直接停车归零，保证输出严格为0
    if (input == 0.0f && Math_Abs(v_err) < S_CURVE_FILTER_STOP_EPS)
    {
        s_curve_filter_type->out = 0.0f;
        s_curve_filter_type->accel = 0.0f;
        return;
    }

    //按刹车距离计算当前允许的最大加速度
    a_safe = sqrtf(2.0f * s_curve_filter_type->j_max * Math_Abs(v_err));
    if (a_safe > s_curve_filter_type->a_max)
    {
        a_safe = s_curve_filter_type->a_max;
    }

    //期望加速度方向与速度误差一致
    if (v_err > 0.0f)
    {
        a_des = a_safe;
    }
    else
    {
        a_des = -a_safe;
    }

    //加加速度限幅
    j_des = (a_des - s_curve_filter_type->accel) / s_curve_filter_type->dt;
    j_des = fp32_constrain(j_des, -s_curve_filter_type->j_max, s_curve_filter_type->j_max);

    //积分更新加速度与速度
    s_curve_filter_type->accel += j_des * s_curve_filter_type->dt;
    s_curve_filter_type->out += s_curve_filter_type->accel * s_curve_filter_type->dt;

    //速度硬限幅
    s_curve_filter_type->out = fp32_constrain(s_curve_filter_type->out, -s_curve_filter_type->v_max, s_curve_filter_type->v_max);
}
//out = 上一次的out * （加速时间/（加速时间+控制时间）） + 本次的input*（控制时间/（加速时间+控制时间））
/* 
一阶低通滤波器是一种简单的滤波器，用于衰减高频信号成分，同时保留低频成分。其数学模型可以用以下差分方程表示：
	y[n]=α*y[n-1]+(1-α)*x[n]
	y[n] 是当前时刻的输出值
	y[n-1] 是上一个时刻的输出值	
	x[n] 是当前时刻的输入值
	α 是滤波系数，决定了滤波器的平滑程度，α 的值在 0 到 1 之间，越接近 1，滤波器的响应速度越慢，滤波效果越强
	α = num[0]/(num[0]+frame_period)
	1-α = frame_period/(num[0]+frame_period)
	num[0]：通常表示滤波器的时间常数，与滤波器的截止频率相关。较大的num[0]值会导致滤波器对输入信号的变化反应更慢，滤波效果更强。
	frame_period：采样周期，表示两次采样之间的时间间隔。它与采样频率有关
*/


//绝对限制
void abs_limit(fp32 *num, fp32 Limit)
{
    if (*num > Limit)
    {
        *num = Limit;
    }
    else if (*num < -Limit)
    {
        *num = -Limit;
    }
}

//判断符号位
fp32 sign(fp32 value)
{
    if (value >= 0.0f)
    {
        return 1.0f;
    }
    else
    {
        return -1.0f;
    }
}

//浮点死区
fp32 fp32_deadline(fp32 Value, fp32 minValue, fp32 maxValue)
{
    if (Value < maxValue && Value > minValue)
    {
        Value = 0.0f;
    }
    return Value;
}

//int26死区
int16_t int16_deadline(int16_t Value, int16_t minValue, int16_t maxValue)
{
    if (Value < maxValue && Value > minValue)
    {
        Value = 0;
    }
    return Value;
}

//限幅函数
fp32 fp32_constrain(fp32 Value, fp32 minValue, fp32 maxValue)
{
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

//限幅函数
int16_t int16_constrain(int16_t Value, int16_t minValue, int16_t maxValue)
{
    if (Value < minValue)
        return minValue;
    else if (Value > maxValue)
        return maxValue;
    else
        return Value;
}

//循环限幅函数
fp32 loop_fp32_constrain(fp32 Input, fp32 minValue, fp32 maxValue)
{
    if (maxValue < minValue)
    {
        return Input;
    }

    if (Input > maxValue)
    {
        fp32 len = maxValue - minValue;
        while (Input > maxValue)
        {
            Input -= len;
        }
    }
    else if (Input < minValue)
    {
        fp32 len = maxValue - minValue;
        while (Input < minValue)
        {
            Input += len;
        }
    }
    return Input;
}

//弧度格式化为-PI~PI

//角度格式化为-180~180
fp32 theta_format(fp32 Ang)
{
    return loop_fp32_constrain(Ang, -180.0f, 180.0f);
}


/**
	* @brief 将角度控制在0 - max
	* @param  max为最大角度,angle为当前角度
  * @retval 处理过的角度值
  * @attention	返回是经过计算后限制在0-max之间的
  */
float Angle_Limit (float angle ,float max)
{
		if(angle >= max)
			angle -= max;
		if(angle < 0)
			angle += max; 
		return angle;
}

fp32 Math_Abs(fp32 x)
{
    return ((x > 0) ? x : -x);
}

// 初始化中值滤波器
void filter_init(MedianFilter* filter) 
{
    for(uint8_t i = 0; i < FILTER_WINDOW_SIZE; i++) 
    {
        filter->buffer[i] = 0;
    }
    filter->index = 0;
    filter->N = 0;
}
// 中值滤波函数
uint16_t median_filter(MedianFilter* filter, uint16_t new_value) 
{
    // 更新缓冲区
    filter->buffer[filter->index] = new_value;
    filter->index = (filter->index + 1) % FILTER_WINDOW_SIZE;
    
    if(filter->N!=FILTER_WINDOW_SIZE)
    {return new_value;}
    
    // 复制到临时数组并排序
    for(uint16_t i = 0; i < FILTER_WINDOW_SIZE; i++) {
        filter->sorted_buffer[i] = filter->buffer[i];
    }
    
    // 冒泡排序
    for(uint16_t i = 0; i < FILTER_WINDOW_SIZE-1; i++) 
    {
        for(uint16_t j = i+1; j < FILTER_WINDOW_SIZE; j++) 
        {
            if(filter->sorted_buffer[i] > filter->sorted_buffer[j]) 
            {
                uint16_t temp = filter->sorted_buffer[i];
                filter->sorted_buffer[i] = filter->sorted_buffer[j];
                filter->sorted_buffer[j] = temp;
            }
        }
    }
    // 返回中值
    return filter->sorted_buffer[FILTER_WINDOW_SIZE / 2];
}

