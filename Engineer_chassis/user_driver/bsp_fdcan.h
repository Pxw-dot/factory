#ifndef __BSP_FDCAN_H
#define __BSP_FDCAN_H
#include "fdcan.h"
#include "FDCAN_user.h"
#define CAN_CLASS   0    // 经典CAN
#define CAN_FD_BRS  1    // FDCAN

#define CAN_BR_125K 0
#define CAN_BR_200K 1
#define CAN_BR_250K 2
#define CAN_BR_500K 3
#define CAN_BR_1M   4
#define CAN_BR_2M   5
#define CAN_BR_2M5  6
#define CAN_BR_3M2  7
#define CAN_BR_4M   8
#define CAN_BR_5M   9
#define MIT_MODE 			0x000
#define POS_MODE			0x100
#define SPD_MODE			0x200
#define PSI_MODE		  	0x300
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
typedef struct
{
    int id;                // 电机内部设置的 can id
    int state;             // 电机状态
    int p_int;             // 整型位置信息
    int v_int;             // 整型速度信息
    int t_int;             // 整型扭矩信息
    int kp_int;            // 整型Kp信息
    int kd_int;            // 整型Kd信息
    float pos;             // 最终解析出来的位置信息
    float vel;             // 最终解析出来的速度信息
    float tor;             // 最终解析出来的扭矩信息
    float Kp;              // 最终解析出来的Kp数据
    float Kd;              // 最终解析出来的Kd数据
    float Tmos;            // 板子MOS温度
    float Tcoil;           // 电机线圈温度
} motor_fbpara_t;
typedef struct
{
    uint8_t mode;            // 电机控制模式
    float pos_set;           // 电机位置设定
    float vel_set;           // 电机速度设定
    float tor_set;           // 电机扭矩设定
    float cur_set;           // 电机电流设定
    float kp_set;            // Kp设定
    float kd_set;            // Kd设定
} motor_ctrl_t;
typedef struct
{
    uint8_t read_flag;             // 读标志
    uint8_t write_flag;            // 写标志
    uint8_t save_flag;             // 保存标志
        
    float UV_Value;                // 低压保护值
    float KT_Value;                // 扭矩系数
    float OT_Value;                // 过温保护值
    float OC_Value;                // 过流保护值
    float ACC;                     // 加速度
    float DEC;                     // 减速度
    float MAX_SPD;                 // 最大速度
    uint32_t MST_ID;               // 反馈ID
    uint32_t ESC_ID;               // 接收ID
    uint32_t TIMEOUT;              // 超时警报时间
    uint32_t cmode;                // 控制模式
    float    Damp;                 // 电机粘滞系数
    float    Inertia;              // 电机转动惯量
    uint32_t hw_ver;               // 保留
    uint32_t sw_ver;               // 软件版本号
    uint32_t SN;                   // 保留
    uint32_t NPP;                  // 电机极对数
    float    Rs;                   // 电阻
    float    Ls;                   // 电感
    float    Flux;                 // 磁链
    float    Gr;                   // 齿轮减速比
    float    PMAX;                 // 位置映射范围
    float    VMAX;                 // 速度映射范围
    float    TMAX;                 // 扭矩映射范围
    float    I_BW;                 // 电流环控制带宽
    float    KP_ASR;               // 速度环Kp
    float    KI_ASR;               // 速度环Ki
    float    KP_APR;               // 位置环Kp
    float    KI_APR;               // 位置环Ki
    float    OV_Value;             // 过压保护值
    float    GREF;                 // 齿轮力矩效率
    float    Deta;                 // 速度环阻尼系数
    float    V_BW;                 // 速度环滤波带宽
    float    IQ_cl;                // 电流环增强系数
    float    VL_cl;                // 速度环增强系数
    uint32_t can_br;               // CAN波特率代码
    uint32_t sub_ver;              // 子版本号
    float    u_off;                // u相偏置
    float    v_off;                // v相偏置
    float    k1;                   // 补偿因子1
    float    k2;                   // 补偿因子2
    float    m_off;                // 角度偏移
    float    dir;                  // 方向
    float    p_m;                  // 电机位置
    float    x_out;                // 输出轴位置
} esc_inf_t;
typedef struct
{
    uint16_t id;            // can id
    uint16_t mst_id;        // master id 标识作用
    motor_fbpara_t para;    // 电机的反馈信息结构体
    motor_ctrl_t ctrl;      // 电机的控制参数结构体
    esc_inf_t tmp;          // 电机的寄存器参数结构体
} motor_t;
typedef enum
{
    MotorYaw,
    MotorJ0,
	MotorJ1,
	MotorJ2,
	MotorJ3,
    num
} motor_num;

typedef enum
{
	mit_mode = 1,
	pos_mode = 2,
	spd_mode = 3,
	psi_mode = 4
} mode_e;

void bsp_fdcan_set_baud(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint8_t baud);

uint8_t fdcan2_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
uint8_t fdcan2_receive(FDCAN_HandleTypeDef *hfdcan, uint16_t *rec_id, uint8_t *buf);
void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data);
int float_to_uint(float x_float, float x_min, float x_max, int bits);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
void dm_motor_init(void);
void write_motor_data(uint16_t id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3);
void save_motor_data(uint16_t id, uint8_t rid);
void MotorEnableSend(void);
void mit_ctrl(FDCAN_HandleTypeDef* hcan, motor_t *motor, uint16_t motor_id, float pos, float vel,float kp, float kd, float tor);
void pos_ctrl(FDCAN_HandleTypeDef* hcan,uint16_t motor_id, float pos, float vel);
void spd_ctrl(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, float vel);
void psi_ctrl(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel, float cur);
void dm_motor_ctrl_send(FDCAN_HandleTypeDef* hcan, motor_t *motor);
void disable_motor_mode(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void save_pos_zero(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void dm_motor_1_to_4_fbdata(motor_measure_t*motor,uint8_t Data[8]);
#endif

