#ifndef __UART_BSP_H__
#define __UART_BSP_H__

#include "main.h"
#include "string.h"
#include "usart.h"
#include "struct_typedef.h"
#include "detect_task.h"
#include "CustomControler.h"

#define SBUS_RX_BUF_NUM 36u

#define RC_FRAME_LENGTH 18u

#define RC_CH_VALUE_MIN         ((uint16_t)364)
#define RC_CH_VALUE_OFFSET      ((uint16_t)1024)
#define RC_CH_VALUE_MAX         ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)
#define switch_is_down(s)       (s == RC_SW_DOWN)
#define switch_is_mid(s)        (s == RC_SW_MID)
#define switch_is_up(s)         (s == RC_SW_UP)

#define SWITCH_LEFT 	(uint16_t)1
#define SWITCH_RIGHT 	(uint16_t)0

#define LEFT_PADDLE_UPANDDOWN	((uint8_t)4)
#define LEFT_MOTE_UPANDDOWN     ((uint8_t)3)
#define LEFT_MOTE_LEFTANDRIGHT  ((uint8_t)2)
#define RIGHT_MOTE_UPANDDOWN    ((uint8_t)1)
#define RIGHT_MOTE_LEFTANDRIGHT ((uint8_t)0)

#define RC_CHANNEL_RH 	RIGHT_MOTE_LEFTANDRIGHT	// 右正 // RightHorizontal // 右水平
#define RC_CHANNEL_RV 	RIGHT_MOTE_UPANDDOWN	// 上正 // RightVertical  // 右垂直
#define RC_CHANNEL_LH 	LEFT_MOTE_LEFTANDRIGHT	// 右正 // LeftHorizontal  // 左水平
#define RC_CHANNEL_LV 	LEFT_MOTE_UPANDDOWN		// 上正 // LeftVertical   // 左垂直
#define RC_CHANNEL_ROLL LEFT_PADDLE_UPANDDOWN	// 下正 // Roll // 左滚轮

// 前后的遥控器通道号码
#define CHASSIS_Y_CHANNEL RC_CHANNEL_RV
// 左右的遥控器通道号码
#define CHASSIS_X_CHANNEL RC_CHANNEL_RH
// 旋转的遥控器通道号码
#define CHASSIS_Z_CHANNEL RC_CHANNEL_LH
/* ----------------------- PC Key Definition-------------------------------- */
#define KEY_PRESSED_OFFSET_W            ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S            ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A            ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D            ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT        ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL         ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q            ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E            ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R            ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F            ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G            ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z            ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X            ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C            ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V            ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B            ((uint16_t)1 << 15)

/*快捷编写按键宏*/
#define ISKEYDOWN_W(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_W)		== KEY_PRESSED_OFFSET_W ? 1 : 0)
#define ISKEYDOWN_S(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_S)		== KEY_PRESSED_OFFSET_S ? 1 : 0)
#define ISKEYDOWN_A(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_A)		== KEY_PRESSED_OFFSET_A ? 1 : 0)
#define ISKEYDOWN_D(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_D)		== KEY_PRESSED_OFFSET_D ? 1 : 0)
#define ISKEYDOWN_SHIFT(RC_Data_Point)  ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_SHIFT)	== KEY_PRESSED_OFFSET_SHIFT ? 1 : 0)
#define ISKEYDOWN_CTRL(RC_Data_Point)   ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_CTRL)	== KEY_PRESSED_OFFSET_CTRL ? 1 : 0)
#define ISKEYDOWN_Q(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_Q)		== KEY_PRESSED_OFFSET_Q ? 1 : 0)
#define ISKEYDOWN_E(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_E)		== KEY_PRESSED_OFFSET_E ? 1 : 0)
#define ISKEYDOWN_R(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_R)		== KEY_PRESSED_OFFSET_R ? 1 : 0)
#define ISKEYDOWN_F(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_F)		== KEY_PRESSED_OFFSET_F ? 1 : 0)
#define ISKEYDOWN_G(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_G)		== KEY_PRESSED_OFFSET_G ? 1 : 0)
#define ISKEYDOWN_Z(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_Z)		== KEY_PRESSED_OFFSET_Z ? 1 : 0)
#define ISKEYDOWN_X(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_X)		== KEY_PRESSED_OFFSET_X ? 1 : 0)
#define ISKEYDOWN_C(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_C)		== KEY_PRESSED_OFFSET_C ? 1 : 0)
#define ISKEYDOWN_V(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_V)		== KEY_PRESSED_OFFSET_V ? 1 : 0)
#define ISKEYDOWN_B(RC_Data_Point)      ((RC_Data_Point->key.v & KEY_PRESSED_OFFSET_B)		== KEY_PRESSED_OFFSET_B ? 1 : 0)

/* ----------------------- Data Struct ------------------------------------- */
typedef struct
{
        __packed struct
        {
                int16_t ch[5];
                char s[2];
        } rc;
        __packed struct
        {
                int16_t x;
                int16_t y;
                int16_t z;
                uint8_t press_l;
                uint8_t press_r;
        } mouse;
        __packed struct
        {
                uint16_t v;
        } key;

}__attribute__((packed)) RC_ctrl_t;




void remote_control_init(void);
const RC_ctrl_t *get_remote_control_point(void);
bool_t IfKeyDown(uint16_t KeyValue, uint16_t Key_Pressed_Offset);



#endif /*__UART_BSP_H__ */

