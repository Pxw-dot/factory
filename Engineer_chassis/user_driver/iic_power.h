#ifndef __IIC_POWER_H
#define __IIC_POWER_H
#include "i2c.h"
#define I2C_ADDR          0x45 << 1 //设备地址
#define SHUNT_RESISTOR    0.00094f  // 采样电阻阻值（校准值）
#define MAX_CURRENT       40.0f   // 最大测量电流（40A）
#define CONFIG_VALUE      18215U  // 配置寄存器值（0x4727）
#define IIC_Handle		  &hi2c2
void power_read_init(void);
void power_read(void);
#endif
