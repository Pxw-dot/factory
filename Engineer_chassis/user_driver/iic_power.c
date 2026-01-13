#include "iic_power.h"
#include "struct_typedef.h"
#include "cmsis_os.h"
float voltage = 0.0f;    // 总线电压（V）
double shunt_voltage = 0.0f;  // 分流电压（V）
double current = 0.0f;    // 电流（A）
double power = 0.0f;      // 功率（W）
	
const double Current_LSB = MAX_CURRENT / 32768.0f;
const uint16_t CAL_VALUE = (uint16_t)(0.00512f / (SHUNT_RESISTOR * Current_LSB));
uint8_t read_buf[2];
uint16_t raw_value;
void power_read_init()
{
    uint8_t config_buf[2];
    config_buf[0] = (CONFIG_VALUE >> 8) & 0xFF;  // 高8位
    config_buf[1] = CONFIG_VALUE & 0xFF;         // 低8位
    HAL_I2C_Mem_Write(IIC_Handle, I2C_ADDR, 0x00, I2C_MEMADD_SIZE_8BIT, config_buf, 2, 100);
    osDelay(10);
	
    uint8_t cal_buf[2];
    cal_buf[0] = (CAL_VALUE >> 8) & 0xFF;  // 高8位
    cal_buf[1] = CAL_VALUE & 0xFF;         // 低8位
    HAL_I2C_Mem_Write(IIC_Handle, I2C_ADDR, 0x05, I2C_MEMADD_SIZE_8BIT, cal_buf, 2, 100);
    osDelay(10);
}
void power_read()
{
    // ---------------------- 读取总线电压----------------------
    HAL_I2C_Mem_Read(IIC_Handle, I2C_ADDR, 0x02, I2C_MEMADD_SIZE_8BIT, read_buf, 2, 100);
    raw_value = (read_buf[0] << 8) | read_buf[1];
    voltage = raw_value * 1.25f * 1e-3f;

// ---------------------- 读取分流电压----------------------
    HAL_I2C_Mem_Read(IIC_Handle, I2C_ADDR, 0x01, I2C_MEMADD_SIZE_8BIT, read_buf, 2, 100);
    raw_value = (read_buf[0] << 8) | read_buf[1];
    if (raw_value & 0x8000) raw_value -= 65536;
    shunt_voltage = (int16_t)raw_value * 2.5f * 1e-6f;

// ---------------------- 读取电流----------------------
    HAL_I2C_Mem_Read(IIC_Handle, I2C_ADDR, 0x03, I2C_MEMADD_SIZE_8BIT,read_buf, 2, 100);
    raw_value = (read_buf[0] << 8) | read_buf[1];
    if (raw_value & 0x8000) raw_value -= 65536;
    current = (int16_t)raw_value * Current_LSB * 1.000f;

// ---------------------- 读取功率 ---------------------
    HAL_I2C_Mem_Read(IIC_Handle, I2C_ADDR, 0x04, I2C_MEMADD_SIZE_8BIT,read_buf, 2, 100);
    raw_value = (read_buf[0] << 8) | read_buf[1];
    if (raw_value & 0x8000) raw_value -= 65536;
    power = (int16_t)raw_value * Current_LSB * 25.0f; 
}


