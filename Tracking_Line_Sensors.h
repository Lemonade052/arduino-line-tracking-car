/*
 * Tracking_Line_Sensors.h — 四路 I2C 寻迹传感器驱动库
 * ==========================================================
 * 适用模块：四路红外寻迹传感器模块 (I2C 接口)
 * I2C 地址：0x78
 *
 * 传感器排布（车头俯视，从左到右）：
 *   Sensor[0]  Sensor[1]  Sensor[2]  Sensor[3]
 *   最左侧     中左        中右        最右侧
 *
 * 返回值：黑线 → 1, 白色地面 → 0
 */

#ifndef TRACKING_LINE_SENSORS_H
#define TRACKING_LINE_SENSORS_H

#include <Arduino.h>
#include <Wire.h>

// ==================== I2C 地址 ====================
#define LINE_FOLLOWER_I2C_ADDR  0x78

// ==================== 函数声明 ====================

// 向传感器寄存器写入一字节
bool WireWriteByte(uint8_t reg);

// 从传感器寄存器读取一字节
bool WireReadDataByte(uint8_t reg, uint8_t &val);

#endif
