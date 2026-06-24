/*
 * Tracking_Line_Sensors.cpp — 四路 I2C 寻迹传感器驱动实现
 * ==============================================================
 */

#include "Tracking_Line_Sensors.h"

/*
 * 向传感器指定寄存器写入命令
 * @param reg  寄存器地址
 * @return     true=成功, false=通信失败
 */
bool WireWriteByte(uint8_t reg)
{
  Wire.beginTransmission(LINE_FOLLOWER_I2C_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission() != 0)
  {
    return false;  // I2C 通信失败
  }
  return true;
}

/*
 * 从传感器指定寄存器读取一字节数据
 * @param reg  寄存器地址
 * @param val  输出参数，读取到的数据
 * @return     true=成功, false=通信失败
 */
bool WireReadDataByte(uint8_t reg, uint8_t &val)
{
  // 先发送要读取的寄存器地址
  if (!WireWriteByte(reg))
  {
    return false;
  }

  // 请求 1 字节数据
  Wire.requestFrom(LINE_FOLLOWER_I2C_ADDR, (uint8_t)1);

  // 等待数据到达（超时保护）
  unsigned long timeout = millis() + 50;
  while (!Wire.available())
  {
    if (millis() > timeout)
    {
      return false;  // 超时
    }
  }

  val = Wire.read();
  return true;
}
