/*
 * Motor.cpp — 四路麦克纳姆轮电机驱动实现
 * ===========================================
 */

#include "Motor.h"

/*
 * 电机初始化函数
 * 将所有电机引脚设为输出模式，速度清零
 */
void Motor_Init(void)
{
  for (uint8_t i = 0; i < 4; i++)
  {
    pinMode(motordirectionPin[i], OUTPUT);
    pinMode(motorpwmPin[i], OUTPUT);
  }
  // 初始停止所有电机
  Velocity_Controller(0, 0, 0, 0);
}

/*
 * 速度综合控制函数
 *
 * 基于麦克纳姆轮运动学模型：
 *   给定运动方向 angle、速度 velocity、自转 rot，
 *   通过正弦/余弦分解计算出四个轮子的独立速度。
 *
 * 轮子布局（俯视图）：
 *       车头 ↑
 *   [0] 前左    前右 [1]
 *   [2] 后左    后右 [3]
 *
 * 注意：angle 以车头方向为 0°，代码内 angle+=90 将坐标系
 *       转换为右侧为 0°（麦克纳姆轮的标准坐标系）。
 */
void Velocity_Controller(uint16_t angle, uint8_t velocity, int8_t rot, bool drift)
{
  int8_t velocity_0, velocity_1, velocity_2, velocity_3;
  float speed = 1;

  // 坐标系转换：车头0° → 右侧0°
  angle += 90;
  float rad = angle * PI / 180.0;

  // 有自转时降低平移速度，防止电机饱和
  if (rot == 0)
    speed = 1.0;
  else
    speed = 0.5;

  // 平移速度标准化（45°方向分量归一化）
  float v_norm = velocity / sqrt(2.0);

  if (drift)
  {
    // 漂移模式：前后轮自转方向相反
    velocity_0 = (v_norm * sin(rad) - v_norm * cos(rad)) * speed;
    velocity_1 = (v_norm * sin(rad) + v_norm * cos(rad)) * speed;
    velocity_2 = (v_norm * sin(rad) - v_norm * cos(rad)) * speed - rot * speed * 2;
    velocity_3 = (v_norm * sin(rad) + v_norm * cos(rad)) * speed + rot * speed * 2;
  }
  else
  {
    // 正常模式：四个轮子参与自转
    velocity_0 = (v_norm * sin(rad) - v_norm * cos(rad)) * speed + rot * speed;
    velocity_1 = (v_norm * sin(rad) + v_norm * cos(rad)) * speed - rot * speed;
    velocity_2 = (v_norm * sin(rad) - v_norm * cos(rad)) * speed - rot * speed;
    velocity_3 = (v_norm * sin(rad) + v_norm * cos(rad)) * speed + rot * speed;
  }

  Motors_Set(velocity_0, velocity_1, velocity_2, velocity_3);
}

/*
 * 独立电机 PWM + 方向设置
 *
 * 每个电机由两个引脚控制：
 *   - directionPin: 方向 (1=前进, 0=后退，左右两侧方向逻辑相反)
 *   - pwmPin:       速度 (PWM 占空比)
 *
 * 左右轮方向定义相反是因为电机在底盘两侧安装方向不同
 */
void Motors_Set(int8_t Motor_0, int8_t Motor_1, int8_t Motor_2, int8_t Motor_3)
{
  int8_t motors[4]    = { Motor_0, Motor_1, Motor_2, Motor_3 };
  int8_t pwm_set[4];
  bool   direction[4] = { 1, 0, 0, 1 };  // 前进方向：左前=1, 右前=0, 左后=0, 右后=1

  for (uint8_t i = 0; i < 4; i++)    // 【修复】原代码 for(uint8_t i;...) 未初始化 i
  {
    // 负值表示反转方向
    if (motors[i] < 0)
      direction[i] = !direction[i];
    // 【修复】原代码 else direction[i] = direction[i] 是无用自赋值，已删除

    // 将 -100~100 的速度映射到 PWM 范围
    if (motors[i] == 0)
      pwm_set[i] = 0;
    else
      pwm_set[i] = map(abs(motors[i]), 0, 100, pwm_min, 255);

    digitalWrite(motordirectionPin[i], direction[i]);
    analogWrite(motorpwmPin[i], pwm_set[i]);
  }
}
