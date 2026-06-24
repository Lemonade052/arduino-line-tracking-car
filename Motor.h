/*
 * Motor.h — 四路麦克纳姆轮电机驱动库
 * ========================================
 * 适用于：4路 PWM + 方向引脚 的麦克纳姆轮底盘
 *
 * 电机编号：  0(左前)  1(右前)  2(左后)  3(右后)
 * PWM引脚：    10       9        6        11
 * 方向引脚：    12       8        7        13
 */

#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

// ==================== 电机引脚定义 ====================
// PWM 调速引脚
const static uint8_t motorpwmPin[4]       = { 10, 9, 6, 11 };

// 方向控制引脚
const static uint8_t motordirectionPin[4] = { 12, 8, 7, 13 };

// PWM 最小值（低于此值电机不转，用于消除死区）
const static uint8_t pwm_min = 50;

// ==================== 函数声明 ====================

// 电机初始化：将所有引脚设为输出，速度清零
void Motor_Init(void);

/*
 * 速度综合控制函数（麦克纳姆轮运动学解算）
 * @param angle    运动方向角度(°), 以车头为0°, 逆时针为正, 0~359
 * @param velocity 运动速度, 0~100
 * @param rot      自转速度, -100~100, >0为逆时针自转
 * @param drift    漂移模式: 0=关闭漂移, 1=开启漂移
 */
void Velocity_Controller(uint16_t angle, uint8_t velocity, int8_t rot, bool drift);

/*
 * 独立电机速度设置函数
 * @param Motor_0  左前轮速度, -100~100 (负值反转)
 * @param Motor_1  右前轮速度, -100~100
 * @param Motor_2  左后轮速度, -100~100
 * @param Motor_3  右后轮速度, -100~100
 */
void Motors_Set(int8_t Motor_0, int8_t Motor_1, int8_t Motor_2, int8_t Motor_3);

#endif
