/*
 * 四路寻迹小车 — 循迹 + 十字路口左转
 * =========================================
 *
 * 功能：
 *   1. 四路红外传感器检测黑线轨迹
 *   2. 直线循迹、弯道左右转
 *   3. 十字路口（四路全触发）自动左转
 *   4. 按键控制启停
 *
 * 传感器排布（车头俯视，从左到右）：
 *   S0(最左)  S1(中左)  S2(中右)  S3(最右)
 *
 * 硬件连接：
 *   寻迹传感器 → I2C (SDA=A4, SCL=A5), 地址 0x78
 *   麦克纳姆轮电机 ×4 → 见 Motor.h 引脚定义
 *   启停按键 → 数字引脚 3 (INPUT_PULLUP, 按下=GND)
 */

// ==================== 库文件包含 ====================
#include "Motor.h"
#include "Tracking_Line_Sensors.h"

// ==================== 引脚与常量定义 ====================
const static uint8_t KEY_PIN   = 3;    // 启停按键引脚
const static uint8_t TRACKING  = 4;    // 巡线模式编号

// ==================== 传感器状态枚举 ====================
// 用位掩码表示四路传感器的组合，提高可读性
#define SENSOR_ALL_BLACK  0x0F   // 1111 — 十字路口
#define SENSOR_ALL_WHITE  0x00   // 0000 — 脱线
#define SENSOR_CENTER     0x06   // 0110 — 直线居中
#define SENSOR_MID_LEFT   0x04   // 0100 — 中左触发
#define SENSOR_MID_RIGHT  0x02   // 0010 — 中右触发

// ==================== 全局变量 ====================
static uint8_t modeState = TRACKING;    // 当前任务模式
uint8_t data;                            // I2C 读取的原始字节
uint8_t rec_data[4];                     // 四路传感器值 {S0, S1, S2, S3}

bool keyState;                           // 按键当前状态
bool taskStart = false;                  // 是否开启巡线

// 十字路口处理状态机
enum CrossroadState {
  CROSS_NONE,        // 非十字路口，正常循迹
  CROSS_DETECTED,    // 检测到十字路口
  CROSS_ENTER,       // 驶入路口
  CROSS_TURNING      // 正在左转
};
CrossroadState crossState = CROSS_NONE;
unsigned long crossTimer = 0;            // 十字路口计时器

// ==================== 函数声明 ====================
void Sensor_Receive(void);
void Tracking_Line_Task(void);
void Task_Dispatcher(void);

// ==================== 初始化 ====================
void setup()
{
  // 串口初始化（调试用）
  Serial.begin(9600);
  Serial.println(F("===== 四路寻迹小车启动 ====="));

  // 启停按键 — 内部上拉，按下=GND=LOW
  pinMode(KEY_PIN, INPUT_PULLUP);  // 【修复】原代码 INPUT，应有上拉

  // 启动 I2C 通信
  Wire.begin();

  // 初始化电机
  Motor_Init();

  Serial.println(F("初始化完成，按下按键启动巡线"));
}

// ==================== 主循环 ====================
void loop()
{
  // ---- 按键检测：按下启动 ----
  // 【修复】原代码用 analogRead，应为 digitalRead
  keyState = digitalRead(KEY_PIN);

  if (keyState == LOW)   // 按下=GND=LOW
  {
    delay(20);  // 防抖
    if (digitalRead(KEY_PIN) == LOW)
    {
      taskStart = !taskStart;  // 切换启停
      Serial.print(F("巡线状态: "));
      Serial.println(taskStart ? F("开启") : F("停止"));

      if (!taskStart)
        Velocity_Controller(0, 0, 0, 0);  // 停止所有电机

      // 等待按键释放
      while (digitalRead(KEY_PIN) == LOW) { delay(10); }
    }
  }

  // ---- 巡线任务 ----
  if (taskStart)
  {
    Sensor_Receive();       // 读取四路传感器
    Task_Dispatcher();      // 任务调度
  }
}

// ==================== 传感器数据读取 ====================
/*
 * 从 I2C 传感器读取一字节，解析为四路状态
 * 寄存器地址 1 返回一个字节，低 4 位分别代表四个传感器
 *   bit0 → Sensor[0]（最左）
 *   bit1 → Sensor[1]（中左）
 *   bit2 → Sensor[2]（中右）
 *   bit3 → Sensor[3]（最右）
 *   1 = 检测到黑线, 0 = 白色地面
 */
void Sensor_Receive(void)
{
  if (WireReadDataByte(1, data))
  {
    rec_data[0] = (data >> 0) & 0x01;  // 最左
    rec_data[1] = (data >> 1) & 0x01;  // 中左
    rec_data[2] = (data >> 2) & 0x01;  // 中右
    rec_data[3] = (data >> 3) & 0x01;  // 最右

    // 串口输出传感器状态（调试用，可注释掉以提高速度）
    // Serial.print(rec_data[0]); Serial.print(rec_data[1]);
    // Serial.print(rec_data[2]); Serial.print(rec_data[3]);
    // Serial.println();
  }
  else
  {
    // I2C 通信失败，清零传感器数据，停车
    rec_data[0] = rec_data[1] = rec_data[2] = rec_data[3] = 0;
    Serial.println(F("[错误] 传感器通信失败"));
  }
}

// ==================== 任务调度 ====================
void Task_Dispatcher(void)
{
  if (modeState == TRACKING)
  {
    Tracking_Line_Task();
  }
}

// ==================== 巡线任务（核心逻辑）====================
void Tracking_Line_Task(void)
{
  // 计算四路传感器组合值（位掩码 0x0~0xF）
  uint8_t sensorBits = (rec_data[0] << 0) |
                       (rec_data[1] << 1) |
                       (rec_data[2] << 2) |
                       (rec_data[3] << 3);

  // ============================================================
  //  状态机：十字路口左转处理
  // ============================================================
  switch (crossState)
  {
    case CROSS_NONE:
      // ---- 正常循迹模式 ----
      if (sensorBits == SENSOR_ALL_BLACK)  // 1111: 四路全黑 = 十字路口
      {
        crossState = CROSS_DETECTED;
        crossTimer = millis();
        Serial.println(F(">>> 检测到十字路口，准备左转 <<<"));
      }
      else
      {
        normalTracking(sensorBits);  // 执行正常循迹
      }
      break;

    case CROSS_DETECTED:
      // 驶入路口：前进一小段距离，让车身进入交叉口中心
      Velocity_Controller(0, 25, 0, 0);  // 直行
      if (millis() - crossTimer > 300)    // 前进 300ms
      {
        crossState = CROSS_ENTER;
        crossTimer = millis();
        Serial.println(F("驶入路口，开始左转"));
      }
      break;

    case CROSS_ENTER:
      // 执行左转：逆时针自转
      // rot=-40 表示逆时针自转（左转）
      Velocity_Controller(0, 0, -40, 0);
      if (millis() - crossTimer > 600)    // 左转 600ms（约 90°）
      {
        crossState = CROSS_TURNING;
        crossTimer = millis();
        Serial.println(F("左转完成，寻找轨迹"));
      }
      break;

    case CROSS_TURNING:
      // 转弯后寻找轨迹：继续微调左转直到传感器再次检测到线
      Velocity_Controller(0, 20, -25, 0);  // 慢速前进 + 微左转搜线

      // 如果中间两个传感器任意一个再次检测到黑线 → 回到正常循迹
      if (rec_data[1] || rec_data[2])
      {
        crossState = CROSS_NONE;
        Serial.println(F("重获轨迹，恢复正常循迹"));
      }

      // 超时保护：如果 2 秒后还没找到线，强制退出
      if (millis() - crossTimer > 2000)
      {
        crossState = CROSS_NONE;
        Serial.println(F("[超时] 强制退出十字路口模式"));
      }
      break;
  }
}

// ==================== 正常循迹逻辑 ====================
/*
 * 根据四路传感器状态控制小车沿黑线行驶
 *
 * 传感器排布及对应的循迹策略：
 *
 *   S0  S1  S2  S3   含义                动作
 *   ─────────────────────────────────────────────
 *   0   1   1   0    居中（两中传感器在线）  直行
 *   1   1   0   0    偏左（左 + 中左在线）   左转
 *   0   0   1   1    偏右（中右 + 右在线）   右转
 *   0   1   0   0    微偏左（仅中左在线）    微左转
 *   0   0   1   0    微偏右（仅中右在线）    微右转
 *   1   0   0   0    严重偏左（仅最左在线）  急左转
 *   0   0   0   1    严重偏右（仅最右在线）  急右转
 *   0   0   0   0    脱线                    停车
 *   1   1   1   1    十字路口（此函数不处理）  —
 *
 * @param bits  四路传感器的位掩码值 (0x0 ~ 0xF)
 */
void normalTracking(uint8_t bits)
{
  static uint8_t lastBits = 0;  // 上一次传感器状态（预留用于滤波）

  switch (bits)
  {
    // ===== 居中：直行 =====
    case 0x06:  // 0110: 中左 + 中右在线
      Velocity_Controller(0, 30, 0, 0);
      break;

    // ===== 微偏左：小幅度左转 =====
    case 0x04:  // 0100: 仅中左在线
      Velocity_Controller(0, 30, -20, 0);
      break;

    // ===== 微偏右：小幅度右转 =====
    case 0x02:  // 0010: 仅中右在线
      Velocity_Controller(0, 30, 20, 0);
      break;

    // ===== 偏左：左转（左 + 中左在线）=====
    case 0x03:  // 0011: 中右 + 最右
    case 0x07:  // 0111: 中左 + 中右 + 最右（不太常见但处理）
      Velocity_Controller(0, 30, 30, 0);
      break;

    // ===== 偏右：右转（中右 + 最右在线）=====
    case 0x0C:  // 1100: 最左 + 中左
    case 0x0E:  // 1110: 最左 + 中左 + 中右
      Velocity_Controller(0, 30, -30, 0);
      break;

    // ===== 严重偏左：仅最左在线 → 急左转 =====
    case 0x01:  // 0001: 仅最右在线 → 车偏右，需左转
      Velocity_Controller(0, 25, 35, 0);
      break;

    // ===== 严重偏右：仅最右在线 → 急右转 =====
    case 0x08:  // 1000: 仅最左在线 → 车偏左，需右转
      Velocity_Controller(0, 25, -35, 0);
      break;

    // ===== 脱线：停车 =====
    case 0x00:  // 0000: 所有传感器都在白区
      Velocity_Controller(0, 0, 0, 0);
      // 【修复】原代码是 while 死循环，改为停车但不阻塞
      break;

    // ===== 十字路口（交由上层状态机处理）=====
    case 0x0F:  // 1111: 不应在 normalTracking 中见到
      // 不处理，由 Tracking_Line_Task 的状态机接管
      break;

    // ===== 其他未覆盖的情况 =====
    default:
      // 例如 0101 (S0+S2) 或 1010 (S1+S3) 等异常组合
      // 保持上一状态不变
      break;
  }

  lastBits = bits;
}
