#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <Arduino.h>

extern volatile float g_gyroYAlpha;
extern volatile bool g_manualPid;

// 一帧遥测数据。字段顺序必须和 PC 端 udp_monitor.py 里的 struct 一致。
struct TelemetryFrame {
  float pitch;      // 姿态角（度，负=前倾）
  float gyroY;      // 俯仰角速度（去滞后后的值）
  float gyroY_raw;  // 减零偏后、未经低通滤波的原始角速度
  float roll;       // 滚转角
  float gyroZ;      // 偏航角速度
  float fb;         // forwardBackward 摇杆量 ±4.5
  float steer;      // steering 摇杆量 ±6
  float legH;       // 腿高偏移 ZeparamremoteValue 0~120
  float w1t;        // 轮毂目标 1
  float w2t;        // 轮毂目标 2
  float vel1;       // 轮毂实测速度 1
  float vel2;       // 轮毂实测速度 2
  float q1;         // IK 指令角，右后（不是实测）
  float q2;         // IK 指令角，左后（不是实测）
  float q3;         // IK 指令角，右前（不是实测）
  float q4;         // IK 指令角，左前（不是实测）
  uint32_t t_ms;    // millis()
  int8_t up_start;  // 轮毂使能
  int8_t eh_flag;   // 自稳开关
  int8_t gyro_ok;   // 本次启动陀螺标定是否成功（1=成功 0=被拒/清零）
  float gyroY_off;  // 本次标定采用的 Y 轴零偏（deg/s），被拒时为 0
  uint32_t imu_cnt; // IMUTask 累计循环次数（只增），用于 PC 端算 f_imu
  uint8_t err[4];   // 关节错误位，按 CAN ID 1~4
  uint8_t tmos[4];  // MOS 温度原始字节，按 CAN ID 1~4
  uint8_t tmot[4];  // 线圈温度原始字节，按 CAN ID 1~4
  uint32_t can_tx_fail; // CAN 累计发送失败次数
  float q_fb[4];    // CAN 心跳实测关节角，按 CAN ID 1~4（rad）
  float dq_fb[4];   // CAN 心跳实测关节角速度，按 CAN ID 1~4（rad/s）
  uint32_t rx_cnt[4];  // 四个节点的心跳累计数，按 CAN ID 1~4
  uint32_t rx_missed;  // RX 队列满导致丢帧的累计数
  uint8_t rx_fill;     // recCANMessage 排空后 RX 队列残留
  uint8_t lqr_state;   // bit0=LQR生效 bit1=门限拦截 bit2=位置饱和 bit3=scale为0
  int16_t x_pos_mm;    // LQR 位置，0.1 mm/LSB
  int16_t trim_int;    // 自适应角度补偿，0.01 deg/LSB
};

// 启动 WiFi + UDP，并创建一个低优先级发送任务（绑核心 0，不干扰控制）
void telemetryInit();

// 在控制循环里调用，写入最新快照；线上仍逐字段打包，不直接发送结构体
void telemetryPublish(const TelemetryFrame &f);

// 从 telemetry 任务取出“清除全部关节错误”的待办请求
bool telemetryTakeClearErrorRequest();

#endif
