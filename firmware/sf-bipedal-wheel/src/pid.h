#ifndef PID_H
#define PID_H

#include "Arduino.h"
#include "robot.h"

/*线性拟合PID结构体*/
struct PIDValues {
  float linear_vel_kp;
  float linear_balance_kp;
  float linear_balance_kd;
  float linear_robot_kp;
};

extern float vel_kp ;
extern float balance_kp ;
extern float balance_kd ;
extern float turn_kp ;

extern float wheel_motor1_target, wheel_motor2_target; // 电机目标值
extern int speed_limit; //轮毂电机速度限制
extern volatile float g_speedLimitOverride;
void wheel_control();
void wheelTestStart(float target, uint16_t durationMs);
void wheelTestCancel();
void lqrSetGains(const float gains[4], float scale);
void lqrSetTrim(float trimDeg);
void lqrResetTrim();
void lqrGetStatus(uint8_t &state, int16_t &xPosMm, int16_t &trimIntCentideg);
void lqrDisable();
void pidSetGains(float vk, float bk, float bd, float rk);
String serialReceiveUserCommand();
PIDValues  interpolatePID(int y_height);
float clampToRange(float value, float minVal, float maxVal);

#endif
