#include "pid.h"
#include <math.h>

// PID参数
float vel_kp = -0;//速度环
float balance_kp = -0;//直立环Kp
float balance_kd = 0;//直立环K
int speed_limit = 3; //轮毂电机速度限制
volatile float g_speedLimitOverride = 0.0f;
float motor1_target_vel = 0, motor2_target_vel = 0;
float wheel_motor1_target = 0, wheel_motor2_target = 0; // 电机目标值
float clampToRange(float value, float minVal, float maxVal);

static portMUX_TYPE g_wheelTestMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool g_wheelTestActive = false;
static volatile float g_wheelTestTarget = 0.0f;
static volatile uint32_t g_wheelTestUntil = 0;

static portMUX_TYPE g_lqrMux = portMUX_INITIALIZER_UNLOCKED;
static float g_lqrK[4] = {-9.49f, -0.990f, -0.533f, -3.17f}; // [theta, theta_dot, x, v]
static float g_lqrScale = 0.0f;
static float g_lqrX = 0.0f;
static float g_lqrTrimDeg = 0.0f;
static float g_trimInt = 0.0f;
static uint32_t g_lqrLastMs = 0;
static bool g_lqrPrevUp = false;
static bool g_lqrGateAllowed = false;
static uint32_t g_lqrGateSinceMs = 0;
static uint8_t g_lqrState = 0x08;
static constexpr float LQR_R_M = 0.069f;
static constexpr float LQR_GEAR = 5.7f;
static constexpr float LQR_X_LIMIT_M = 0.1f;
static constexpr float LQR_ENTER_ANGLE_DEG = 8.0f;
static constexpr float LQR_EXIT_ANGLE_DEG = 12.0f;
static constexpr uint32_t LQR_ENTER_DWELL_MS = 300;
static constexpr float KI_TRIM = 5.0f;
static constexpr float TRIM_DEAD_MPS = 0.0002f;
static constexpr float TRIM_LIMIT_DEG = 2.0f;

void lqrSetGains(const float gains[4], float scale) {
  portENTER_CRITICAL(&g_lqrMux);
  for (int i = 0; i < 4; i++) g_lqrK[i] = gains[i];
  g_lqrScale = scale;
  g_lqrX = 0.0f;
  g_lqrLastMs = millis();
  g_lqrGateAllowed = false;
  g_lqrGateSinceMs = 0;
  g_lqrState = (scale == 0.0f) ? 0x08 : 0x00;
  portEXIT_CRITICAL(&g_lqrMux);
}

void lqrSetTrim(float trimDeg) {
  portENTER_CRITICAL(&g_lqrMux);
  g_lqrTrimDeg = trimDeg;
  g_lqrX = 0.0f;
  g_lqrLastMs = millis();
  portEXIT_CRITICAL(&g_lqrMux);
}

void lqrResetTrim() {
  portENTER_CRITICAL(&g_lqrMux);
  g_trimInt = 0.0f;
  g_lqrX = 0.0f;
  g_lqrLastMs = millis();
  portEXIT_CRITICAL(&g_lqrMux);
}

void lqrGetStatus(uint8_t &state, int16_t &xPosMm, int16_t &trimIntCentideg) {
  portENTER_CRITICAL(&g_lqrMux);
  state = g_lqrState;
  float mm = g_lqrX * 10000.0f;
  if (mm > 32767.0f) mm = 32767.0f;
  if (mm < -32768.0f) mm = -32768.0f;
  xPosMm = (int16_t)lroundf(mm);
  trimIntCentideg = (int16_t)lroundf(g_trimInt * 100.0f);
  portEXIT_CRITICAL(&g_lqrMux);
}

void lqrDisable() {
  portENTER_CRITICAL(&g_lqrMux);
  g_lqrScale = 0.0f;
  g_lqrX = 0.0f;
  g_lqrLastMs = millis();
  g_lqrGateAllowed = false;
  g_lqrGateSinceMs = 0;
  g_lqrState = 0x08;
  portEXIT_CRITICAL(&g_lqrMux);
}

void wheelTestStart(float target, uint16_t durationMs) {
  portENTER_CRITICAL(&g_wheelTestMux);
  g_wheelTestTarget = target;
  g_wheelTestUntil = millis() + durationMs;
  g_wheelTestActive = true;
  portEXIT_CRITICAL(&g_wheelTestMux);
}

void wheelTestCancel() {
  portENTER_CRITICAL(&g_wheelTestMux);
  g_wheelTestActive = false;
  g_wheelTestUntil = 0;
  g_wheelTestTarget = 0.0f;
  portEXIT_CRITICAL(&g_wheelTestMux);
}

// 底部轮子霍尔电机PID控制函数
void wheel_control()
{
  uint32_t now = millis();
  bool testActive;
  float testTarget;
  portENTER_CRITICAL(&g_wheelTestMux);
  testActive = g_wheelTestActive &&
               up_start != 0 &&
               (int32_t)(now - g_wheelTestUntil) < 0;
  if (!testActive && g_wheelTestActive) {
    g_wheelTestActive = false;
    g_wheelTestUntil = 0;
  }
  testTarget = g_wheelTestTarget;
  portEXIT_CRITICAL(&g_wheelTestMux);

  if (testActive) {
    portENTER_CRITICAL(&g_lqrMux);
    g_lqrX = 0.0f;
    g_lqrLastMs = now;
    g_lqrGateAllowed = false;
    g_lqrGateSinceMs = 0;
    g_lqrState = (g_lqrScale == 0.0f) ? 0x08 : 0x00;
    portEXIT_CRITICAL(&g_lqrMux);
    float lim = (g_speedLimitOverride > 0.0f) ? g_speedLimitOverride : (float)speed_limit;
    wheel_motor1_target = clampToRange(testTarget, -lim, lim);
    wheel_motor2_target = clampToRange(testTarget, -lim, lim);
    return;
  }

  bool lqrEnabled = false;
  float lqrOutput = 0.0f;
  uint8_t state = 0;
  portENTER_CRITICAL(&g_lqrMux);
  bool upNow = (up_start != 0);
  if (!g_lqrPrevUp && upNow) {
    g_trimInt = 0.0f;  // 每次使能重新学习当前地面
  }
  if (g_lqrPrevUp && !upNow) {
    g_lqrScale = 0.0f;
    g_lqrX = 0.0f;
  }
  g_lqrPrevUp = upNow;
  if (g_lqrScale == 0.0f) state |= 0x08;
  if (!upNow) {
    g_lqrX = 0.0f;
    g_lqrLastMs = now;
    g_lqrGateAllowed = false;
    g_lqrGateSinceMs = 0;
  }
  float thDeg = pitch + balance_offset + g_lqrTrimDeg + g_trimInt;
  bool gateOk = !upNow;
  if (upNow && g_lqrScale > 0.0f) {
    float absAngle = fabsf(thDeg);
    if (g_lqrGateAllowed) {
      if (absAngle > LQR_EXIT_ANGLE_DEG) {
        g_lqrGateAllowed = false;
        g_lqrGateSinceMs = 0;
      }
    } else if (absAngle < LQR_ENTER_ANGLE_DEG) {
      if (g_lqrGateSinceMs == 0) g_lqrGateSinceMs = now;
      if ((uint32_t)(now - g_lqrGateSinceMs) >= LQR_ENTER_DWELL_MS) {
        g_lqrGateAllowed = true;
      }
    } else {
      g_lqrGateSinceMs = 0;
    }
    gateOk = g_lqrGateAllowed;
    if (!gateOk) {
      g_lqrX = 0.0f;
      g_lqrLastMs = now;
      state |= 0x02;
    }
  }
  if (g_lqrScale > 0.0f && gateOk) {
    float vMs = -((motor1_vel + motor2_vel) * 0.5f) / LQR_GEAR * LQR_R_M;
    bool outputValid = true;
    if (upNow) {
      float dt = (now - g_lqrLastMs) * 0.001f;
      float nextX = g_lqrX + vMs * dt;
      if (nextX > LQR_X_LIMIT_M) { nextX = LQR_X_LIMIT_M; state |= 0x04; }
      if (nextX < -LQR_X_LIMIT_M) { nextX = -LQR_X_LIMIT_M; state |= 0x04; }
      g_lqrX = nextX;
      if (fabsf(g_lqrX) >= LQR_X_LIMIT_M - 1e-6f) state |= 0x04;
      if (fabsf(vMs) > TRIM_DEAD_MPS) {
        g_trimInt += KI_TRIM * vMs * dt;
        if (g_trimInt > TRIM_LIMIT_DEG) g_trimInt = TRIM_LIMIT_DEG;
        if (g_trimInt < -TRIM_LIMIT_DEG) g_trimInt = -TRIM_LIMIT_DEG;
      }
    }
    if (outputValid) {
      float thRad = thDeg * PI / 180.0f;
      float thdotRad = gyroY * PI / 180.0f;
      float weighted = g_lqrK[0] * thRad +
                       g_lqrK[1] * thdotRad +
                       g_lqrK[2] * g_lqrX +
                       g_lqrK[3] * vMs;
      lqrOutput = -weighted * g_lqrScale;
      lqrEnabled = true;
      state |= 0x01;
    }
  }
  g_lqrLastMs = now;
  g_lqrState = state;
  portEXIT_CRITICAL(&g_lqrMux);

  // 开启轮速环
  motor1_target_vel = -vel_kp * (forwardBackward  - ((motor1_vel  + motor2_vel) / 2)) ;
  // motor2_target_vel = (-vel_kp * ((forwardBackward/2 )  - (motor1_vel  + motor2_vel) / 2));

  if (lqrEnabled) {
    wheel_motor1_target = clampToRange(lqrOutput, -5.0f, 5.0f);
  } else {
    wheel_motor1_target = clampToRange((balance_kp * (motor1_target_vel - pitch - balance_offset - remoteBalanceOffset) + balance_kd * gyroY), -5, 5);
  }
  // wheel_motor2_target = clampToRange((balance_kp * (motor2_target_vel - pitch - balance_offset - remoteBalanceOffset) + balance_kd * gyroY), -10, 10);

  wheel_motor2_target =  wheel_motor1_target;

  wheel_motor1_target = -wheel_motor1_target - 0.32 * steering;
  wheel_motor2_target = -wheel_motor2_target + 0.32 * steering;

  float lim = (g_speedLimitOverride > 0.0f) ? g_speedLimitOverride : (float)speed_limit;
  wheel_motor1_target = clampToRange(wheel_motor1_target, -lim, lim);
  wheel_motor2_target = clampToRange(wheel_motor2_target, -lim, lim);

}

void pidSetGains(float vk, float bk, float bd, float rk) {
  vel_kp = vk;
  balance_kp = bk;
  balance_kd = bd;
  robot_kp = rk;
}




//PID线性拟合函数
PIDValues  interpolatePID(int y_height) {
  if(Shake_shoulder == 0)
  {
      // 已知数据点
      float y0 = 0, y1 = 60, y2 = 120;
      PIDValues pid0 = {-1.25,-0.203, 0.075, 3.0};
      PIDValues pid1 = {-1.55,-0.193, 0.068, 3.5};
      PIDValues pid2 = {-1.25,-0.185, 0.060, 4.3};
      PIDValues result;
      if (y_height <= y1) 
      {
          speed_limit = 5;
          float t = (y_height - y0) / (y1 - y0);
          vel_kp = pid0.linear_vel_kp + t * (pid1.linear_vel_kp - pid0.linear_vel_kp);
          balance_kp = pid0.linear_balance_kp + t * (pid1.linear_balance_kp - pid0.linear_balance_kp);
          balance_kd = pid0.linear_balance_kd + t * (pid1.linear_balance_kd - pid0.linear_balance_kd);
          robot_kp = pid0.linear_robot_kp + t * (pid1.linear_robot_kp - pid0.linear_robot_kp);
          if(abs(forwardBackward) > 0.5) vel_kp = vel_kp / 2.7f;
      } 
      else
      {
          speed_limit = 3;
          float t = (y_height - y1) / (y2 - y1);
          vel_kp = pid1.linear_vel_kp + t * (pid2.linear_vel_kp - pid1.linear_vel_kp);
          balance_kp = pid1.linear_balance_kp + t * (pid2.linear_balance_kp - pid1.linear_balance_kp);
          balance_kd = pid1.linear_balance_kd + t * (pid2.linear_balance_kd - pid1.linear_balance_kd);
          robot_kp = pid1.linear_robot_kp + t * (pid2.linear_robot_kp - pid1.linear_robot_kp);
          if(abs(forwardBackward) > 0.5) vel_kp = vel_kp / 1.7f;
      }
      return result;
  }
}

//PID串口调参函数
String serialReceiveUserCommand()
{
  static String received_chars;
  String command = "";
  while (Serial.available())
  {
    char inChar = (char)Serial.read();
    received_chars += inChar;
    if (inChar == '\n')
    {
      command = received_chars;
      int commaPosition = command.indexOf(',');
      int newlinePosition = command.indexOf('\n');
      if (commaPosition != -1 && newlinePosition != -1) //给的第一个值
      {
        String firstParam = command.substring(0, commaPosition);
        vel_kp = firstParam.toDouble(); //速度环Kp
        Serial.print("vel_kp:");
        Serial.println(vel_kp);

        String secondParamStr = command.substring(commaPosition + 1, newlinePosition);
        int secondCommaPosition = secondParamStr.indexOf(',');
        if (secondCommaPosition != -1) //如果给三个值
        {
          balance_kp = secondParamStr.substring(0, secondCommaPosition).toDouble();//直立环Kp
          balance_kd = secondParamStr.substring(secondCommaPosition + 1).toDouble();//直立环Kd
        }
        else //如果只给两个值
        {
          robot_kp = secondParamStr.toDouble();
        }
        Serial.print("balance_kp:");
        Serial.println(balance_kp,3);
        Serial.print("balance_kd:");
        Serial.println(balance_kd,3);
        Serial.print("robot_kp:");
        Serial.println(robot_kp,3);
      }
      received_chars = "";
    }
  }
  return command;
}

// 限幅函数
float clampToRange(float value, float minVal, float maxVal)
{
  if (value < minVal)
    return minVal;
  if (value > maxVal)
    return maxVal;
  return value;
}
