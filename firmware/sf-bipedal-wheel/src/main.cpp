#include <Arduino.h>
#include <Wire.h>
#include "MPU6050.h"
#include "bipedal_data.h"
#include "CAN_comm.h"
#include "config.h"
#include <WiFi.h>
#include <WiFiUdp.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ppm.h"
#include "Motor.h"
#include "robot.h"
#include "can.h"
#include "pid.h"
#include "WS2812.h"
#include "PS2.h"
#include "telemetry.h"   // WiFi UDP 遥测


#define _constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt))) // 限幅函数
#define PIN        0
#define NUMPIXELS 62
#define GYRO_CALIBRATE 1          // 0 = 关闭标定（调试时可临时跳过等待）
#define GYRO_Y_LPF_ALPHA_DEFAULT 0.005f
#define WHEEL_DEBUG_EN 0          // 1 = 打印每 200 ms 的轮速调试

Adafruit_NeoPixel pixels(NUMPIXELS, PIN, NEO_GRB + NEO_KHZ800);
MPU6050 mpu6050 = MPU6050(Wire);//实例化MPU6050
hw_timer_t *timer = NULL; // Timer for accurate pulse width measurement
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;
int cnt;
float gyroY_raw = 0;   // 减零偏后、未低通滤波
static volatile uint32_t g_imuLoops = 0;
volatile float g_gyroYAlpha = GYRO_Y_LPF_ALPHA_DEFAULT;
volatile bool g_manualPid = false;
void IMUTask(void *pvParameters);
void testdataprint(); //调试打印函数
void Open_thread_function();//启动线程


void setup()
{
   Wire.begin(1, 2, 400000UL);//初始化IIC
  Serial.begin(115200);//初始化调试串口
   mpu6050.begin(); //初始化MPU陀螺仪

   // 陀螺零偏标定：必须在 IMU 线程启动前完成，否则两者抢 I2C 总线
   // 标定期间板子必须静止（约 2.5 秒），否则标定结果无效
#if GYRO_CALIBRATE
   Serial.println("[IMU] 正在标定陀螺零偏，请保持静止…");
   bool gyroCalibrationOk = mpu6050.calcGyroOffsets(true, 500, 500);
   float gx = mpu6050.getGyroXoffset();
   float gy = mpu6050.getGyroYoffset();
   float gz = mpu6050.getGyroZoffset();
   Serial.printf("[IMU] offset X=%.2f Y=%.2f Z=%.2f\n", gx, gy, gz);
   if (gyroCalibrationOk) {
      Serial.println("[IMU] 标定完成");
   } else {
      Serial.println("[IMU] !! 标定异常，请检查静止状态或 IMU 接线后重新上电");
   }
#endif

   telemetryInit(); //WiFi UDP 遥测（热点 SF-WheelBot / 密码 12345678 / 端口 8888）
   Open_thread_function();//启动线程
  CANInit(); // 初始化CAN
  ps2Init();
  motorInit();
  delay(1000);
  // ---- 使能门禁（T19）：标定无效时拒绝使能；姿态/角速度仅告警 ----
  {
    const float SAFE_PITCH_MAX = 15.0f;   // 度，超过视为机身明显歪斜
    const float SAFE_ROLL_MAX  = 15.0f;   // 度，侧翻同样禁止使能
    const float SAFE_GYRO_MAX  = 20.0f;   // deg/s，超过视为正在被搬动
    bool calibOk = mpu6050.getGyroOffsetsValid();
    bool levelOk = fabsf(pitch) <= SAFE_PITCH_MAX;
    bool rollOk  = fabsf(roll) <= SAFE_ROLL_MAX;
    bool stillOk = fabsf(gyroY) <= SAFE_GYRO_MAX;

    Serial.printf("[SAFE] pitch=%.1f roll=%.1f gyroY=%.1f calib=%d -> ",
                  pitch, roll, gyroY, (int)calibOk);
    if (!levelOk) Serial.print("警告:pitch超限 ");
    if (!rollOk)  Serial.print("警告:roll超限 ");
    if (!stillOk) Serial.print("警告:gyroY超限 ");

    if (calibOk) {
      Serial.println("OK，标定有效，允许使能");
      enableMotor();
    } else {
      Serial.println("拒绝使能（陀螺标定无效，请放稳后重新上电）");
    }
  }
  //posInit(); // 设置电机0位
  delay(1000);
}

unsigned long lastPs2Time = 0; 
void loop()
{ 
  if (telemetryTakeClearErrorRequest()) {
    for (uint8_t id = 1; id <= 4; id++) clearError(id);
  }

  if (!g_manualPid) interpolatePID(ZeparamremoteValue);
  wheel_control();       
  CAN_Control();         
  jump_control();        
  inverseKinematics();   
  robot_control();      
  sendMotorTargets(up_start * wheel_motor1_target, up_start * wheel_motor2_target);  

  // ---- 遥测快照（只做一次结构体赋值，不参与控制） ----
  TelemetryFrame tf;
  tf.pitch   = pitch;
  tf.gyroY   = gyroY;
  tf.gyroY_raw = gyroY_raw;
  tf.roll    = roll;
  tf.gyroZ   = gyroZ;
  tf.fb      = forwardBackward;
  tf.steer   = steering;
  tf.legH    = (float)ZeparamremoteValue;
  tf.w1t     = wheel_motor1_target;
  tf.w2t     = wheel_motor2_target;
  tf.vel1    = motor1_vel;
  tf.vel2    = motor2_vel;
  tf.q1      = motorRightRear;    // CAN ID 0x01
  tf.q2      = motorLeftRear;     // CAN ID 0x02
  tf.q3      = motorRightFront;   // CAN ID 0x03
  tf.q4      = motorLeftFront;    // CAN ID 0x04
  tf.t_ms    = millis();
  tf.up_start= (int8_t)up_start;
  tf.eh_flag = (int8_t)EH_rollflag;
  tf.gyro_ok = mpu6050.getGyroOffsetsValid() ? 1 : 0;
  tf.gyroY_off = mpu6050.getGyroYoffset();
  tf.imu_cnt = g_imuLoops;
  for (int i = 0; i < 4; i++) {
    tf.err[i] = devicesState[i].err;
    tf.tmos[i] = devicesState[i].tmos;
    tf.tmot[i] = devicesState[i].tmot;
    tf.q_fb[i] = devicesState[i].pos;
    tf.dq_fb[i] = devicesState[i].vel;
    tf.rx_cnt[i] = g_rxCnt[i + 1];
  }
  tf.can_tx_fail = g_canTxFail;
  tf.rx_missed = g_rxMissed;
  tf.rx_fill = g_rxFillAfterDrain;
  lqrGetStatus(tf.lqr_state, tf.x_pos_mm, tf.trim_int);
  telemetryPublish(tf);

  unsigned long now = millis();
#if WHEEL_DEBUG_EN
  static unsigned long lastWheelDebug = 0;
  if (now - lastWheelDebug >= 200) {
    lastWheelDebug = now;
    Serial.printf("WHEEL_DEBUG up_start=%d forward=%.2f target1=%.2f target2=%.2f vel1=%.2f vel2=%.2f\n",
                  up_start, forwardBackward, wheel_motor1_target, wheel_motor2_target, motor1_vel, motor2_vel);
  }
#endif
  if (now - lastPs2Time > 20) {
    lastPs2Time = now;
    PS2_switch(); 
    mapPs2ToRobotControl();    
    // testdataprint();     
  }
}

// 测试数据打印函数 用于打印调试相关数据
void testdataprint()
{
  if (cnt++ > 5000)
  {
    cnt = 0;
    Serial.print(gyroZ);
    Serial.print("\t");
    Serial.print(pitch);
    Serial.print("\t");
    Serial.print(gyroY);
    Serial.print("\t");
    Serial.println(ZeparamremoteValue);
  }
}
//启动线程
void Open_thread_function() 
{
    // 陀螺仪读取任务进程
    xTaskCreatePinnedToCore(
        IMUTask,   // 任务函数
        "IMUTask", // 任务名称
        4096,      // 堆栈大小
        NULL,      // 传递的参数
        1,         // 任务优先级
        NULL,      // 任务句柄
        1          // 运行在核心 1
    );
}

// 陀螺仪数据读取
void IMUTask(void *pvParameters) 
{
  gyroY = mpu6050.getGyroY();  // 第一次读出来作为初值
  roll = mpu6050.getAngleX();
  while (true) 
  {
    g_imuLoops++;
    mpu6050.update();
    pitch = mpu6050.getAngleY();
    yaw = mpu6050.getAngleZ();
    gyroX = mpu6050.getGyroX();
    gyroZ = mpu6050.getGyroZ();
    // 这里是设置一定死区 避免数据的波动
    if (gyroZ > -8 && gyroZ < 8) gyroZ = 0;
    roll = lowPassFilter(mpu6050.getAngleX(), roll, 0.05);
    gyroY_raw = mpu6050.getGyroY();                        // 滤波前，供对比
    gyroY = lowPassFilter(gyroY_raw, gyroY, g_gyroYAlpha);

  }
}
