#include "can.h"

MIT MITCtrlParam;
// 左腿关节电机MIT控制
MIT LeftFronMITCtrlParam;
MIT LeftRearMITCtrlParam;

// 右腿关节电机MIT控制
MIT RightFronMITCtrlParam;
MIT RightRearMITCtrlParam;
float t;
uint32_t prev_ts;
uint16_t printCount = 0;
int motorIndex = 0;                            // 当前启动的电机索引
unsigned long lastSendTime = 0; // 记录上次发送时间
float Am_kp = 0;

uint8_t printFlag = 0;
float Pos_Kp = 20; //位置增益 20
float Vel_Kp = 1.5; //速度增益 1.5

// 定义腿部标识和对应的控制参数
struct LegCommand
{
  uint8_t id;         // CAN ID
  MIT &control_param; // 对应的控制参数
};


void CAN_Control()
{
  unsigned long currentTime = millis(); // 获取当前时间

  recCANMessage(); // CAN接收函数
  t += 0.0001f;

  MITCtrlParam.pos = 0;
  MITCtrlParam.vel = 0;
  MITCtrlParam.kp = 0;
  MITCtrlParam.kd = 0;
  MITCtrlParam.tor = 0;
  // 左腿关节电机1 控制参数  pos正  MIT协议为左后腿
  LeftFronMITCtrlParam.pos = 1 * motorLeftFront; // 28 - motorLeftRear motorLeftFront
  LeftFronMITCtrlParam.vel = 0;
  LeftFronMITCtrlParam.kp =Pos_Kp + Am_kp;
  LeftFronMITCtrlParam.kd = Vel_Kp;
  LeftFronMITCtrlParam.tor = 0;
  // 左腿关节电机2 控制参数 pos负 控制升高降低  MIT协议为左前腿
  LeftRearMITCtrlParam.pos = 1 * motorLeftRear; //-23 + motorLeftFront
  LeftRearMITCtrlParam.vel = 0;
  LeftRearMITCtrlParam.kp =Pos_Kp + Am_kp;
  LeftRearMITCtrlParam.kd = Vel_Kp;
  LeftRearMITCtrlParam.tor = 0;

  // 右腿关节电机1 控制参数
  RightFronMITCtrlParam.pos = motorRightFront ;
  RightFronMITCtrlParam.vel = 0;
  RightFronMITCtrlParam.kp = Pos_Kp + Am_kp;
  RightFronMITCtrlParam.kd = Vel_Kp;
  RightFronMITCtrlParam.tor = 0;
  // 右腿关节电机2 控制参数
  RightRearMITCtrlParam.pos = motorRightRear;//motorRightRear
  RightRearMITCtrlParam.vel = 0;
  RightRearMITCtrlParam.kp = Pos_Kp + Am_kp;
  RightRearMITCtrlParam.kd = Vel_Kp;
  RightRearMITCtrlParam.tor = 0;

  uint32_t current_ts = micros();
  if (current_ts - prev_ts >= 1000) // 1s 1000000
  {                                 // 1ms
    printCount++;
    if (printCount >= 200)
    {
      printCount = 0;
      sendNum = 0;
      recNum = 0;
    }
    //打印关节电机电角度 1 2 3 4
    if(printFlag) Serial.printf("%.2f,%.2f,%.2f,%.2f\n", devicesState[0].pos, devicesState[1].pos, devicesState[2].pos,devicesState[3].pos);
    prev_ts = current_ts;   
  }

  if (currentTime - lastSendTime >= SEND_INTERVAL)
  {
    // 发送命令
    sendMITCommand(0x02, LeftRearMITCtrlParam);
    sendMITCommand(0x01, RightRearMITCtrlParam);
    sendMITCommand(0x03, RightFronMITCtrlParam);
    sendMITCommand(0x04, LeftFronMITCtrlParam);
    lastSendTime = currentTime; // 更新最后发送时间
  }
}


// 内部启动指定电机
void startMotor(int motorIndex)
{
  switch (motorIndex)
  {
  case 0:
    enable(0x01); // 启用设备
    Serial.println("Motor 1 started!");
    break;
  case 1:
    enable(0x02); // 启用设备
    Serial.println("Motor 2 started!");
    break;
  case 2:
    enable(0x03); // 启用设备
    Serial.println("Motor 3 started!");
    break;
  case 3:
    enable(0x04); // 启用设备
    Serial.println("Motor 4 started!");
    break;
  default:
    break;
  }
}


void enableMotor()
{
  for(int i =0;i<4;i++){
      Serial.println("...");
      clearError(motorIndex);           // 先清错，再使能
      startMotor(motorIndex);           // 启动当前索引的电机
      motorIndex++;                     // 准备启动下一个电机
      delay(100);
  }
}

void posInit()
{

  setZero(0x01);
  setZero(0x02);
  setZero(0x03);
  setZero(0x04); 

}

