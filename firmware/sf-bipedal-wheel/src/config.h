#ifndef _CONFIG_H_
#define _CONFIG_H_

#define CAN_ID  __int_reg[0]

extern float __float_reg[];
extern int __int_reg[];

typedef struct 
{
    float pos;
    float vel;
    float kp;
    float kd;
    float tor;
    float posMin = -12.56f;
    float posMax = 12.56f;
    float velMin = -45.0f;
    float velMax = 45.0f;
    float kpMin = 0.0f;
    float kpMax = 500.0f;
    float kdMin = 0.0f;
    float kdMax = 5.0f;
    float torMin = -18.0f;
    float torMax = 18.0f;
    uint8_t err  = 0;      // 电机错误位，原样保留
    uint8_t tmos = 0;      // MOS 温度原始字节
    uint8_t tmot = 0;      // 线圈温度原始字节
}MIT;

typedef struct{
  MIT MITData;
}controller;

typedef struct{

}motorconfig;

typedef struct{
  uint8_t deviceID;
  bool enable;
}MotorState;

#endif
