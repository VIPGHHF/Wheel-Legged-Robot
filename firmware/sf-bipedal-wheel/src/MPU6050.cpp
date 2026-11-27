#include "MPU6050.h"
#include "Arduino.h"
#include <math.h>

static constexpr float ACC_TAU_SECONDS = 0.036f;

MPU6050::MPU6050(TwoWire &w){
  wire = &w;
  accCoef = 0.02f;
  gyroCoef = 0.98f;
  gyroXoffset = 0;
  gyroYoffset = 0;
  gyroZoffset = 0;
  gyroOffsetsValidFlag = false;
  interval = 0;
  preIntervalUs = 0;
}

MPU6050::MPU6050(TwoWire &w, float aC, float gC){
  wire = &w;
  accCoef = aC;
  gyroCoef = gC;
  gyroXoffset = 0;
  gyroYoffset = 0;
  gyroZoffset = 0;
  gyroOffsetsValidFlag = false;
  interval = 0;
  preIntervalUs = 0;
}

void MPU6050::begin(){
  writeMPU6050(MPU6050_SMPLRT_DIV, 0x00);
  writeMPU6050(MPU6050_CONFIG, 0x00);
  writeMPU6050(MPU6050_GYRO_CONFIG, 0x08);
  writeMPU6050(MPU6050_ACCEL_CONFIG, 0x00);
  writeMPU6050(MPU6050_PWR_MGMT_1, 0x01);
  preIntervalUs = millis();   // 二分诊断临时版
  this->update();
  angleGyroX = 0;
  angleGyroY = 0;
  angleX = this->getAccAngleX();
  angleY = this->getAccAngleY();
}

void MPU6050::writeMPU6050(byte reg, byte data){
  wire->beginTransmission(MPU6050_ADDR);
  wire->write(reg);
  wire->write(data);
  wire->endTransmission();
}

byte MPU6050::readMPU6050(byte reg) {
  wire->beginTransmission(MPU6050_ADDR);
  wire->write(reg);
  wire->endTransmission(true);
  wire->requestFrom(MPU6050_ADDR, 1);
  byte data =  wire->read();
  return data;
}

void MPU6050::setGyroOffsets(float x, float y, float z){
  gyroXoffset = x;
  gyroYoffset = y;
  gyroZoffset = z;
}

bool MPU6050::calcGyroOffsets(bool console, uint16_t delayBefore, uint16_t delayAfter){
  float x = 0, y = 0, z = 0;
  float x2 = 0, y2 = 0, z2 = 0;
	int16_t rx, ry, rz;
  uint16_t validSamples = 0;
  uint8_t consecutiveFailures = 0;
  gyroOffsetsValidFlag = false;

  delay(delayBefore);
	if(console){
    Serial.println();
    Serial.println("========================================");
    Serial.println("Calculating gyro offsets");
    Serial.print("DO NOT MOVE MPU6050");
  }
  for(int i = 0; i < 3000; i++){
    if(console && i % 1000 == 0){
      Serial.print(".");
    }
    wire->beginTransmission(MPU6050_ADDR);
    wire->write(0x43);
    int txResult = wire->endTransmission(false);
    size_t rxCount = wire->requestFrom((int)MPU6050_ADDR, 6);
    if (txResult != 0 || rxCount != 6) {
      consecutiveFailures++;
      if (consecutiveFailures >= 10) break;
      continue;
    }
    consecutiveFailures = 0;

    rx = wire->read() << 8 | wire->read();
    ry = wire->read() << 8 | wire->read();
    rz = wire->read() << 8 | wire->read();

    float gx = ((float)rx) / 65.5f;
    float gy = ((float)ry) / 65.5f;
    float gz = ((float)rz) / 65.5f;
    x += gx;  y += gy;  z += gz;
    x2 += gx * gx;  y2 += gy * gy;  z2 += gz * gz;
    validSamples++;
  }

  if (validSamples < 2700) {
    if (console) {
      Serial.printf("\n[IMU] 标定失败：有效样本 %u/3000，I2C 读取不稳定\n", (unsigned)validSamples);
      Serial.println("[IMU] 未采用本次零偏，请检查 IMU 接线后重新上电");
      delay(delayAfter);
    }
    return false;
  }

  float meanX = x / validSamples;
  float meanY = y / validSamples;
  float meanZ = z / validSamples;

  float gxVar = fmaxf(0.0f, x2 / validSamples - meanX * meanX);
  float gyVar = fmaxf(0.0f, y2 / validSamples - meanY * meanY);
  float gzVar = fmaxf(0.0f, z2 / validSamples - meanZ * meanZ);
  float gxStd = sqrtf(gxVar);
  float gyStd = sqrtf(gyVar);
  float gzStd = sqrtf(gzVar);

  // 标定有效性判据（2026-11-21 22:16 修订）
  // 1) 是否静止看 STD，不看均值：均值大不代表标定失败，只代表个体零偏大
  // 2) 均值只作“传感器故障”的硬上限，且必须给得足够宽
  const float BIAS_FAULT_MAX = 40.0f;   // °/s，超过视为传感器故障
  const float BIAS_WARN      = 10.0f;   // °/s，超过仅告警，仍采纳
  const float STD_MAX        = 3.0f;    // °/s，超过视为标定期间被扰动

  bool biasOk = fabsf(meanX) <= BIAS_FAULT_MAX &&
                fabsf(meanY) <= BIAS_FAULT_MAX &&
                fabsf(meanZ) <= BIAS_FAULT_MAX;
  bool stableOk = gxStd <= STD_MAX && gyStd <= STD_MAX && gzStd <= STD_MAX;
  gyroOffsetsValidFlag = biasOk && stableOk;

  if(console){
    Serial.println();
    Serial.println(gyroOffsetsValidFlag ? "Done!" : "Calibration rejected!");
    Serial.print("X : ");Serial.println(meanX);
    Serial.print("Y : ");Serial.println(meanY);
    Serial.print("Z : ");Serial.println(meanZ);
    Serial.printf("STD: X=%.2f Y=%.2f Z=%.2f\n", gxStd, gyStd, gzStd);
    if (gyroOffsetsValidFlag &&
        (fabsf(meanX) > BIAS_WARN || fabsf(meanY) > BIAS_WARN || fabsf(meanZ) > BIAS_WARN)) {
      Serial.println("[IMU] 注意：零偏偏大但已采纳（个体差异，非故障）");
    }
    if (!gyroOffsetsValidFlag) {
      Serial.println("[IMU] !! 标定异常，可能被扰动或 IMU 异常；未采用本次零偏");
    }
    Serial.print("========================================");
		delay(delayAfter);
	}

  if (gyroOffsetsValidFlag) {
    gyroXoffset = meanX;
    gyroYoffset = meanY;
    gyroZoffset = meanZ;
  } else {
    gyroXoffset = 0;
    gyroYoffset = 0;
    gyroZoffset = 0;
  }
  return gyroOffsetsValidFlag;
}

void MPU6050::update(){
	wire->beginTransmission(MPU6050_ADDR);
	wire->write(0x3B);
	wire->endTransmission(false);
	wire->requestFrom((int)MPU6050_ADDR, 14);

  rawAccX = wire->read() << 8 | wire->read();
  rawAccY = wire->read() << 8 | wire->read();
  rawAccZ = wire->read() << 8 | wire->read();
  rawTemp = wire->read() << 8 | wire->read();
  rawGyroX = wire->read() << 8 | wire->read();
  rawGyroY = wire->read() << 8 | wire->read();
  rawGyroZ = wire->read() << 8 | wire->read();

  temp = (rawTemp + 12412.0) / 340.0;

  accX = ((float)rawAccX) / 16384.0;
  accY = ((float)rawAccY) / 16384.0;
  accZ = ((float)rawAccZ) / 16384.0;

  angleAccX = atan2(accY, accZ + abs(accX)) * 360 / 2.0 / PI;
  angleAccY = atan2(accX, accZ + abs(accY)) * 360 / -2.0 / PI;

  gyroX = ((float)rawGyroX) / 65.5;
  gyroY = ((float)rawGyroY) / 65.5;
  gyroZ = ((float)rawGyroZ) / 65.5;

  gyroX -= gyroXoffset;
  gyroY -= gyroYoffset;
  gyroZ -= gyroZoffset;

  // ==== 二分诊断临时版：回退 T16，恢复 millis 时基 + 固定系数（保留 T4）====
  uint32_t nowMs = millis();
  interval = (nowMs - preIntervalUs) * 0.001f;
  preIntervalUs = nowMs;

  angleGyroX += gyroX * interval;
  angleGyroY += gyroY * interval;
  angleGyroZ += gyroZ * interval;

  angleX = gyroCoef * (angleX + gyroX * interval) + accCoef * angleAccX;
  angleY = gyroCoef * (angleY + gyroY * interval) + accCoef * angleAccY;
  angleZ = angleGyroZ;

}
