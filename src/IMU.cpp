/*
 * @Author: ELEGOO
 * @Date: 2025-01-14 11:59:09
 * @LastEditTime: 2026-01-14 16:07:48
 * @LastEditors: cd
 * @Description: Smart Robot Car V4.0 - Hardware Device Drivers Implementation / 智能机器人小车 V4.0 - 硬件设备驱动实现
 */
// Only enable NEC protocol to save flash and RAM / 仅启用 NEC 协议以节省 Flash 和 RAM
#define DECODE_NEC
#include <Arduino.h>
#include "Utils.h"
#include "IMU.h"
#include <MPU6050.h>
#include "Wire.h"

static MPU6050 accelgyro;

/*================ MPU6050 Driver / MPU6050 驱动 =================*/

bool IMU::init(void)
{
  Wire.begin();
  uint8_t chip_id = 0x00;
  uint8_t cout = 0;
  do
  {
    chip_id = accelgyro.getDeviceID();
    delay(10);
    cout += 1;
    if (cout > 10)
    {
      return true;
    }
  } while (chip_id == 0X00 || chip_id == 0XFF); //Ensure that the slave device is online（Wait forcibly to get the ID） / 确保从设备在线（强制等待获取 ID）
  accelgyro.initialize();
  return false;
}

void IMU::calibration(void)
{
  // Average many spaced samples while the car sits still / 小车静止时取多次间隔采样求平均
  const unsigned short times = 400;
  long sum = 0;
  for (unsigned short i = 0; i < times; i++)
  {
    sum += accelgyro.getRotationZ();
    delay(1);
  }
  gzo = (float)sum / times; //Calculate gyroscope offset / 计算陀螺仪偏移
  resetYaw();
}

void IMU::resetYaw(void)
{
  agz = 0;
  lastTime = micros();
}

void IMU::getEulerAngles(float *Yaw)
{
  unsigned long now = micros();
  dt = (now - lastTime) / 1000000.0;
  lastTime = now;
  // A long gap means nobody was reading (car idle), do not integrate leftover bias over it
  if (dt > 0.1)
  {
    dt = 0.1;
  }
  gz = accelgyro.getRotationZ();
  float rate = -(gz - gzo) / 131.0; // z-axis angular velocity (deg/s) / Z 轴角速度
  // Deadband on the rate, not the per-sample angle, so slow veering is still seen
  if (fabs(rate) < GYRO_DEADBAND_DPS)
  {
    rate = 0.0;
  }
  agz += rate * dt;
  *Yaw = agz;
}
