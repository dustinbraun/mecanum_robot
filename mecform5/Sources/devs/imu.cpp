#include "imu.h"
#include "imu_i2c.h"

#include "FreeRTOS/FreeRTOS.h"
#include "FreeRTOS/task.h"

namespace mecbase {
namespace devs {
namespace imu {
namespace {

const uint8_t k_NDOF = 0x0C;
const uint8_t k_CONFIGMODE = 0x00;

const uint8_t k_PWR_MODE = 0x3E;
const uint8_t k_PAGE_ID = 0x07;
const uint8_t k_CHIP_ID = 0x00;
const uint8_t k_OPR_MODE = 0x3D;
const uint8_t k_EUL_Pitch_MSB = 0x1F;
const uint8_t k_EUL_Pitch_LSB = 0x1E;
const uint8_t k_EUL_Roll_MSB = 0x1D;
const uint8_t k_EUL_Roll_LSB = 0x1C;
const uint8_t k_EUL_Heading_MSB = 0x1B;
const uint8_t k_EUL_Heading_LSB = 0x1A;
const uint8_t k_ST_STATUS = 0x36;
const uint8_t k_SYS_TRIGGER = 0x3F;
const uint8_t k_SYS_STATUS = 0x39;
const uint8_t k_SYS_ERR = 0x3A;
const uint8_t k_CALIB_STAT = 0x35;
const uint8_t k_QUA_Data_w_LSB = 0x20;

} // namespace

void init() {
  vTaskDelay(500);
  imu_i2c::tx(k_OPR_MODE, k_NDOF);
  vTaskDelay(500);
}

void read(float& x, float& y, float &z) {

}

void read(int16_t& x, int16_t& y, int16_t& z) {
  uint8_t data[6];
  imu_i2c::rx(k_EUL_Heading_LSB, data, 6);
  x = ((int)data[0])|(((int)data[1])<<8);
  y = ((int)data[2])|(((int)data[3])<<8);
  z = ((int)data[4])|(((int)data[5])<<8);
}

uint8_t get_status() {
  return imu_i2c::rx(k_ST_STATUS);
}

// 1 Quat = 2^14
void get_orientation(utx::Quaternion& orientation) {
  uint8_t buffer[8];
  imu_i2c::rx(k_QUA_Data_w_LSB, buffer, 8);
  int16_t w = ((int16_t)buffer[0])|(((int16_t)buffer[1])<<8);
  int16_t x = ((int16_t)buffer[2])|(((int16_t)buffer[3])<<8);
  int16_t y = ((int16_t)buffer[4])|(((int16_t)buffer[5])<<8);
  int16_t z = ((int16_t)buffer[8])|(((int16_t)buffer[7])<<8);
  orientation.m_w = static_cast<float>(w)/16384.0f;
  orientation.m_x = static_cast<float>(x)/16384.0f;
  orientation.m_y = static_cast<float>(y)/16384.0f;
  orientation.m_z = static_cast<float>(z)/16384.0f;
}

// x: roll
// y: pitch
// z: yaw
void get_orientation(float& x, float& y, float &z) {
  uint8_t buffer[6];
  //imu_i2c::get_data(buffer);
  imu_i2c::rx(k_EUL_Heading_LSB, buffer, 6);
  int16_t iz = ((uint16_t)buffer[0])|(((uint16_t)buffer[1])<<8);
  int16_t ix = ((uint16_t)buffer[2])|(((uint16_t)buffer[3])<<8);
  int16_t iy = ((uint16_t)buffer[4])|(((uint16_t)buffer[5])<<8);
  x = ((float)ix)/16.0f;
  y = ((float)iy)/16.0f;
  z = ((float)iz)/16.0f;
}

} // namespace imu
} // namespace devs
} // namespace mecbase
