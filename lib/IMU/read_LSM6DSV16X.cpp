#include <Arduino.h>

#include "read_LSM6DSV16X.h"
#include "LSM6DSV16X_regs.h"
#include "MMC5603_regs.h"

static const uint8_t LSM6DSV16X_WHO_AM_I_VALUE = 0x70;

bool setup_LSM6DSV16X_basic(LSM6DSV16XSensor &sensor) {
  uint8_t who_am_i = 0;

  if (sensor.begin() != LSM6DSV16X_OK) {
    return false;
  }

  delay(10);

  if (sensor.ReadID(&who_am_i) != LSM6DSV16X_OK || who_am_i != LSM6DSV16X_WHO_AM_I_VALUE) {
    return false;
  }

  sensor.Set_X_Power_Mode(LSM6DSV16X_ACC_HIGH_PERFORMANCE_MODE);
  sensor.Set_G_Power_Mode(LSM6DSV16X_GYRO_HIGH_PERFORMANCE_MODE);
  sensor.Enable_X();
  sensor.Enable_G();

  sensor.Set_X_FS(LSM6DSV16X_16g);
  sensor.Set_G_FS(LSM6DSV16X_4000dps);
  sensor.FIFO_Set_Mode(LSM6DSV16X_BYPASS_MODE);

  sensor.Set_X_ODR(60.0f, LSM6DSV16X_ACC_HIGH_PERFORMANCE_MODE);
  sensor.Set_G_ODR(60.0f, LSM6DSV16X_GYRO_HIGH_PERFORMANCE_MODE);

  delay(10);
  return true;
}

bool setup_LSM6DSV16X(LSM6DSV16XSensor &sensor) {
  uint8_t who_am_i = 0;

  if (sensor.begin() != LSM6DSV16X_OK) {
    return false;
  }

  delay(10);

  if (sensor.ReadID(&who_am_i) != LSM6DSV16X_OK || who_am_i != LSM6DSV16X_WHO_AM_I_VALUE) {
    return false;
  }

  sensor.Set_X_Power_Mode(LSM6DSV16X_ACC_HIGH_PERFORMANCE_MODE);
  sensor.Set_G_Power_Mode(LSM6DSV16X_GYRO_HIGH_PERFORMANCE_MODE);
  sensor.Enable_X();
  sensor.Enable_G();

  sensor.Set_X_FS(LSM6DSV16X_16g);
  sensor.Set_G_FS(LSM6DSV16X_4000dps);

  sensor.FIFO_Set_Mode(LSM6DSV16X_BYPASS_MODE);

  sensor.Set_X_ODR(960.0f, LSM6DSV16X_ACC_HIGH_PERFORMANCE_MODE);
  sensor.Set_G_ODR(960.0f, LSM6DSV16X_GYRO_HIGH_PERFORMANCE_MODE);
  sensor.Set_SFLP_ODR(480.0f);
  sensor.Enable_Rotation_Vector();
  sensor.Enable_Gravity_Vector();
  sensor.Enable_Gyroscope_Bias();
  sensor.FIFO_Set_Mode(LSM6DSV16X_STREAM_MODE);

  delay(10);

  sensor.Write_Reg(REG_LSM6DSV16X_IF_CFG, 0b01000000);
  sensor.Write_Reg(REG_LSM6DSV16X_FUNC_CFG_ACCESS, 0b01000000);

  sensor.Write_Reg(REG_LSM6DSV16X_MASTER_CONFIG, 0b00000100);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_ADD, (MMC5603_I2C_ADDR << 1) | 0);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_SUBADD, REG_MMC5603_ODR);
  sensor.Write_Reg(REG_LSM6DSV16X_DATAWRITE_SLV0, 255);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_CONFIG, 0b10000000);
  delay(100);

  sensor.Write_Reg(REG_LSM6DSV16X_MASTER_CONFIG, 0b00000100);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_ADD, (MMC5603_I2C_ADDR << 1) | 0);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_SUBADD, REG_MMC5603_INT_CTR_0);
  sensor.Write_Reg(REG_LSM6DSV16X_DATAWRITE_SLV0, 0b10000000);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_CONFIG, 0b10000000);
  delay(100);

  sensor.Write_Reg(REG_LSM6DSV16X_MASTER_CONFIG, 0b00000100);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_ADD, (MMC5603_I2C_ADDR << 1) | 0);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_SUBADD, REG_MMC5603_INT_CTR_0);
  sensor.Write_Reg(REG_LSM6DSV16X_DATAWRITE_SLV0, 0b00100000);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_CONFIG, 0b10000000);
  delay(100);

  sensor.Write_Reg(REG_LSM6DSV16X_MASTER_CONFIG, 0b00000100);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_ADD, (MMC5603_I2C_ADDR << 1) | 0);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_SUBADD, REG_MMC5603_INT_CTR_1);
  sensor.Write_Reg(REG_LSM6DSV16X_DATAWRITE_SLV0, 0b00000011);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_CONFIG, 0b10000000);
  delay(100);

  sensor.Write_Reg(REG_LSM6DSV16X_MASTER_CONFIG, 0b00000100);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_ADD, (MMC5603_I2C_ADDR << 1) | 0);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_SUBADD, REG_MMC5603_INT_CTR_2);
  sensor.Write_Reg(REG_LSM6DSV16X_DATAWRITE_SLV0, 0b10011001);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_CONFIG, 0b10000000);
  delay(100);

  sensor.Write_Reg(REG_LSM6DSV16X_MASTER_CONFIG, 0b00000101);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_ADD, (MMC5603_I2C_ADDR << 1) | 1);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV1_ADD, (MMC5603_I2C_ADDR << 1) | 1);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_SUBADD, REG_MMC5603_X_OUT_0);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV1_SUBADD, REG_MMC5603_X_OUT_2);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV0_CONFIG, 0b10100110);
  sensor.Write_Reg(REG_LSM6DSV16X_SLV1_CONFIG, 0b00010011);
  delay(100);

  sensor.Write_Reg(REG_LSM6DSV16X_FUNC_CFG_ACCESS, 0b00000000);

  return true;
}

void read_magnetometer(LSM6DSV16XSensor &sensor, double mag_field[3]) {
  sensor.Write_Reg(REG_LSM6DSV16X_FUNC_CFG_ACCESS, 0b01000000);
  uint8_t data_ext[9];
  int j = 0;
  for (int reg_address = REG_LSM6DSV16X_SENSOR_HUB_1;
       reg_address < REG_LSM6DSV16X_SENSOR_HUB_1 + 9; reg_address++) {
    sensor.Read_Reg(reg_address, data_ext + j);
    j++;
  }
  sensor.Write_Reg(REG_LSM6DSV16X_FUNC_CFG_ACCESS, 0b00000000);

  int32_t x_raw = (uint32_t)data_ext[0] << 12 | (uint32_t)data_ext[1] << 4 |
                  (uint32_t)data_ext[6] >> 4;
  int32_t y_raw = (uint32_t)data_ext[2] << 12 | (uint32_t)data_ext[3] << 4 |
                  (uint32_t)data_ext[7] >> 4;
  int32_t z_raw = (uint32_t)data_ext[4] << 12 | (uint32_t)data_ext[5] << 4 |
                  (uint32_t)data_ext[8] >> 4;

  x_raw -= (uint32_t)1 << 19;
  y_raw -= (uint32_t)1 << 19;
  z_raw -= (uint32_t)1 << 19;

  mag_field[0] = (double)x_raw * 0.00625;
  mag_field[1] = (double)y_raw * 0.00625;
  mag_field[2] = (double)z_raw * 0.00625;
}

void read_imu(LSM6DSV16XSensor &sensor, int32_t accel[3], int32_t gyro[3]) {
  sensor.Get_X_Axes(accel);
  sensor.Get_G_Axes(gyro);
}

void read_imu_game_rotation_vector(LSM6DSV16XSensor &sensor, float quaternions[4],
                                   float gyroscope_bias[3], float gravity_vector[3]) {
  uint16_t fifo_samples = 0;
  uint8_t tag = 0;

  if (sensor.FIFO_Get_Num_Samples(&fifo_samples) != LSM6DSV16X_OK) {
    return;
  }

  for (uint16_t i = 0; i < fifo_samples; i++) {
    sensor.FIFO_Get_Tag(&tag);
    if (tag == TAG_LSM6DSV16X_SFLP_GAME_ROTATION_VECTOR) {
      sensor.FIFO_Get_Rotation_Vector(&quaternions[0]);
    } else if (tag == TAG_LSM6DSV16X_SFLP_GYROSCOPE_BIAS) {
      sensor.FIFO_Get_Gyroscope_Bias(&gyroscope_bias[0]);
    } else if (tag == TAG_LSM6DSV16X_SFLP_GRAVITY_VECTOR) {
      sensor.FIFO_Get_Gravity_Vector(&gravity_vector[0]);
    }
  }
}
