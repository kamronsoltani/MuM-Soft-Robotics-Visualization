#ifndef READ_LSM6DSV16X_H
#define READ_LSM6DSV16X_H

#include <LSM6DSV16XSensor.h>

bool setup_LSM6DSV16X_basic(LSM6DSV16XSensor &sensor);
bool setup_LSM6DSV16X(LSM6DSV16XSensor &sensor);
void read_imu(LSM6DSV16XSensor &sensor, int32_t accel[3], int32_t gyro[3]);
void read_imu_game_rotation_vector(LSM6DSV16XSensor &sensor, float quaternions[4],
                                   float gyroscope_bias[3], float gravity_vector[3]);
void read_magnetometer(LSM6DSV16XSensor &sensor, double mag_field[3]);

#endif
