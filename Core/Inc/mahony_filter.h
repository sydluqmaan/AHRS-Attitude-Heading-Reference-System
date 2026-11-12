#ifndef MAHONY_FILTER_H
#define MAHONY_FILTER_H

#include <stdint.h>

typedef struct{

    float orientation[4];

    float kp_accel;
    float ki_accel;
    float e_int_accel[3];
    float e_int_limit_accel;

    float kp_mag;
    float ki_mag;
    float e_mag[3];
    float e_int_mag[3];
    float e_int_limit_mag;

} Mahony_Filter;

void Mahony_Filter_init(Mahony_Filter * filter, float kp_accel, float ki_accel, float e_int_limit_accel, float kp_mag, float ki_mag, float e_int_limit_mag);
void mahony_update_imu(Mahony_Filter * filter, float * gyro, float * acceleration, float dt_s);
void mahony_update_magnetometer(Mahony_Filter * filter, float * magnetometer, float dt_s);

#endif
