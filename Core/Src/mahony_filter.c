#include "mahony_filter.h"
#include <math.h>

static void quaternion_product(float * q1, float * q2, float * result){

	float r0 = (q1[0] * q2[0]) - (q1[1] * q2[1]) - (q1[2] * q2[2]) - (q1[3] * q2[3]);
	float r1 = (q1[0] * q2[1]) + (q1[1] * q2[0]) + (q1[2] * q2[3]) - (q1[3] * q2[2]);
	float r2 = (q1[0] * q2[2]) - (q1[1] * q2[3]) + (q1[2] * q2[0]) + (q1[3] * q2[1]);
	float r3 = (q1[0] * q2[3]) + (q1[1] * q2[2]) - (q1[2] * q2[1]) + (q1[3] * q2[0]);

	result[0] = r0;
	result[1] = r1;
	result[2] = r2;
	result[3] = r3;
}

static void quaternion_conjugate(float * quaternion, float * result){

	result[0] = quaternion[0];
	result[1] = -quaternion[1];
	result[2] = -quaternion[2];
	result[3] = -quaternion[3];

}

void Mahony_Filter_init(Mahony_Filter * filter, float kp_accel, float ki_accel, float e_int_limit_accel, float kp_mag, float ki_mag, float e_int_limit_mag){

    filter->kp_accel = kp_accel;
    filter->ki_accel = ki_accel;
    filter->e_int_limit_accel = e_int_limit_accel;

    filter->kp_mag = kp_mag;
	filter->ki_mag = ki_mag;
	filter->e_int_limit_mag = e_int_limit_mag;

	filter->e_mag[0] = 0.0f;
	filter->e_mag[1] = 0.0f;
	filter->e_mag[2] = 0.0f;

    filter->orientation[0] = 1.0f;
    filter->orientation[1] = 0.0f;
    filter->orientation[2] = 0.0f;
    filter->orientation[3] = 0.0f;

    filter->e_int_accel[0] = 0.0f;
    filter->e_int_accel[1] = 0.0f;
    filter->e_int_accel[2] = 0.0f;

    filter->e_int_mag[0] = 0.0f;
	filter->e_int_mag[1] = 0.0f;
	filter->e_int_mag[2] = 0.0f;
}

void mahony_update_imu(Mahony_Filter * filter, float * gyro, float * acceleration, float dt){

	float gyro_measurement[3] = {gyro[0], gyro[1], gyro[2]};
	float acceleration_measurement[3] = {acceleration[0], acceleration[1], acceleration[2]};

	// Calculate dt
	float dt_seconds = dt * 1e-6f;

	// Normalize acceleration measurement
	float acceleration_magnitude = sqrtf(acceleration_measurement[0] * acceleration_measurement[0] + acceleration_measurement[1] * acceleration_measurement[1] + acceleration_measurement[2] * acceleration_measurement[2]);

	if (acceleration_magnitude != 0.0f){

		acceleration_measurement[0] /= acceleration_magnitude;
		acceleration_measurement[1] /= acceleration_magnitude;
		acceleration_measurement[2] /= acceleration_magnitude;

		// ENU World Frame
		float gravity_vector[3];
		gravity_vector[0] = 2.0f * (filter->orientation[1] * filter->orientation[3] - filter->orientation[0] * filter->orientation[2]);
		gravity_vector[1] = 2.0f * (filter->orientation[0] * filter->orientation[1] + filter->orientation[2] * filter->orientation[3]);
		gravity_vector[2] = (filter->orientation[0] * filter->orientation[0]) - (filter->orientation[1] * filter->orientation[1]) - (filter->orientation[2] * filter->orientation[2]) + (filter->orientation[3] * filter->orientation[3]);

		// Calculate error vector
		float error_accel[3];
		error_accel[0] = (acceleration_measurement[1] * gravity_vector[2]) - (acceleration_measurement[2] * gravity_vector[1]);
		error_accel[1] = (acceleration_measurement[2] * gravity_vector[0]) - (acceleration_measurement[0] * gravity_vector[2]);
		error_accel[2] = (acceleration_measurement[0] * gravity_vector[1]) - (acceleration_measurement[1] * gravity_vector[0]);

		// Error integration
		filter->e_int_accel[0] += error_accel[0] * dt_seconds;
		filter->e_int_accel[1] += error_accel[1] * dt_seconds;
		filter->e_int_accel[2] += error_accel[2] * dt_seconds;

		for (int x = 0; x < 3; x++){
			if (filter->e_int_accel[x] > filter->e_int_limit_accel){
				filter->e_int_accel[x] = filter->e_int_limit_accel;
			}
			else if (filter->e_int_accel[x] < -filter->e_int_limit_accel){
				filter->e_int_accel[x] = -filter->e_int_limit_accel;
			}
		}

		// Apply IMU derived PI compensation to gyro measurements
		gyro_measurement[0] += (filter->kp_accel * error_accel[0]) + (filter->ki_accel * filter->e_int_accel[0]);
		gyro_measurement[1] += (filter->kp_accel * error_accel[1]) + (filter->ki_accel * filter->e_int_accel[1]);
		gyro_measurement[2] += (filter->kp_accel * error_accel[2]) + (filter->ki_accel * filter->e_int_accel[2]);
	}

	// Apply MAG derived PI compensation to gyro measurements
	gyro_measurement[0] += (filter->kp_mag * filter->e_mag[0]) + (filter->ki_mag * filter->e_int_mag[0]);
	gyro_measurement[1] += (filter->kp_mag * filter->e_mag[1]) + (filter->ki_mag * filter->e_int_mag[1]);
	gyro_measurement[2] += (filter->kp_mag * filter->e_mag[2]) + (filter->ki_mag * filter->e_int_mag[2]);

	// Calculate quaternion rate of change
	float rate_of_change[4];
	rate_of_change[0] = (-(filter->orientation[1]*gyro_measurement[0]) - (filter->orientation[2]*gyro_measurement[1]) - (filter->orientation[3]*gyro_measurement[2])) * 0.5f;
	rate_of_change[1] = ((filter->orientation[0]*gyro_measurement[0]) + (filter->orientation[2]*gyro_measurement[2]) - (filter->orientation[3]*gyro_measurement[1])) * 0.5f;
	rate_of_change[2] = ((filter->orientation[0]*gyro_measurement[1]) - (filter->orientation[1]*gyro_measurement[2]) + (filter->orientation[3]*gyro_measurement[0])) * 0.5f;
	rate_of_change[3] = ((filter->orientation[0]*gyro_measurement[2]) + (filter->orientation[1]*gyro_measurement[1]) - (filter->orientation[2]*gyro_measurement[0])) * 0.5f;

	// Update orientation estimate
	filter->orientation[0] += rate_of_change[0] * dt_seconds;
	filter->orientation[1] += rate_of_change[1] * dt_seconds;
	filter->orientation[2] += rate_of_change[2] * dt_seconds;
	filter->orientation[3] += rate_of_change[3] * dt_seconds;

	// Normalize quaternion
	float orientation_magnitude = sqrtf(filter->orientation[0]*filter->orientation[0] + filter->orientation[1]*filter->orientation[1] +
	filter->orientation[2]*filter->orientation[2] + filter->orientation[3]*filter->orientation[3]);

	if (orientation_magnitude == 0.0f){
		return;
	}

	filter->orientation[0] /= orientation_magnitude;
	filter->orientation[1] /= orientation_magnitude;
	filter->orientation[2] /= orientation_magnitude;
	filter->orientation[3] /= orientation_magnitude;

}

void mahony_update_magnetometer(Mahony_Filter * filter, float * magnetometer, float dt){

	// Normalize magnetometer measurement
	float mag_magnitude = sqrtf(magnetometer[0] * magnetometer[0] + magnetometer[1] * magnetometer[1] + magnetometer[2] * magnetometer[2]);

	if (mag_magnitude == 0.0f){ // Invalid measurement
		return;
	}

	float mag_measurement_normalized[4];
	mag_measurement_normalized[0] = 0.0f;
	mag_measurement_normalized[1] = magnetometer[0] / mag_magnitude;
	mag_measurement_normalized[2] = magnetometer[1] / mag_magnitude;
	mag_measurement_normalized[3] = magnetometer[2] / mag_magnitude;

	// Calculate predicted mag vector
	float orientation_conjugate[4];
	quaternion_conjugate(filter->orientation, orientation_conjugate);

	float mag_vector_wf[4];
	float qv1[4];
	quaternion_product(filter->orientation, mag_measurement_normalized, qv1);
	quaternion_product(qv1, orientation_conjugate, mag_vector_wf);

	// ENU World Frame
	float mag_reference_vector_wf[4];
	mag_reference_vector_wf[0] = 0;
	mag_reference_vector_wf[1] = 0;
	mag_reference_vector_wf[2] = sqrtf(mag_vector_wf[1] * mag_vector_wf[1] + mag_vector_wf[2] * mag_vector_wf[2]);
	mag_reference_vector_wf[3] = mag_vector_wf[3];

	float mag_reference_vector_if[3];
	float qv2[4];
	float vq2[4];
	quaternion_product(orientation_conjugate, mag_reference_vector_wf, qv2);
	quaternion_product(qv2, filter->orientation, vq2);
	mag_reference_vector_if[0] = vq2[1];
	mag_reference_vector_if[1] = vq2[2];
	mag_reference_vector_if[2] = vq2[3];

	// Calculate magnetometer error vector
	filter->e_mag[0] = (mag_measurement_normalized[2] * mag_reference_vector_if[2]) - (mag_measurement_normalized[3] * mag_reference_vector_if[1]);
	filter->e_mag[1] = (mag_measurement_normalized[3] * mag_reference_vector_if[0]) - (mag_measurement_normalized[1] * mag_reference_vector_if[2]);
	filter->e_mag[2] = (mag_measurement_normalized[1] * mag_reference_vector_if[1]) - (mag_measurement_normalized[2] * mag_reference_vector_if[0]);

	// Calculate dt
	float dt_seconds = dt * 1e-6f;

	// Error integration
	filter->e_int_mag[0] += filter->e_mag[0] * dt_seconds;
	filter->e_int_mag[1] += filter->e_mag[1] * dt_seconds;
	filter->e_int_mag[2] += filter->e_mag[2] * dt_seconds;

	for (int x = 0; x < 3; x++){
		if (filter->e_int_mag[x] > filter->e_int_limit_mag){
			filter->e_int_mag[x] = filter->e_int_limit_mag;
		}
		else if (filter->e_int_mag[x] < -filter->e_int_limit_mag){
			filter->e_int_mag[x] = -filter->e_int_limit_mag;
		}
	}

}
