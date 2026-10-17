#ifndef BMM150_H
#define BMM150_H

#include "stm32f4xx_hal.h"
#include <string.h>

#define BMM150_ADDR (0x13 << 1)

typedef struct{
	I2C_HandleTypeDef * hi2c;
	uint8_t raw_buffer[8];

	// Trim Data
	int8_t dig_x1;
	int8_t dig_y1;
	int8_t dig_x2;
	int8_t dig_y2;
	uint16_t dig_z1;
	int16_t dig_z2;
	int16_t dig_z3;
	int16_t dig_z4;
	uint8_t dig_xy1;
	int8_t dig_xy2;
	uint16_t dig_xyz1;

	float soft_correction_matrix[3][3];
	float bias_correction_vector[3];

	float measurement[3];

} BMM150;

int BMM150_init(BMM150 * sensor, I2C_HandleTypeDef * hi2c, float soft_correction_matrix[][3], float * bias_correction_vector);
HAL_StatusTypeDef BMM150_DMA_I2C_READ(BMM150 * sensor);
HAL_StatusTypeDef BMM150_Calibration_Measurement_Readout(BMM150 * sensor, float * data_out);
void BMM150_Process_Data(BMM150 * sensor);

#endif
