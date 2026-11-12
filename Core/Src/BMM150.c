#include "BMM150.h"

static void read_trim_registers(BMM150 * sensor){

    uint8_t trim_x1y1[2] = { 0 };
    uint8_t trim_xyz_data[4] = { 0 };
    uint8_t trim_xy1xy2[10] = { 0 };
    uint16_t temp_msb = 0;

    HAL_I2C_Mem_Read(sensor->hi2c, BMM150_ADDR, 0x5D, 1, trim_x1y1, 2, 100);

    HAL_I2C_Mem_Read(sensor->hi2c, BMM150_ADDR, 0x62, 1, trim_xyz_data, 4, 100);

    HAL_I2C_Mem_Read(sensor->hi2c, BMM150_ADDR, 0x68, 1, trim_xy1xy2, 10, 100);

	sensor->dig_x1 = (int8_t)trim_x1y1[0];
	sensor->dig_y1 = (int8_t)trim_x1y1[1];
	sensor->dig_x2 = (int8_t)trim_xyz_data[2];
	sensor->dig_y2 = (int8_t)trim_xyz_data[3];
	temp_msb = ((uint16_t)trim_xy1xy2[3]) << 8;
	sensor->dig_z1 = (uint16_t)(temp_msb | trim_xy1xy2[2]);
	temp_msb = ((uint16_t)trim_xy1xy2[1]) << 8;
	sensor->dig_z2 = (int16_t)(temp_msb | trim_xy1xy2[0]);
	temp_msb = ((uint16_t)trim_xy1xy2[7]) << 8;
	sensor->dig_z3 = (int16_t)(temp_msb | trim_xy1xy2[6]);
	temp_msb = ((uint16_t)trim_xyz_data[1]) << 8;
	sensor->dig_z4 = (int16_t)(temp_msb | trim_xyz_data[0]);
	sensor->dig_xy1 = trim_xy1xy2[9];
	sensor->dig_xy2 = (int8_t)trim_xy1xy2[8];
	temp_msb = ((uint16_t)(trim_xy1xy2[5] & 0x7F)) << 8;
	sensor->dig_xyz1 = (uint16_t)(temp_msb | trim_xy1xy2[4]);

}

int BMM150_init(BMM150 * sensor, I2C_HandleTypeDef * hi2c, float soft_correction_matrix[][3], float * bias_correction_vector){

	sensor->hi2c = hi2c;

	memcpy(sensor->soft_correction_matrix[0], soft_correction_matrix[0], 3 * sizeof(float));
	memcpy(sensor->soft_correction_matrix[1], soft_correction_matrix[1], 3 * sizeof(float));
	memcpy(sensor->soft_correction_matrix[2], soft_correction_matrix[2], 3 * sizeof(float));

	memcpy(sensor->bias_correction_vector, bias_correction_vector, 3 * sizeof(float));

	/*
	Normal Mode ODR options:
	000	| 10 Hz
	001	| 2	 Hz
	010	| 6	 Hz
	011	| 8	 Hz
	100	| 15 Hz
	101	| 20 Hz
	110	| 25 Hz
	111	| 30 Hz
	*/

	// Compensation methods apply scaling (16 LSB/μT)

	// Enter sleep from suspend via soft reset
	uint8_t data = 0x82;
	HAL_I2C_Mem_Write(sensor->hi2c, BMM150_ADDR, 0x4B, 1, &data, 1, 100);

	HAL_Delay(5);

	// Enter suspend mode to reset registers
	data = 0x00;
	HAL_I2C_Mem_Write(sensor->hi2c, BMM150_ADDR, 0x4B, 1, &data, 1, 100);

	HAL_Delay(5);

	// Suspend mode -> sleep mode transition
	data = 0x01;
	HAL_I2C_Mem_Write(sensor->hi2c, BMM150_ADDR, 0x4B, 1, &data, 1, 100);

	HAL_Delay(5);

	// Read chip ID
	uint8_t chip_ID = 0;
	HAL_I2C_Mem_Read(sensor->hi2c, BMM150_ADDR, 0x40, 1, &chip_ID, 1, 100);

	if (chip_ID != 0x32){
		return 0;
	}

	// Configure X/Y repetitions to 47
	data = 0x17;
	HAL_I2C_Mem_Write(sensor->hi2c, BMM150_ADDR, 0x51, 1, &data, 1, 100);

	// Configure Z repetitions to 83
	data = 0x52;
	HAL_I2C_Mem_Write(sensor->hi2c, BMM150_ADDR, 0x52, 1, &data, 1, 100);

	// Read trim registers
	read_trim_registers(sensor);

	// Enable DRDY interrupt and set polarity to active high
	data = 0x84;
	HAL_I2C_Mem_Write(sensor->hi2c, BMM150_ADDR, 0x4E, 1, &data, 1, 100);

	// Enter normal mode and configure 20 Hz ODR
	data = 0x28;
	HAL_I2C_Mem_Write(sensor->hi2c, BMM150_ADDR, 0x4C, 1, &data, 1, 100);

	// Clear DRDY flag by reading
//	uint8_t dummy[8];
//	HAL_I2C_Mem_Read(sensor->hi2c, BMM150_ADDR, 0x42, 1, dummy, 8, 100);

	return 1;
}

HAL_StatusTypeDef BMM150_DMA_I2C_READ(BMM150 * sensor){

	return HAL_I2C_Mem_Read_DMA(sensor->hi2c, BMM150_ADDR, 0x42, I2C_MEMADD_SIZE_8BIT, sensor->raw_buffer, 8);

}

static float compensate_x(int16_t mag_data_x, uint16_t data_rhall, BMM150 * sensor){
    float retval = 0;
    float process_comp_x0;
    float process_comp_x1;
    float process_comp_x2;
    float process_comp_x3;
    float process_comp_x4;

    /* Overflow condition check */
    if ((mag_data_x != -4096) && (data_rhall != 0) && (sensor->dig_xyz1 != 0))
    {
        /* Processing compensation equations */
        process_comp_x0 = (((float)sensor->dig_xyz1) * 16384.0f / data_rhall);
        retval = (process_comp_x0 - 16384.0f);
        process_comp_x1 = ((float)sensor->dig_xy2) * (retval * retval / 268435456.0f);
        process_comp_x2 = process_comp_x1 + retval * ((float)sensor->dig_xy1) / 16384.0f;
        process_comp_x3 = ((float)sensor->dig_x2) + 160.0f;
        process_comp_x4 = mag_data_x * ((process_comp_x2 + 256.0f) * process_comp_x3);
        retval = ((process_comp_x4 / 8192.0f) + (((float)sensor->dig_x1) * 8.0f)) / 16.0f;
    }
    else
    {
        /* Overflow, set output to 0.0f */
        retval = 0.0f;
    }

    return retval;
}

static float compensate_y(int16_t mag_data_y, uint16_t data_rhall, BMM150 * sensor){
    float retval = 0;
    float process_comp_y0;
    float process_comp_y1;
    float process_comp_y2;
    float process_comp_y3;
    float process_comp_y4;

    /* Overflow condition check */
    if ((mag_data_y != -4096) && (data_rhall != 0) && (sensor->dig_xyz1 != 0))
    {
        /* Processing compensation equations */
        process_comp_y0 = ((float)sensor->dig_xyz1) * 16384.0f / data_rhall;
        retval = process_comp_y0 - 16384.0f;
        process_comp_y1 = ((float)sensor->dig_xy2) * (retval * retval / 268435456.0f);
        process_comp_y2 = process_comp_y1 + retval * ((float)sensor->dig_xy1) / 16384.0f;
        process_comp_y3 = ((float)sensor->dig_y2) + 160.0f;
        process_comp_y4 = mag_data_y * (((process_comp_y2) + 256.0f) * process_comp_y3);
        retval = ((process_comp_y4 / 8192.0f) + (((float)sensor->dig_y1) * 8.0f)) / 16.0f;
    }
    else
    {
        /* Overflow, set output to 0.0f */
        retval = 0.0f;
    }

    return retval;
}

static float compensate_z(int16_t mag_data_z, uint16_t data_rhall, BMM150 * sensor){
    float retval = 0;
    float process_comp_z0;
    float process_comp_z1;
    float process_comp_z2;
    float process_comp_z3;
    float process_comp_z4;
    float process_comp_z5;

    /* Overflow condition check */
    if ((mag_data_z != -16384) && (sensor->dig_z2 != 0) &&
        (sensor->dig_z1 != 0) && (sensor->dig_xyz1 != 0) && (data_rhall != 0))
    {
        /* Processing compensation equations */
        process_comp_z0 = ((float)mag_data_z) - ((float)sensor->dig_z4);
        process_comp_z1 = ((float)data_rhall) - ((float)sensor->dig_xyz1);
        process_comp_z2 = (((float)sensor->dig_z3) * process_comp_z1);
        process_comp_z3 = ((float)sensor->dig_z1) * ((float)data_rhall) / 32768.0f;
        process_comp_z4 = ((float)sensor->dig_z2) + process_comp_z3;
        process_comp_z5 = (process_comp_z0 * 131072.0f) - process_comp_z2;
        retval = (process_comp_z5 / ((process_comp_z4) * 4.0f)) / 16.0f;
    }
    else
    {
        /* Overflow, set output to 0.0f */
        retval = 0.0f;
    }

    return retval;
}

HAL_StatusTypeDef BMM150_Calibration_Measurement_Readout(BMM150 * sensor, float * data_out){

	HAL_StatusTypeDef status;
	uint8_t rx_buffer[8];

	status = HAL_I2C_Mem_Read(sensor->hi2c, BMM150_ADDR, 0x42, I2C_MEMADD_SIZE_8BIT, rx_buffer, 8, 100);

	if (status == HAL_OK){ // Check for i2c read failure
//		if (!(rx_buffer[6] & 0x01)){ // Check for stale data (Not necessary for I2C recovery)
//			return HAL_BUSY;
//		}
		int16_t raw_x = ((int16_t)((rx_buffer[1] << 8) | rx_buffer[0])) >> 3;
		int16_t raw_y = ((int16_t)((rx_buffer[3] << 8) | rx_buffer[2])) >> 3;
		int16_t raw_z = ((int16_t)((rx_buffer[5] << 8) | rx_buffer[4])) >> 1;
		uint16_t raw_r = 0x0000 | (rx_buffer[6] >> 2) | (rx_buffer[7] << 6);

		data_out[0] = compensate_x(raw_x, raw_r, sensor);
		data_out[1] = compensate_y(raw_y, raw_r, sensor);
		data_out[2] = compensate_z(raw_z, raw_r, sensor);
	}

	return status;
}

void BMM150_Process_Data(BMM150 * sensor){

	int16_t raw_x = ((int16_t)((sensor->raw_buffer[1] << 8) | sensor->raw_buffer[0])) >> 3;
	int16_t raw_y = ((int16_t)((sensor->raw_buffer[3] << 8) | sensor->raw_buffer[2])) >> 3;
	int16_t raw_z = ((int16_t)((sensor->raw_buffer[5] << 8) | sensor->raw_buffer[4])) >> 1;
	uint16_t raw_r = 0x0000 | (sensor->raw_buffer[6] >> 2) | (sensor->raw_buffer[7] << 6);

	float bias_corrected_readings[3];

	bias_corrected_readings[0] = compensate_x(raw_x, raw_r, sensor) - sensor->bias_correction_vector[0];
	bias_corrected_readings[1] = compensate_y(raw_y, raw_r, sensor) - sensor->bias_correction_vector[1];
	bias_corrected_readings[2] = compensate_z(raw_z, raw_r, sensor) - sensor->bias_correction_vector[2];

	sensor->measurement[0] = (sensor->soft_correction_matrix[0][0] * bias_corrected_readings[0]) + (sensor->soft_correction_matrix[0][1] * bias_corrected_readings[1]) + (sensor->soft_correction_matrix[0][2] * bias_corrected_readings[2]);
	sensor->measurement[1] = (sensor->soft_correction_matrix[1][0] * bias_corrected_readings[0]) + (sensor->soft_correction_matrix[1][1] * bias_corrected_readings[1]) + (sensor->soft_correction_matrix[1][2] * bias_corrected_readings[2]);
	sensor->measurement[2] = (sensor->soft_correction_matrix[2][0] * bias_corrected_readings[0]) + (sensor->soft_correction_matrix[2][1] * bias_corrected_readings[1]) + (sensor->soft_correction_matrix[2][2] * bias_corrected_readings[2]);
}
