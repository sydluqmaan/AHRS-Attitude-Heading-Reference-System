/*
 * LSM6DSO.c
 *
 *  Created on: Sep 27, 2026
 *  Author: Luqmaan Syed
 */

#include "LSM6DSO.h"

#define WHO_AM_I 0x0F

#define COUNTER_BDR_REG1 0x0B
#define INT1_CTL_REG 0x0D
#define ACCEL_CTL_REG_1 0x10
#define GYRO_CTL_REG_2 0x11
#define CTL_REG_3 0x12
#define CTRL4_C 0x13
#define CTL_REG_6 0x15
#define CTL_REG_7 0x16
#define OUTX_L_G 0x22

#define SPI_TIMEOUT_MS 100
#define SPI_WRITE_FLAG 0x00
#define SPI_READ_FLAG 0x80

#define DMA_COMM_BUFFER_SIZE 13
#define GYRO_LSB_INCREMENT 0.070f
#define ACCEL_LSB_INCREMENT 0.000488f
#define DEG_TO_RAD 0.017453292519943295f

static HAL_StatusTypeDef LSM6DSO_SPI_Blocking_Write(LSM6DSO * sensor, uint8_t register_address, uint8_t tx_data){

	HAL_StatusTypeDef status;

	//Chip select active low
	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_RESET);

	uint8_t tx_buffer[2];
	tx_buffer[0] = register_address | SPI_WRITE_FLAG;
	tx_buffer[1] = tx_data;

	status = HAL_SPI_Transmit(sensor->hspi, tx_buffer, 2, SPI_TIMEOUT_MS);

	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_SET);

	return status;
}

int LSM6DSO_init(LSM6DSO * sensor, SPI_HandleTypeDef * hspi, GPIO_TypeDef* CS_Port, uint16_t CS_Pin, float * gyro_offsets, float * accelerometer_offsets, float * accelerometer_scaling_factor){
	sensor->hspi = hspi;
	sensor->CS_Port = CS_Port;
	sensor->CS_Pin = CS_Pin;

	memcpy(sensor->gyro_bias, gyro_offsets, 3 * sizeof(float));
	memcpy(sensor->accelerometer_bias, accelerometer_offsets, 3 * sizeof(float));
	memcpy(sensor->accelerometer_scaling_factor, accelerometer_scaling_factor, 3 * sizeof(float));

	uint8_t chip_ID = 0;

	HAL_Delay(35);

	LSM6DSO_SPI_Blocking_Read(sensor, 0x0F, &chip_ID);

	if(chip_ID != 0x6C){
		return 0;
	}

	for (int x = 1; x < DMA_COMM_BUFFER_SIZE; x++){
		sensor->DMA_tx_buffer[x] = 0x00;
	}

	// Filter pipelines
	// Accelerometer -> LPF1 -> OUT (LPF1 cutoff depends on ODR: ODR/2. 416.5 Hz in current config)
	// Gyroscope -> LPF2 -> OUT (Bypass HPF and LPF1. LPF2 cutoff depends on ODR, 295.5 Hz in current config)

	uint8_t tx_buffer;

	// Mask DRDY until filter settling ends and disable I2C
	tx_buffer = 0b00001100;
	LSM6DSO_SPI_Blocking_Write(sensor, CTRL4_C, tx_buffer);

	// Configure INT pins to push-pull and active high
	tx_buffer = 0b01000100;
	LSM6DSO_SPI_Blocking_Write(sensor, CTL_REG_3, tx_buffer);

	// Enable data-ready pulse mode
	tx_buffer = 0b10000000;
	LSM6DSO_SPI_Blocking_Write(sensor, COUNTER_BDR_REG1, tx_buffer);

	// Enable gyro data ready interrupt on INT1
	tx_buffer = 0b000000 << 2 | 0b10;
	LSM6DSO_SPI_Blocking_Write(sensor, INT1_CTL_REG, tx_buffer);

	// DEN Triggering: Disabled, Performance Mode: High, Accel Offset: 2^-10 g/LSB (unused), Gyro LPF1 Bandwidth: (Unused)
	tx_buffer = 0b000 << 5 | 0b0 << 4 | 0b0 << 3 | 0b000;
	LSM6DSO_SPI_Blocking_Write(sensor, CTL_REG_6, tx_buffer);

	// Performance Mode: High, Gyro HPF: Disabled, Gyro HPF Cutoff: (unused), OIS Chain: (unused), Accel Offset: Bypassed (unused), OIS On: (unused)
	tx_buffer = 0b00000000;
	LSM6DSO_SPI_Blocking_Write(sensor, CTL_REG_7, tx_buffer);

	// Configure and activate accelerometer
	// ODR: 833 Hz, Scale: 16g, bypass LPF2
	tx_buffer = 0b01110100;
	LSM6DSO_SPI_Blocking_Write(sensor, ACCEL_CTL_REG_1, tx_buffer);

	// Configure and activate gyroscope
	// ODR: 833 Hz, Scale: 2000 dps, Select 125 dps = False
	tx_buffer = 0b0111 << 4 | 0b11 << 2 | 0b00 ;
	LSM6DSO_SPI_Blocking_Write(sensor, GYRO_CTL_REG_2, tx_buffer);

	HAL_Delay(100);

	return 1;
}

HAL_StatusTypeDef LSM6DSO_SPI_DMA_Output_Read(LSM6DSO * sensor){

	HAL_StatusTypeDef status;

	sensor->DMA_tx_buffer[0] = OUTX_L_G | SPI_READ_FLAG;

	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_RESET); // CS active low

	status = HAL_SPI_TransmitReceive_DMA(sensor->hspi, sensor->DMA_tx_buffer, (uint8_t *)sensor->DMA_rx_buffer, DMA_COMM_BUFFER_SIZE);

	if (status != HAL_BUSY && status != HAL_OK){
		HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_SET);
	}

	return status;
}

void LSM6DSO_CS_Set_Idle(LSM6DSO * sensor){
	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_SET);
}

HAL_StatusTypeDef LSM6DSO_SPI_Blocking_Read(LSM6DSO * sensor, uint8_t register_address, uint8_t * data_out){

	HAL_StatusTypeDef status;
	uint8_t tx_buffer[2];
	uint8_t rx_buffer[2];

	tx_buffer[0] = SPI_READ_FLAG | register_address;

	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_RESET);

	status = HAL_SPI_TransmitReceive(sensor->hspi, tx_buffer, rx_buffer, 2, SPI_TIMEOUT_MS);

	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_SET);

	if (status == HAL_OK){
		*data_out = rx_buffer[1];
	}

	return status;
}

HAL_StatusTypeDef LSM6DSO_SPI_Blocking_Read_Burst(LSM6DSO * sensor, uint8_t register_address, uint8_t * data_out, int size){

	HAL_StatusTypeDef status;
	uint8_t tx_buffer[1 + size];
	uint8_t rx_buffer[1 + size];

	tx_buffer[0] = SPI_READ_FLAG | register_address;

	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_RESET);

	status = HAL_SPI_TransmitReceive(sensor->hspi, tx_buffer, rx_buffer, 1 + size, SPI_TIMEOUT_MS);

	HAL_GPIO_WritePin(sensor->CS_Port, sensor->CS_Pin, GPIO_PIN_SET);

	if (status == HAL_OK){
		memcpy(data_out, &rx_buffer[1], size);
	}

	return status;
}

void LSM6DSO_Process_Raw_Data(LSM6DSO * sensor){

	int16_t gyro[3];
	int16_t accel[3];

	gyro[0] = (int16_t)(sensor->DMA_rx_buffer[2] << 8 | sensor->DMA_rx_buffer[1]);
	gyro[1] = (int16_t)(sensor->DMA_rx_buffer[4] << 8 | sensor->DMA_rx_buffer[3]);
	gyro[2] = (int16_t)(sensor->DMA_rx_buffer[6] << 8 | sensor->DMA_rx_buffer[5]);

	accel[0] = (int16_t)(sensor->DMA_rx_buffer[8] << 8 | sensor->DMA_rx_buffer[7]);
	accel[1] = (int16_t)(sensor->DMA_rx_buffer[10] << 8 | sensor->DMA_rx_buffer[9]);
	accel[2] = (int16_t)(sensor->DMA_rx_buffer[12] << 8 | sensor->DMA_rx_buffer[11]);

	sensor->gyroscope_measurement[0] = (gyro[0] * GYRO_LSB_INCREMENT * DEG_TO_RAD) - sensor->gyro_bias[0];
	sensor->gyroscope_measurement[1] = (gyro[1] * GYRO_LSB_INCREMENT * DEG_TO_RAD) - sensor->gyro_bias[1];
	sensor->gyroscope_measurement[2] = (gyro[2] * GYRO_LSB_INCREMENT * DEG_TO_RAD) - sensor->gyro_bias[2];

	sensor->acceleration_measurement[0] = ((accel[0] * ACCEL_LSB_INCREMENT) - sensor->accelerometer_bias[0])/sensor->accelerometer_scaling_factor[0];
	sensor->acceleration_measurement[1] = ((accel[1] * ACCEL_LSB_INCREMENT) - sensor->accelerometer_bias[1])/sensor->accelerometer_scaling_factor[1];
	sensor->acceleration_measurement[2] = ((accel[2] * ACCEL_LSB_INCREMENT) - sensor->accelerometer_bias[2])/sensor->accelerometer_scaling_factor[2];
}

int LSM6DSO_Calculate_Accelerometer_Bias(LSM6DSO * sensor, int sample_count, int axis_select, float * bias_return){
	HAL_StatusTypeDef status;

	uint8_t measurements_buffer[12];
	float accel_sum = 0;

	int good_samples = 0;

	while (good_samples < sample_count){

		status = LSM6DSO_SPI_Blocking_Read_Burst(sensor, OUTX_L_G, measurements_buffer, 12);
		if (status == HAL_OK){

			int16_t accel;

			if(axis_select == 0 || axis_select == 1){ // X Axis
				accel = (int16_t)(measurements_buffer[7] << 8 | measurements_buffer[6]);
			}
			else if(axis_select == 2 || axis_select == 3){ // Y Axis
				accel = (int16_t)(measurements_buffer[9] << 8 | measurements_buffer[8]);
			}
			else{ // Z Axis
				accel = (int16_t)(measurements_buffer[11] << 8 | measurements_buffer[10]);
			}

			accel_sum += accel * ACCEL_LSB_INCREMENT;

			good_samples++;
		}
		else{
			return 1;
		}

		HAL_Delay(2);
	}

	*bias_return = accel_sum / good_samples;

	return 0;
}

int LSM6DSO_Measure_Gyroscope_Bias(LSM6DSO * sensor, int sample_count, float * bias_return){
	HAL_StatusTypeDef status;

	uint8_t measurements_buffer[12];
	float gyro_sum[3] = {0,0,0};

	int good_samples = 0;

	while (good_samples < sample_count){

		status = LSM6DSO_SPI_Blocking_Read_Burst(sensor, OUTX_L_G, measurements_buffer, 12);
		if (status == HAL_OK){

			int16_t angular_velocity[3];

			angular_velocity[0] = (int16_t)(measurements_buffer[1] << 8 | measurements_buffer[0]);
			angular_velocity[1] = (int16_t)(measurements_buffer[3] << 8 | measurements_buffer[2]);
			angular_velocity[2] = (int16_t)(measurements_buffer[5] << 8 | measurements_buffer[4]);

			gyro_sum[0] += angular_velocity[0] * GYRO_LSB_INCREMENT * DEG_TO_RAD;
			gyro_sum[1] += angular_velocity[1] * GYRO_LSB_INCREMENT * DEG_TO_RAD;
			gyro_sum[2] += angular_velocity[2] * GYRO_LSB_INCREMENT * DEG_TO_RAD;

			good_samples++;
		}
		else{
			return 1;
		}

		HAL_Delay(2);
	}

	bias_return[0] = gyro_sum[0]/sample_count;
	bias_return[1] = gyro_sum[1]/sample_count;
	bias_return[2] = gyro_sum[2]/sample_count;

	return 0;
}
