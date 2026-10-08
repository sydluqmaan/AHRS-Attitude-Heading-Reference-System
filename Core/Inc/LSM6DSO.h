/*
 * LSM6DSO.h
 *
 *  Created on: Sep 27, 2026
 *      Author: Luqmaan Syed
 */

#ifndef INC_LSM6DSO_H_
#define INC_LSM6DSO_H_

#include "stm32f4xx_hal.h"

typedef struct {

	SPI_HandleTypeDef * hspi;
	GPIO_TypeDef* CS_Port;
	uint16_t CS_Pin;

	uint8_t DMA_tx_buffer[13];
	volatile uint8_t DMA_rx_buffer[13];

	float acceleration_measurement[3];	// Unit: g
	float gyroscope_measurement[3]; 	// Unit: Rad/sec

} LSM6DSO;

int LSM6DSO_init(LSM6DSO * sensor, SPI_HandleTypeDef * hspi, GPIO_TypeDef* CS_Port, uint16_t CS_Pin);
HAL_StatusTypeDef LSM6DSO_SPI_Blocking_Read(LSM6DSO * sensor, uint8_t register_address, uint8_t * data_out);
HAL_StatusTypeDef LSM6DSO_SPI_DMA_Output_Read(LSM6DSO * sensor);
void LSM6DSO_CS_Set_Idle(LSM6DSO * sensor);
void LSM6DSO_Process_Raw_Data(LSM6DSO * sensor);

#endif /* INC_LSM6DSO_H_ */
