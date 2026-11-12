/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "LSM6DSO.h"
#include "BMM150.h"
#include "mahony_filter.h"
#include <string.h>
#include <stdio.h>
#include <inttypes.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;
DMA_HandleTypeDef hdma_i2c2_rx;

SPI_HandleTypeDef hspi2;
DMA_HandleTypeDef hdma_spi2_rx;
DMA_HandleTypeDef hdma_spi2_tx;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_tx;

/* USER CODE BEGIN PV */

LSM6DSO lsm6dso;
BMM150 bmm150;

Mahony_Filter mahony_filter;

int imu_found = 0;
int magnetometer_found = 0;

volatile uint8_t mag_data_ready_flag = 0;
volatile uint8_t mag_update_go_flag = 0;

volatile uint8_t imu_data_ready_flag = 0;
volatile uint8_t imu_update_go_flag = 0;

char telemetry_buffer[200];
int telemetry_counter = 0;
static const int telemetry_prescaler = 5;

volatile uint32_t mag_read_errors = 0;
volatile uint32_t imu_read_errors = 0;

volatile uint8_t telemetry_send_flag = 0;
volatile uint8_t telemetry_busy = 0;

volatile uint32_t mag_old_time_us = 0;
volatile uint32_t mag_new_time_us = 0;

volatile uint32_t imu_old_time_us = 0;
volatile uint32_t imu_new_time_us = 0;

volatile float mag_dt_s;
volatile float imu_dt_s;

float gyro_offsets[3] = {0,0,0}; // Initialized at startup calibration

// Precomputed Calibration Values | Must set manually
float accelerometer_offsets[3] = {0.020748f, -0.003307f, 0.024786f};
float accelerometer_scaling_factor[3] = {1.005026f, 1.010497f, 0.996722f};
float bias_correction_vector[3] = {7.71, -28.26, 29.60};
float soft_correction_matrix[3][3] = {
		{0.990f, -0.002f, 0.007f},
		{-0.002f, 0.973f, -0.026f},
		{0.007f, -0.026f, 1.039f}
};


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM2_Init(void);
static void MX_SPI2_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */

void trigger_software_reset();
void Telemetry_Send();
void magLogDataTimestamp();
void imuLogDataTimestamp();
void oneTimeCalibration();
void button_gating_debounced(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, int active_high);
void I2C_Recover(I2C_HandleTypeDef * hi2c, GPIO_TypeDef* scl_port, uint16_t scl_pin, GPIO_TypeDef* sda_port, uint16_t sda_pin);
void I2C_Bus_Clear(GPIO_TypeDef* scl_port, uint16_t scl_pin, GPIO_TypeDef* sda_port, uint16_t sda_pin);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  I2C_Bus_Clear(GPIOB, GPIO_PIN_10, GPIOC, GPIO_PIN_12); // Clear stuck I2C Bus
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_TIM6_Init();
  MX_TIM2_Init();
  MX_SPI2_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */

  HAL_NVIC_DisableIRQ(EXTI9_5_IRQn); // Disable DRDY interrupts

  printf("------------------------\n");
  printf("INITIALIZING SENSORS\n");

  while (!imu_found){
	imu_found = LSM6DSO_init(&lsm6dso, &hspi2, GPIOA, GPIO_PIN_8, gyro_offsets, accelerometer_offsets, accelerometer_scaling_factor); // ATTENTION: Look into interrupt masking and settling time
	if (imu_found){
	  printf("LSM6DSO FOUND\n");
	}
	else{
	  printf("ERROR: LSM6DSO NOT FOUND\nAWAITING INPUT TO RETRY\n");
	  button_gating_debounced(GPIOC, GPIO_PIN_13, 0);
	}
  }

  while (!magnetometer_found){
	magnetometer_found = BMM150_init(&bmm150, &hi2c2, soft_correction_matrix, bias_correction_vector);
	if (magnetometer_found){
	  printf("BMM150 FOUND\n");
	}
	else{
	  printf("ERROR: BMM150 NOT FOUND\nAWAITING INPUT TO RETRY\n");
	  button_gating_debounced(GPIOC, GPIO_PIN_13, 0);
	}
  }

  printf("COMPLETED SENSOR INITIALIZATION\n");
  printf("------------------------\n");

  if(!HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)){
	  oneTimeCalibration();
	  printf("AWAITING INPUT TO RESET\n");
	  button_gating_debounced(GPIOC, GPIO_PIN_13, 0);
	  trigger_software_reset();
  }


  printf("STARTING GYROSCOPE CALIBRATION | DO NOT MOVE\n");
  HAL_Delay(2000); // Wait for hand to clear device
  if(LSM6DSO_Measure_Gyroscope_Bias(&lsm6dso, 500, lsm6dso.gyro_bias)){
	  printf("GYROSCOPE CALIBRATION FAILED\n");
  }
  else{
	  printf("COMPLETED GYROSCOPE CALIBRATION\n");
  }

  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start(&htim2);

  Mahony_Filter_init(&mahony_filter, 0.5, 0.001, 5.0, 0.25, 0.001, 5.0);

  // Log initialization timestamp
  mag_old_time_us = TIM2->CNT;
  imu_old_time_us = TIM2->CNT;

  // Force first read to clear mag DRDY flag
  mag_data_ready_flag = 1;

  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn); // Enable DRDY interrupts

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  // Consider double buffering for cases where ODR lags and new data arrives while previous is being processed.
	  if (imu_data_ready_flag){
		  imu_data_ready_flag = 0;
		  HAL_StatusTypeDef status = LSM6DSO_SPI_DMA_Output_Read(&lsm6dso);
		  if(status != HAL_OK){ 									// If DMA begin fails, reset DRDY flag to retry
			  imu_data_ready_flag = 1;
		  }
	  }

	  if (imu_update_go_flag){
		  imu_update_go_flag = 0;
		  LSM6DSO_Process_Raw_Data(&lsm6dso);
		  mahony_update_imu(&mahony_filter, lsm6dso.gyroscope_measurement, lsm6dso.acceleration_measurement, imu_dt_s);
	  }

	  if (mag_data_ready_flag){
		  mag_data_ready_flag = 0;
		  HAL_StatusTypeDef status = BMM150_DMA_I2C_READ(&bmm150); 	// Also required for clearing BMM150 DRDY register bit
		  if(status != HAL_OK){ 									// If DMA begin fails, reset DRDY flag to retry
			  mag_data_ready_flag = 1;
		  }
	  }

	  if (mag_update_go_flag){
		  mag_update_go_flag = 0;
		  BMM150_Process_Data(&bmm150);
		  float mag[3] = {bmm150.measurement[0], -1.0f * bmm150.measurement[1], -1.0f * bmm150.measurement[2]}; // Sensor frame realignment
		  mahony_update_magnetometer(&mahony_filter, mag, mag_dt_s);
	  }

	  if (telemetry_send_flag) {
		  telemetry_send_flag = 0;
		  Telemetry_Send();
	  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  /* DMA1_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_INT_Pin */
  GPIO_InitStruct.Pin = IMU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IMU_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_CS_Pin */
  GPIO_InitStruct.Pin = IMU_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(IMU_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MAG_INT_Pin */
  GPIO_InitStruct.Pin = MAG_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MAG_INT_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

int __io_putchar(int ch) {
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 100);
    return ch;
}

// External Interrupt Callaback
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){

	// IMU Data Ready
	if (GPIO_Pin == GPIO_PIN_7){
		imu_data_ready_flag = 1;
		imuLogDataTimestamp();
	}

	// MAG Data Ready
	if (GPIO_Pin == GPIO_PIN_9){
		mag_data_ready_flag = 1;
		magLogDataTimestamp();
	}
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C2)
    {
    	mag_update_go_flag = 1;
    	mag_dt_s = (mag_new_time_us - mag_old_time_us) * 1e-6f; // Calculate dt between two successful measurements and convert to seconds
    	mag_old_time_us = mag_new_time_us;
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi){

	if (hspi->Instance == SPI2){
		LSM6DSO_CS_Set_Idle(&lsm6dso);
		imu_update_go_flag = 1;
		imu_dt_s = (imu_new_time_us - imu_old_time_us) * 1e-6f; // Calculate dt between two successful measurements and convert to seconds
		imu_old_time_us = imu_new_time_us;
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){

	if (htim->Instance == TIM6){
		telemetry_counter++;
		if (telemetry_counter == telemetry_prescaler){
			telemetry_counter = 0;
			telemetry_send_flag = 1;
		}
	}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
	// Telemetry transfer failed
	if(huart->Instance == USART2){
		telemetry_busy = 0;
	}
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi){
	if (hspi->Instance == SPI2){
		LSM6DSO_CS_Set_Idle(&lsm6dso);
		imu_read_errors++;
	}
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c){
	if (hi2c->Instance == I2C2){
		mag_read_errors++;
		mag_data_ready_flag = 1; // Force read to clear DRDY flag
	}
}

void Telemetry_Send(){

	if (telemetry_busy){
		return; // Drop telemetry packet
	}

	telemetry_busy = 1;

	float telemetry_snapshot[13];
	memcpy(telemetry_snapshot, bmm150.measurement, 3 * sizeof(float));
	memcpy(telemetry_snapshot + 3, lsm6dso.gyroscope_measurement, 3 * sizeof(float));
	memcpy(telemetry_snapshot + 6, lsm6dso.acceleration_measurement, 3 * sizeof(float));
	memcpy(telemetry_snapshot + 9, mahony_filter.orientation, 4 * sizeof(float));

//	int transmission_length = snprintf(telemetry_buffer, sizeof(telemetry_buffer), "%" PRIu32 ", %" PRIu32 " | %.2f, %.2f, %.2f | %.2f, %.2f, %.2f | %.2f, %.2f, %.2f | %f, %f, %f, %f\r\n",
//			mag_new_time_us-mag_old_time_us, imu_new_time_us-imu_old_time_us, telemetry_snapshot[0], telemetry_snapshot[1], telemetry_snapshot[2], telemetry_snapshot[3], telemetry_snapshot[4], telemetry_snapshot[5],
//			telemetry_snapshot[6], telemetry_snapshot[7], telemetry_snapshot[8],
//			telemetry_snapshot[9], telemetry_snapshot[10], telemetry_snapshot[11], telemetry_snapshot[12]);

	int transmission_length = snprintf(telemetry_buffer, sizeof(telemetry_buffer), "Quaternion: %f, %f, %f, %f\r\n", telemetry_snapshot[9], telemetry_snapshot[10], telemetry_snapshot[11], telemetry_snapshot[12]);

	if (transmission_length < 0) transmission_length = 0;
	else if (transmission_length >= (int)sizeof(telemetry_buffer))
	    transmission_length = sizeof(telemetry_buffer) - 1;

	if(HAL_UART_Transmit_DMA(&huart2, (uint8_t *)telemetry_buffer, transmission_length) != HAL_OK){
		telemetry_busy = 0;
	}

}

// Called on UART transfer complete
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){

	// Telemetry transfer complete
	if(huart->Instance == USART2){
		telemetry_busy = 0;
	}

}

void magLogDataTimestamp(){
	mag_new_time_us = TIM2->CNT;
}

void imuLogDataTimestamp(){
	imu_new_time_us = TIM2->CNT;
}

void button_gating_debounced(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, int active_high){
	while(!HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)){};		// Wait for release
	HAL_Delay(300); 									// Debounce
	while(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)){}; 		// Wait for press
	HAL_Delay(300); 									// Debounce
	while(!HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)){}; 	// Wait for release
	HAL_Delay(300); 									// Debounce
}

void oneTimeCalibration(){

  	printf("STARTING ONE TIME CALIBRATION\n");
	if (imu_found){
		float accelerometer_bias[3];
		float measured_acceleration[6];
		float accelerometer_scaling[3];
		int measurement_success = 1;

	  	// Accelerometer Bias and Scaling
	  	printf("ORIENT DEVICE IN FOLLOWING ORDER FOR ACCELEROMETER CALIBRATION MEASUREMENTS: +X, -X, +Y, -Y, +Z, -Z\n");
	  	for (int x = 0; x < 6; x++){
	  		printf("AWAITING INPUT TO PROCEED\n");
	  		button_gating_debounced(GPIOC, GPIO_PIN_13, 0);
	  		printf("MEASURING AXIS\n");
	  		HAL_Delay(1000); // Wait for hand to clear device
	  		if (LSM6DSO_Calculate_Accelerometer_Bias(&lsm6dso, 500, x, &measured_acceleration[x])){
	  			measurement_success = 0;
	  			break;
	  		}
	  		printf("COMPLETED AXIS\n");
		}

	  	if(measurement_success){

			accelerometer_bias[0] = (measured_acceleration[0] + measured_acceleration[1])/2.0f;
			accelerometer_bias[1] = (measured_acceleration[2] + measured_acceleration[3])/2.0f;
			accelerometer_bias[2] = (measured_acceleration[4] + measured_acceleration[5])/2.0f;

			accelerometer_scaling[0] = measured_acceleration[0] - accelerometer_bias[0];
			accelerometer_scaling[1] = measured_acceleration[2] - accelerometer_bias[1];
			accelerometer_scaling[2] = measured_acceleration[4] - accelerometer_bias[2];

			printf("COMPLETED ACCELEROMETER CALIBRATION MEASUREMENTS\n");
	  		printf("MEASURED ACCELERATIONS:  +X:%f, -X:%f, +Y:%f, -Y:%f, +Z:%f, -Z:%f\n", measured_acceleration[0], measured_acceleration[1], measured_acceleration[2], measured_acceleration[3], measured_acceleration[4], measured_acceleration[5]);
			printf("ACCELEROMETER BIAS:\n");
			printf("X: %f, Y: %f, Z:%f\n", accelerometer_bias[0], accelerometer_bias[1], accelerometer_bias[2]);
			printf("ACCELEROMETER SCALING FACTOR:\n");
			printf("X: %f, Y: %f, Z:%f\n", accelerometer_scaling[0], accelerometer_scaling[1], accelerometer_scaling[2]);
		}
		else{
			printf("ACCELEROMETER CALIBRATION MEASUREMENT FAILED\n");
		}
	}

	if(magnetometer_found){ // For calibration with MotionCal
		printf("AWAITING INPUT TO START MAGNETOMETER STREAM\n");
		button_gating_debounced(GPIOC, GPIO_PIN_13, 0);
		printf("INPUT TO STOP MAGNETOMETER STREAM\n");
		float magnetometer_reading[3];
		while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13)){
			if (BMM150_Calibration_Measurement_Readout(&bmm150, magnetometer_reading) == HAL_OK){
				printf("Raw:0,0,0,0,0,0,%d,%d,%d\r\n", (int)(10.0f * magnetometer_reading[0]), (int)(10.0f * magnetometer_reading[1]), (int)(10.0f * magnetometer_reading[2]));
			}
			else{ // I2C bus and sensor reboot
				printf("READ FAILED | STARTING RECOVERY\n");
				I2C_Recover(bmm150.hi2c, GPIOB, GPIO_PIN_10, GPIOC, GPIO_PIN_12);
				if (!BMM150_init(&bmm150, &hi2c2, soft_correction_matrix, bias_correction_vector)){
					/* Never triggers when only sensor GND is unplugged.
					 * Current probably completes circuit via i2c lines.
					 * This results in BMM150 still being able to communicate, atleast initially.
					 * This can cause non failing i2c transfers, sometimes with garbage data, sometimes without.
					 */
					printf("MAGNETOMETER RECOVERY FAILED\n");
					break;
				}

			}
			HAL_Delay(100);
		}
	}

	printf("ONE TIME CALIBRATION COMPLETE\n");
}

void I2C_Recover(I2C_HandleTypeDef * hi2c, GPIO_TypeDef* scl_port, uint16_t scl_pin, GPIO_TypeDef* sda_port, uint16_t sda_pin){

	HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);

	HAL_I2C_DeInit(hi2c);
	__HAL_RCC_I2C2_FORCE_RESET();    // clears the F4's stuck BUSY flag
	__HAL_RCC_I2C2_RELEASE_RESET();
	I2C_Bus_Clear(scl_port, scl_pin, sda_port, sda_pin);
	HAL_I2C_Init(hi2c);

	HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void I2C_Bus_Clear(GPIO_TypeDef* scl_port, uint16_t scl_pin, GPIO_TypeDef* sda_port, uint16_t sda_pin){

	GPIO_InitTypeDef scl = {0};
	GPIO_InitTypeDef sda = {0};

	if (scl_port == GPIOA || sda_port == GPIOA){
		__HAL_RCC_GPIOA_CLK_ENABLE();
	}
	if (scl_port == GPIOB || sda_port == GPIOB){
		__HAL_RCC_GPIOB_CLK_ENABLE();
	}
	if (scl_port == GPIOC || sda_port == GPIOC){
		__HAL_RCC_GPIOC_CLK_ENABLE();
	}
	if(scl_port == GPIOD || sda_port == GPIOD){
		__HAL_RCC_GPIOD_CLK_ENABLE();
	}

	scl.Pin = scl_pin;
	sda.Pin = sda_pin;

	scl.Mode = GPIO_MODE_OUTPUT_OD;
	sda.Mode = GPIO_MODE_OUTPUT_OD;

	scl.Pull = GPIO_PULLUP;
	sda.Pull = GPIO_PULLUP;

	scl.Speed = GPIO_SPEED_FREQ_LOW;
	sda.Speed = GPIO_SPEED_FREQ_LOW;

	HAL_GPIO_Init(scl_port, &scl);
	HAL_GPIO_Init(sda_port, &sda);

	HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
	HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_SET);
	HAL_Delay(1);

	for (int i = 0; i < 9 && HAL_GPIO_ReadPin(sda_port, sda_pin) == GPIO_PIN_RESET; i++) {
		HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_RESET);
		HAL_Delay(1);
		HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
		HAL_Delay(1);
	}

	HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_RESET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_RESET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
	HAL_Delay(1);
	HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_SET);
	HAL_Delay(1);
}

void trigger_software_reset(){
	__disable_irq();
	NVIC_SystemReset();
	while(1){}
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
