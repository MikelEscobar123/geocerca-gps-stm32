/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
#define GPS_TIMEOUT_MS   3000U  // Sin posicion valida este tiempo = sin GPS
#define GPS_MIN_SATS     4U     // Satelites minimos para aceptar la posicion
#define GPS_MAX_HDOP     5.0    // HDOP maximo para aceptar la posicion
#define TELEMETRIA_MS    250U   // Linea "GPS=..." 4 veces por segundo
#define SATELITES_MS     1000U  // Linea "SAT ..." una vez por segundo
#define RX_VIVO_MS       2000U  // Sin tramas del GPS este tiempo = modulo sin datos
#define TAM_TRAMA        100    // Tamano de rxBuffer y trama (una trama NMEA mide como mucho 82)
#define MAX_CAMPOS       24     // Campos maximos de una trama
#define MAX_SATS         16     // Satelites guardados de las tramas GSV

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
