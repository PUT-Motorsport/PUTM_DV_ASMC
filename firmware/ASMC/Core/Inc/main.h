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
#include "stm32g4xx_hal.h"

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

/* Private defines -----------------------------------------------------------*/
#define STBY_CAN_1_Pin GPIO_PIN_2
#define STBY_CAN_1_GPIO_Port GPIOC
#define STBY_CAN_2_Pin GPIO_PIN_3
#define STBY_CAN_2_GPIO_Port GPIOC
#define FUSE_IS0_Pin GPIO_PIN_0
#define FUSE_IS0_GPIO_Port GPIOA
#define FUSE_IS1_Pin GPIO_PIN_1
#define FUSE_IS1_GPIO_Port GPIOA
#define AS_SENSE_Pin GPIO_PIN_2
#define AS_SENSE_GPIO_Port GPIOA
#define RES_SENSE_Pin GPIO_PIN_3
#define RES_SENSE_GPIO_Port GPIOA
#define RES_BYPASS_Pin GPIO_PIN_4
#define RES_BYPASS_GPIO_Port GPIOA
#define BUZZER_Pin GPIO_PIN_14
#define BUZZER_GPIO_Port GPIOB
#define ASSI_SIG1_Pin GPIO_PIN_15
#define ASSI_SIG1_GPIO_Port GPIOB
#define ASSI_SIG2_Pin GPIO_PIN_7
#define ASSI_SIG2_GPIO_Port GPIOC
#define LHI1_Pin GPIO_PIN_8
#define LHI1_GPIO_Port GPIOC
#define LHI0_Pin GPIO_PIN_9
#define LHI0_GPIO_Port GPIOC
#define SPI1_CSN1_Pin GPIO_PIN_8
#define SPI1_CSN1_GPIO_Port GPIOA
#define SPI1_CSN2_Pin GPIO_PIN_9
#define SPI1_CSN2_GPIO_Port GPIOA
#define DEBUG_LED_4_Pin GPIO_PIN_15
#define DEBUG_LED_4_GPIO_Port GPIOA
#define DEBUG_LED_3_Pin GPIO_PIN_10
#define DEBUG_LED_3_GPIO_Port GPIOC
#define DEBUG_LED_2_Pin GPIO_PIN_11
#define DEBUG_LED_2_GPIO_Port GPIOC
#define DEBUG_LED_1_Pin GPIO_PIN_12
#define DEBUG_LED_1_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
