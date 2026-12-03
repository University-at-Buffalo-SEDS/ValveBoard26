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
void cdc_printf_init(void);
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Solenoid_Current_Pin GPIO_PIN_0
#define Solenoid_Current_GPIO_Port GPIOC
#define DUMP_SERVO_Pin GPIO_PIN_0
#define DUMP_SERVO_GPIO_Port GPIOA
#define NORMALLY_OPEN_Pin GPIO_PIN_1
#define NORMALLY_OPEN_GPIO_Port GPIOA
#define Solenoid_Pin GPIO_PIN_11
#define Solenoid_GPIO_Port GPIOB
#define DUMP_SIGNAL_Pin GPIO_PIN_12
#define DUMP_SIGNAL_GPIO_Port GPIOB
#define PRESS_IN_Pin GPIO_PIN_13
#define PRESS_IN_GPIO_Port GPIOB
#define Continuity_Pin GPIO_PIN_15
#define Continuity_GPIO_Port GPIOB
#define NO_SIGNAL_Pin GPIO_PIN_6
#define NO_SIGNAL_GPIO_Port GPIOC
#define PILOT_SIGNAL_Pin GPIO_PIN_7
#define PILOT_SIGNAL_GPIO_Port GPIOC
#define BLUE_LED_Pin GPIO_PIN_8
#define BLUE_LED_GPIO_Port GPIOC
#define BUZZER_Pin GPIO_PIN_9
#define BUZZER_GPIO_Port GPIOC
#define GREEN_LED_Pin GPIO_PIN_10
#define GREEN_LED_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
