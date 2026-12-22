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
#include "stm32f4xx_hal.h"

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
#define SERIAL_CTS_Pin GPIO_PIN_0
#define SERIAL_CTS_GPIO_Port GPIOF
#define SERIAL_CTS_EXTI_IRQn EXTI0_IRQn
#define SERIAL_DSR_Pin GPIO_PIN_1
#define SERIAL_DSR_GPIO_Port GPIOF
#define SERIAL_DSR_EXTI_IRQn EXTI1_IRQn
#define SERIAL_DCD_Pin GPIO_PIN_2
#define SERIAL_DCD_GPIO_Port GPIOF
#define SERIAL_DCD_EXTI_IRQn EXTI2_IRQn
#define SERIAL_RI_Pin GPIO_PIN_3
#define SERIAL_RI_GPIO_Port GPIOF
#define SERIAL_RI_EXTI_IRQn EXTI3_IRQn
#define SERIAL_DTR_Pin GPIO_PIN_4
#define SERIAL_DTR_GPIO_Port GPIOF
#define SERIAL_RTS_Pin GPIO_PIN_5
#define SERIAL_RTS_GPIO_Port GPIOF
#define SERIAL_DE_Pin GPIO_PIN_6
#define SERIAL_DE_GPIO_Port GPIOF
#define SERIAL_TX_Pin GPIO_PIN_10
#define SERIAL_TX_GPIO_Port GPIOC
#define SERIAL_RX_Pin GPIO_PIN_11
#define SERIAL_RX_GPIO_Port GPIOC

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
