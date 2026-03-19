/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32f1xx_hal.h"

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
#define ADC_Current_Pin GPIO_PIN_7
#define ADC_Current_GPIO_Port GPIOA
#define Bottom_Pin GPIO_PIN_8
#define Bottom_GPIO_Port GPIOE
#define Top_Pin GPIO_PIN_9
#define Top_GPIO_Port GPIOE
#define EXT_Trig_oscil_Pin GPIO_PIN_10
#define EXT_Trig_oscil_GPIO_Port GPIOE
#define IMAX_PWMref_Pin GPIO_PIN_10
#define IMAX_PWMref_GPIO_Port GPIOB
#define signal_Pin GPIO_PIN_13
#define signal_GPIO_Port GPIOB
#define signal2_Pin GPIO_PIN_14
#define signal2_GPIO_Port GPIOB
#define In0_Pin GPIO_PIN_8
#define In0_GPIO_Port GPIOD
#define Fault_Pin GPIO_PIN_9
#define Fault_GPIO_Port GPIOD
#define Fault_EXTI_IRQn EXTI9_5_IRQn
#define Out_3_Pin GPIO_PIN_12
#define Out_3_GPIO_Port GPIOD
#define Out_1_Pin GPIO_PIN_13
#define Out_1_GPIO_Port GPIOD
#define Out_2_Pin GPIO_PIN_6
#define Out_2_GPIO_Port GPIOC
#define Out_0_Pin GPIO_PIN_7
#define Out_0_GPIO_Port GPIOC
#define Red_LED_Pin GPIO_PIN_8
#define Red_LED_GPIO_Port GPIOA
#define CSH_Pin GPIO_PIN_10
#define CSH_GPIO_Port GPIOC
#define DSH_Pin GPIO_PIN_12
#define DSH_GPIO_Port GPIOC
#define Bit_5_input_Pin GPIO_PIN_2
#define Bit_5_input_GPIO_Port GPIOD
#define Bit_4_input_Pin GPIO_PIN_3
#define Bit_4_input_GPIO_Port GPIOD
#define Bit_3_Pin GPIO_PIN_4
#define Bit_3_GPIO_Port GPIOD
#define BK_Pin GPIO_PIN_5
#define BK_GPIO_Port GPIOD
#define BK_EXTI_IRQn EXTI9_5_IRQn
#define Bit_1_Pin GPIO_PIN_6
#define Bit_1_GPIO_Port GPIOD
#define Bit0_Pin GPIO_PIN_7
#define Bit0_GPIO_Port GPIOD
#define U_____Pin GPIO_PIN_1
#define U_____GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
