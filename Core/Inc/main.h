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
#define Yellow_Pin GPIO_PIN_13
#define Yellow_GPIO_Port GPIOC
#define Green_Pin GPIO_PIN_14
#define Green_GPIO_Port GPIOC
#define Red_Pin GPIO_PIN_15
#define Red_GPIO_Port GPIOC
#define SOA_Pin GPIO_PIN_0
#define SOA_GPIO_Port GPIOA
#define SOB_Pin GPIO_PIN_1
#define SOB_GPIO_Port GPIOA
#define SOC_Pin GPIO_PIN_2
#define SOC_GPIO_Port GPIOA
#define Mode_Pin GPIO_PIN_5
#define Mode_GPIO_Port GPIOA
#define number_Pin GPIO_PIN_6
#define number_GPIO_Port GPIOA
#define GEAR_PULSE_Pin GPIO_PIN_0
#define GEAR_PULSE_GPIO_Port GPIOB
#define INLC_Pin GPIO_PIN_10
#define INLC_GPIO_Port GPIOB
#define INLB_Pin GPIO_PIN_11
#define INLB_GPIO_Port GPIOB
#define INLA_Pin GPIO_PIN_12
#define INLA_GPIO_Port GPIOB
#define CAL_Pin GPIO_PIN_13
#define CAL_GPIO_Port GPIOB
#define ENABLE_Pin GPIO_PIN_14
#define ENABLE_GPIO_Port GPIOB
#define nFAULT_Pin GPIO_PIN_15
#define nFAULT_GPIO_Port GPIOB
#define INHC_Pin GPIO_PIN_8
#define INHC_GPIO_Port GPIOA
#define INHB_Pin GPIO_PIN_9
#define INHB_GPIO_Port GPIOA
#define INHA_Pin GPIO_PIN_10
#define INHA_GPIO_Port GPIOA
#define CAN_LED_Pin GPIO_PIN_3
#define CAN_LED_GPIO_Port GPIOB
#define Buzzer_Pin GPIO_PIN_9
#define Buzzer_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
/* 1: サーボ基板として動く。BLDC/BDCをCAN(0x300〜0x3FF)で電圧・電流・速度・位置制御し、設定値をFlashに
 *    保存する(App/Comm/ServoCanProtocol.h、docs/can_protocol.md)。main.cのテストモードは使わない。
 *    Flash(64KB)に収めるため、正弦波駆動(BldcMotor_StartSine/SetSineTone)とUARTのコマンドは組み込まない
 * 0: main.cのテストモードに従う */
#define CAN_SERVO_MODE 1

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
