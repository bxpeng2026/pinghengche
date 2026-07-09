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

#include "motorcontrol.h"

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
extern char BT_UART1_RxString[];
extern volatile uint8_t BT_UART1_RxStringReady;
extern volatile uint16_t BT_UART1_RxStringLength;
extern volatile uint32_t BT_UART1_RxOverflowCount;
extern volatile int16_t MPU6050_GyroX_Raw;
extern volatile int16_t MPU6050_GyroY_Raw;
extern volatile int16_t MPU6050_GyroZ_Raw;
extern volatile int16_t MPU6050_AccelX_Raw;
extern volatile int16_t MPU6050_AccelY_Raw;
extern volatile int16_t MPU6050_AccelZ_Raw;
extern volatile int16_t MPU6050_Temp_Raw;
extern volatile uint8_t MPU6050_RawBytes[];
extern volatile uint8_t MPU6050_GyroDataReady;
extern volatile HAL_StatusTypeDef MPU6050_LastStatus;
extern volatile uint8_t MPU6050_ActiveI2CAddr;
extern volatile uint8_t MPU6050_LastWhoAmI;
extern volatile uint32_t MPU6050_ReadOkCount;
extern volatile uint32_t MPU6050_ReadErrorCount;
extern volatile uint8_t MPU6050_DebugStage;
extern volatile uint32_t MPU6050_LastErrorCode;
extern volatile uint8_t Balance_ControlEnabled;
extern volatile uint8_t Balance_GyroX_Calibrated;
extern volatile int16_t Balance_GyroX_OffsetRaw;
extern volatile int16_t Balance_GyroX_ErrorRaw;
extern volatile float_t Balance_GyroX_Dps;
extern volatile uint8_t Balance_GyroY_Calibrated;
extern volatile int16_t Balance_GyroY_OffsetRaw;
extern volatile int16_t Balance_GyroY_ErrorRaw;
extern volatile float_t Balance_GyroY_Dps;
extern volatile float_t Balance_AccelAngleX_Deg;
extern volatile float_t Balance_AccelAngleY_Deg;
extern volatile float_t Balance_AccelAngleZ_Deg;
extern volatile float_t Balance_AngleX_Deg;
extern volatile float_t Balance_AngleX_ZeroDeg;
extern volatile float_t Balance_AngleX_ErrorDeg;
extern volatile float_t Balance_AngleY_Deg;
extern volatile float_t Balance_AngleY_ZeroDeg;
extern volatile float_t Balance_AngleY_ErrorDeg;
extern volatile float_t Balance_AngleKpTorqueAPerDeg;
extern volatile float_t Balance_GyroKdTorqueAPerDps;
extern volatile float_t Balance_AngleDeadbandDeg;
extern volatile float_t Balance_FallAngleDeg;
extern volatile int8_t Balance_GyroX_Direction;
extern volatile int8_t Balance_GyroY_Direction;
extern volatile float_t Balance_MinTorqueA;
extern volatile float_t Balance_MaxTorqueA;
extern volatile float_t Balance_OutputTorqueA;
extern volatile float_t Balance_TorqueSlewA_PerMs;
extern volatile float_t Balance_Motor1_TorqueDirection;
extern volatile float_t Balance_Motor2_TorqueDirection;

void BT_UART1_SendString(const char *text);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define M1_BUS_VOLTAGE_GPIO_Port BUS_VOLTAGE_GPIO_Port
#define M1_BUS_VOLTAGE_Pin BUS_VOLTAGE_Pin
#define M2_BUS_VOLTAGE_GPIO_Port BUS_VOLTAGE_GPIO_Port
#define M2_BUS_VOLTAGE_Pin BUS_VOLTAGE_Pin
#define M1_CURR_AMPL_W_Pin GPIO_PIN_1
#define M1_CURR_AMPL_W_GPIO_Port GPIOC
#define M1_CURR_AMPL_V_Pin GPIO_PIN_2
#define M1_CURR_AMPL_V_GPIO_Port GPIOC
#define M1_CURR_AMPL_U_Pin GPIO_PIN_3
#define M1_CURR_AMPL_U_GPIO_Port GPIOC
#define BUS_VOLTAGE_Pin GPIO_PIN_3
#define BUS_VOLTAGE_GPIO_Port GPIOA
#define M1_ENCODER_A_Pin GPIO_PIN_6
#define M1_ENCODER_A_GPIO_Port GPIOA
#define M1_ENCODER_B_Pin GPIO_PIN_7
#define M1_ENCODER_B_GPIO_Port GPIOA
#define M2_CURR_AMPL_W_Pin GPIO_PIN_7
#define M2_CURR_AMPL_W_GPIO_Port GPIOE
#define M2_CURR_AMPL_V_Pin GPIO_PIN_8
#define M2_CURR_AMPL_V_GPIO_Port GPIOE
#define M2_CURR_AMPL_U_Pin GPIO_PIN_10
#define M2_CURR_AMPL_U_GPIO_Port GPIOE
#define M2_ENCODER_A_Pin GPIO_PIN_12
#define M2_ENCODER_A_GPIO_Port GPIOD
#define M2_ENCODER_B_Pin GPIO_PIN_13
#define M2_ENCODER_B_GPIO_Port GPIOD
#define M2_PWM_UH_Pin GPIO_PIN_6
#define M2_PWM_UH_GPIO_Port GPIOC
#define M2_PWM_VH_Pin GPIO_PIN_7
#define M2_PWM_VH_GPIO_Port GPIOC
#define M2_PWM_WH_Pin GPIO_PIN_8
#define M2_PWM_WH_GPIO_Port GPIOC
#define M2_PWM_EN_UVW_Pin GPIO_PIN_9
#define M2_PWM_EN_UVW_GPIO_Port GPIOC
#define M1_PWM_UH_Pin GPIO_PIN_8
#define M1_PWM_UH_GPIO_Port GPIOA
#define M1_PWM_VH_Pin GPIO_PIN_9
#define M1_PWM_VH_GPIO_Port GPIOA
#define M1_PWM_WH_Pin GPIO_PIN_10
#define M1_PWM_WH_GPIO_Port GPIOA
#define M1_PWM_EN_UVW_Pin GPIO_PIN_11
#define M1_PWM_EN_UVW_GPIO_Port GPIOA
#define I2C_INT_Pin GPIO_PIN_10
#define I2C_INT_GPIO_Port GPIOC
#define KEY1_Pin GPIO_PIN_0
#define KEY1_GPIO_Port GPIOD
#define UART_TX_Pin GPIO_PIN_5
#define UART_TX_GPIO_Port GPIOD
#define UART_RX_Pin GPIO_PIN_6
#define UART_RX_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
