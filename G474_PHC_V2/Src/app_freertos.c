/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "i2c.h"
#include "usart.h"
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} MPU6050_GyroRaw_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU6050_I2C_ADDR              (0x68U << 1)
#define MPU6050_I2C_TIMEOUT_MS        5U
#define MPU6050_REG_SMPLRT_DIV        0x19U
#define MPU6050_REG_CONFIG            0x1AU
#define MPU6050_REG_GYRO_CONFIG       0x1BU
#define MPU6050_REG_GYRO_XOUT_H       0x43U
#define MPU6050_REG_PWR_MGMT_1        0x6BU
#define MPU6050_REG_WHO_AM_I          0x75U
#define MPU6050_WHO_AM_I_VALUE        0x68U

#define BT_UART1_DMA_RX_SIZE          64U
#define BT_UART1_RX_STRING_SIZE       64U
#define BT_UART1_TX_TIMEOUT_MS        20U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile int16_t MPU6050_GyroX_Raw = 0;
volatile int16_t MPU6050_GyroY_Raw = 0;
volatile int16_t MPU6050_GyroZ_Raw = 0;
volatile uint8_t MPU6050_GyroDataReady = 0;
volatile HAL_StatusTypeDef MPU6050_LastStatus = HAL_ERROR;

char BT_UART1_RxString[BT_UART1_RX_STRING_SIZE];
volatile uint8_t BT_UART1_RxStringReady = 0;
volatile uint16_t BT_UART1_RxStringLength = 0;
volatile uint32_t BT_UART1_RxOverflowCount = 0;
volatile HAL_StatusTypeDef BT_UART1_LastRxStatus = HAL_ERROR;
volatile HAL_StatusTypeDef BT_UART1_LastTxStatus = HAL_OK;

static uint8_t MPU6050_Initialized = 0;
static uint8_t BT_UART1_DmaRxBuffer[BT_UART1_DMA_RX_SIZE];
static char BT_UART1_RxBuildBuffer[BT_UART1_RX_STRING_SIZE];
static uint16_t BT_UART1_RxBuildLength = 0;
static uint8_t BT_UART1_RxStarted = 0;

/* USER CODE END Variables */
osThreadId mediumFrequencyHandle;
osThreadId safetyHandle;
osThreadId TASK_5MSHandle;
osThreadId TASK_10MSHandle;
osThreadId TASK_20MSHandle;
osThreadId TASK_50MSHandle;
osThreadId TASK_100MSHandle;
osThreadId TASK_1000MSHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static HAL_StatusTypeDef MPU6050_WriteReg(uint8_t reg, uint8_t value);
static HAL_StatusTypeDef MPU6050_Init(void);
static HAL_StatusTypeDef MPU6050_ReadGyroRaw(MPU6050_GyroRaw_t *gyro);
static void MPU6050_Task5ms(void);
static HAL_StatusTypeDef BT_UART1_StartReceive(void);
static void BT_UART1_CommitRxString(void);
static void BT_UART1_ProcessByte(uint8_t data);
static void BT_UART1_Task50ms(void);
void BT_UART1_SendString(const char *text);

/* USER CODE END FunctionPrototypes */

void startMediumFrequencyTask(void const * argument);
extern void StartSafetyTask(void const * argument);
void TASK_5MS_FUN(void const * argument);
void TASK_10MS_FUN(void const * argument);
void TASK_20MS_FUN(void const * argument);
void TASK_50MS_FUN(void const * argument);
void TASK_100MS_FUN(void const * argument);
void TASK_1000MS_FUN(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of mediumFrequency */
  osThreadDef(mediumFrequency, startMediumFrequencyTask, osPriorityNormal, 0, 128);
  mediumFrequencyHandle = osThreadCreate(osThread(mediumFrequency), NULL);

  /* definition and creation of safety */
  osThreadDef(safety, StartSafetyTask, osPriorityAboveNormal, 0, 128);
  safetyHandle = osThreadCreate(osThread(safety), NULL);

  /* definition and creation of TASK_5MS */
  osThreadDef(TASK_5MS, TASK_5MS_FUN, osPriorityIdle, 0, 128);
  TASK_5MSHandle = osThreadCreate(osThread(TASK_5MS), NULL);

  /* definition and creation of TASK_10MS */
  osThreadDef(TASK_10MS, TASK_10MS_FUN, osPriorityIdle, 0, 128);
  TASK_10MSHandle = osThreadCreate(osThread(TASK_10MS), NULL);

  /* definition and creation of TASK_20MS */
  osThreadDef(TASK_20MS, TASK_20MS_FUN, osPriorityIdle, 0, 128);
  TASK_20MSHandle = osThreadCreate(osThread(TASK_20MS), NULL);

  /* definition and creation of TASK_50MS */
  osThreadDef(TASK_50MS, TASK_50MS_FUN, osPriorityIdle, 0, 128);
  TASK_50MSHandle = osThreadCreate(osThread(TASK_50MS), NULL);

  /* definition and creation of TASK_100MS */
  osThreadDef(TASK_100MS, TASK_100MS_FUN, osPriorityIdle, 0, 128);
  TASK_100MSHandle = osThreadCreate(osThread(TASK_100MS), NULL);

  /* definition and creation of TASK_1000MS */
  osThreadDef(TASK_1000MS, TASK_1000MS_FUN, osPriorityIdle, 0, 128);
  TASK_1000MSHandle = osThreadCreate(osThread(TASK_1000MS), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_startMediumFrequencyTask */
/**
  * @brief  Function implementing the mediumFrequency thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_startMediumFrequencyTask */
__weak void startMediumFrequencyTask(void const * argument)
{
  /* USER CODE BEGIN startMediumFrequencyTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END startMediumFrequencyTask */
}

/* USER CODE BEGIN Header_TASK_5MS_FUN */
/**
* @brief Function implementing the TASK_5MS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TASK_5MS_FUN */
void TASK_5MS_FUN(void const * argument)
{
  /* USER CODE BEGIN TASK_5MS_FUN */
  TickType_t lastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    MPU6050_Task5ms();
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(5));
  }
  /* USER CODE END TASK_5MS_FUN */
}

/* USER CODE BEGIN Header_TASK_10MS_FUN */
/**
* @brief Function implementing the TASK_10MS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TASK_10MS_FUN */
void TASK_10MS_FUN(void const * argument)
{
  /* USER CODE BEGIN TASK_10MS_FUN */
  /* Infinite loop */
  for(;;)
  {
    osDelay(10);
  }
  /* USER CODE END TASK_10MS_FUN */
}

/* USER CODE BEGIN Header_TASK_20MS_FUN */
/**
* @brief Function implementing the TASK_20MS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TASK_20MS_FUN */
void TASK_20MS_FUN(void const * argument)
{
  /* USER CODE BEGIN TASK_20MS_FUN */
  /* Infinite loop */
  for(;;)
  {
    osDelay(20);
  }
  /* USER CODE END TASK_20MS_FUN */
}

/* USER CODE BEGIN Header_TASK_50MS_FUN */
/**
* @brief Function implementing the TASK_50MS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TASK_50MS_FUN */
void TASK_50MS_FUN(void const * argument)
{
  /* USER CODE BEGIN TASK_50MS_FUN */
  /* Infinite loop */
  for(;;)
  {
    BT_UART1_Task50ms();
    osDelay(50);
  }
  /* USER CODE END TASK_50MS_FUN */
}

/* USER CODE BEGIN Header_TASK_100MS_FUN */
/**
* @brief Function implementing the TASK_100MS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TASK_100MS_FUN */
void TASK_100MS_FUN(void const * argument)
{
  /* USER CODE BEGIN TASK_100MS_FUN */
  /* Infinite loop */
  for(;;)
  {
    osDelay(100);
  }
  /* USER CODE END TASK_100MS_FUN */
}

/* USER CODE BEGIN Header_TASK_1000MS_FUN */
/**
* @brief Function implementing the TASK_1000MS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TASK_1000MS_FUN */
void TASK_1000MS_FUN(void const * argument)
{
  /* USER CODE BEGIN TASK_1000MS_FUN */
  /* Infinite loop */
  for(;;)
  {
    BT_UART1_SendString("hello\r\n");
    osDelay(1000);
  }
  /* USER CODE END TASK_1000MS_FUN */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static HAL_StatusTypeDef MPU6050_WriteReg(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1,
                           MPU6050_I2C_ADDR,
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &value,
                           1U,
                           MPU6050_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef MPU6050_Init(void)
{
  uint8_t whoAmI = 0U;
  HAL_StatusTypeDef status;

  status = HAL_I2C_IsDeviceReady(&hi2c1, MPU6050_I2C_ADDR, 2U, MPU6050_I2C_TIMEOUT_MS);
  if (HAL_OK != status)
  {
    return status;
  }

  status = HAL_I2C_Mem_Read(&hi2c1,
                            MPU6050_I2C_ADDR,
                            MPU6050_REG_WHO_AM_I,
                            I2C_MEMADD_SIZE_8BIT,
                            &whoAmI,
                            1U,
                            MPU6050_I2C_TIMEOUT_MS);
  if (HAL_OK != status)
  {
    return status;
  }

  if (MPU6050_WHO_AM_I_VALUE != whoAmI)
  {
    return HAL_ERROR;
  }

  status = MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x00U);
  if (HAL_OK != status)
  {
    return status;
  }

  status = MPU6050_WriteReg(MPU6050_REG_SMPLRT_DIV, 0x04U);
  if (HAL_OK != status)
  {
    return status;
  }

  status = MPU6050_WriteReg(MPU6050_REG_CONFIG, 0x03U);
  if (HAL_OK != status)
  {
    return status;
  }

  return MPU6050_WriteReg(MPU6050_REG_GYRO_CONFIG, 0x00U);
}

static HAL_StatusTypeDef MPU6050_ReadGyroRaw(MPU6050_GyroRaw_t *gyro)
{
  uint8_t data[6];
  HAL_StatusTypeDef status;

  status = HAL_I2C_Mem_Read(&hi2c1,
                            MPU6050_I2C_ADDR,
                            MPU6050_REG_GYRO_XOUT_H,
                            I2C_MEMADD_SIZE_8BIT,
                            data,
                            (uint16_t)sizeof(data),
                            MPU6050_I2C_TIMEOUT_MS);
  if (HAL_OK == status)
  {
    gyro->x = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    gyro->y = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    gyro->z = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
  }

  return status;
}

static void MPU6050_Task5ms(void)
{
  MPU6050_GyroRaw_t gyro;
  HAL_StatusTypeDef status;

  if (0U == MPU6050_Initialized)
  {
    status = MPU6050_Init();
    MPU6050_LastStatus = status;
    if (HAL_OK != status)
    {
      MPU6050_GyroDataReady = 0U;
      return;
    }

    MPU6050_Initialized = 1U;
  }

  status = MPU6050_ReadGyroRaw(&gyro);
  MPU6050_LastStatus = status;
  if (HAL_OK == status)
  {
    MPU6050_GyroX_Raw = gyro.x;
    MPU6050_GyroY_Raw = gyro.y;
    MPU6050_GyroZ_Raw = gyro.z;
    MPU6050_GyroDataReady = 1U;
  }
  else
  {
    MPU6050_GyroDataReady = 0U;
  }
}

static HAL_StatusTypeDef BT_UART1_StartReceive(void)
{
  HAL_StatusTypeDef status;

  status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1,
                                        BT_UART1_DmaRxBuffer,
                                        (uint16_t)sizeof(BT_UART1_DmaRxBuffer));
  BT_UART1_LastRxStatus = status;
  if (HAL_OK == status)
  {
    BT_UART1_RxStarted = 1U;
    if (huart1.hdmarx != NULL)
    {
      __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    }
  }
  else
  {
    BT_UART1_RxStarted = 0U;
  }

  return status;
}

static void BT_UART1_CommitRxString(void)
{
  BT_UART1_RxStringReady = 0U;
  (void)memset(BT_UART1_RxString, 0, BT_UART1_RX_STRING_SIZE);

  if (BT_UART1_RxBuildLength > 0U)
  {
    (void)memcpy(BT_UART1_RxString,
                 BT_UART1_RxBuildBuffer,
                 BT_UART1_RxBuildLength);
  }

  BT_UART1_RxStringLength = BT_UART1_RxBuildLength;
  BT_UART1_RxStringReady = 1U;

  BT_UART1_RxBuildLength = 0U;
  (void)memset(BT_UART1_RxBuildBuffer, 0, BT_UART1_RX_STRING_SIZE);
}

static void BT_UART1_ProcessByte(uint8_t data)
{
  if (('\n' == data) || ('\r' == data))
  {
    if (BT_UART1_RxBuildLength > 0U)
    {
      BT_UART1_CommitRxString();
    }
    return;
  }

  if (BT_UART1_RxBuildLength < (BT_UART1_RX_STRING_SIZE - 1U))
  {
    BT_UART1_RxBuildBuffer[BT_UART1_RxBuildLength] = (char)data;
    BT_UART1_RxBuildLength++;
  }
  else
  {
    BT_UART1_RxOverflowCount++;
    BT_UART1_RxBuildLength = 0U;
    (void)memset(BT_UART1_RxBuildBuffer, 0, BT_UART1_RX_STRING_SIZE);
  }
}

static void BT_UART1_Task50ms(void)
{
  if (0U == BT_UART1_RxStarted)
  {
    (void)BT_UART1_StartReceive();
  }
}

void BT_UART1_SendString(const char *text)
{
  size_t length;

  if (NULL == text)
  {
    return;
  }

  length = strlen(text);
  if (0U == length)
  {
    return;
  }

  if (length > 0xFFFFU)
  {
    length = 0xFFFFU;
  }

  BT_UART1_LastTxStatus = HAL_UART_Transmit(&huart1,
                                            (uint8_t *)text,
                                            (uint16_t)length,
                                            BT_UART1_TX_TIMEOUT_MS);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  uint16_t index;

  if (huart->Instance != USART1)
  {
    return;
  }

  for (index = 0U; index < Size; index++)
  {
    BT_UART1_ProcessByte(BT_UART1_DmaRxBuffer[index]);
  }

  BT_UART1_RxStarted = 0U;
  (void)BT_UART1_StartReceive();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }

  BT_UART1_RxStarted = 0U;
  (void)BT_UART1_StartReceive();
}

/* USER CODE END Application */

