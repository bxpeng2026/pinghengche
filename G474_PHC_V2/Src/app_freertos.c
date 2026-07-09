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
#include "mc_api.h"
#include "usart.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  MPU6050_DMA_STATE_WHO_AM_I_START = 0,
  MPU6050_DMA_STATE_WHO_AM_I_WAIT,
  MPU6050_DMA_STATE_PWR_START,
  MPU6050_DMA_STATE_PWR_WAIT,
  MPU6050_DMA_STATE_WAKE_DELAY,
  MPU6050_DMA_STATE_SMPLRT_START,
  MPU6050_DMA_STATE_SMPLRT_WAIT,
  MPU6050_DMA_STATE_CONFIG_START,
  MPU6050_DMA_STATE_CONFIG_WAIT,
  MPU6050_DMA_STATE_ACCEL_START,
  MPU6050_DMA_STATE_ACCEL_WAIT,
  MPU6050_DMA_STATE_GYRO_START,
  MPU6050_DMA_STATE_GYRO_WAIT,
  MPU6050_DMA_STATE_READY,
  MPU6050_DMA_STATE_READ_WAIT
} MPU6050_DmaState_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU6050_I2C_ADDR              (0x68U << 1)
#define MPU6050_REG_SMPLRT_DIV        0x19U
#define MPU6050_REG_CONFIG            0x1AU
#define MPU6050_REG_GYRO_CONFIG       0x1BU
#define MPU6050_REG_ACCEL_CONFIG      0x1CU
#define MPU6050_REG_ACCEL_XOUT_H      0x3BU
#define MPU6050_REG_PWR_MGMT_1        0x6BU
#define MPU6050_REG_WHO_AM_I          0x75U
#define MPU6050_WHO_AM_I_VALUE        0x68U
#define MPU6050_GYRO_LSB_PER_DPS      131.0f
#define MPU6050_RAD_TO_DEG            57.2957795f
#define MPU6050_TASK_PERIOD_MS        1U
#define MPU6050_RETRY_DELAY_MS        100U
#define MPU6050_MAX_READ_FAIL_COUNT   10U
#define MPU6050_DMA_RX_SIZE           14U
#define MPU6050_DMA_TIMEOUT_MS        10U

#define BT_UART1_DMA_RX_SIZE          64U
#define BT_UART1_RX_STRING_SIZE       64U
#define BT_UART1_TX_TIMEOUT_MS        20U

#define TASK_5MS_PERIOD_MS            5U
#define BALANCE_TASK_PERIOD_SEC       0.001f
#define BALANCE_FILTER_ALPHA          0.996f
#define BALANCE_DEFAULT_ANGLE_KP_TORQUE_A_PER_DEG 0.03f
#define BALANCE_DEFAULT_GYRO_KD_TORQUE_A_PER_DPS 0.005f
#define BALANCE_DEFAULT_ANGLE_DEADBAND_DEG 1.0f
#define BALANCE_DEFAULT_FALL_ANGLE_DEG 45.0f
#define BALANCE_DEFAULT_MIN_TORQUE_A  0.0f
#define BALANCE_DEFAULT_MAX_TORQUE_A  0.8f
#define BALANCE_DEFAULT_TORQUE_SLEW_A_PER_MS 0.014f
#define BALANCE_DEFAULT_MOTOR1_TORQUE_DIR 1.0f
#define BALANCE_DEFAULT_MOTOR2_TORQUE_DIR -1.0f
#define KEY1_TASK_PERIOD_MS           10U
#define KEY1_DEBOUNCE_COUNT           3U
#define KEY1_PRESSED_LEVEL            GPIO_PIN_RESET

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile int16_t MPU6050_GyroX_Raw = 0;
volatile int16_t MPU6050_GyroY_Raw = 0;
volatile int16_t MPU6050_GyroZ_Raw = 0;
volatile int16_t MPU6050_AccelX_Raw = 0;
volatile int16_t MPU6050_AccelY_Raw = 0;
volatile int16_t MPU6050_AccelZ_Raw = 0;
volatile int16_t MPU6050_Temp_Raw = 0;
volatile uint8_t MPU6050_RawBytes[MPU6050_DMA_RX_SIZE];
volatile uint8_t MPU6050_GyroDataReady = 0;
volatile HAL_StatusTypeDef MPU6050_LastStatus = HAL_ERROR;
volatile uint8_t MPU6050_LastWhoAmI = 0U;
volatile uint32_t MPU6050_ReadOkCount = 0U;
volatile uint32_t MPU6050_ReadErrorCount = 0U;
volatile uint8_t MPU6050_ActiveI2CAddr = MPU6050_I2C_ADDR;
volatile uint8_t MPU6050_DebugStage = 0U;
volatile uint32_t MPU6050_LastErrorCode = 0U;

volatile uint8_t Balance_ControlEnabled = 0U;
volatile uint8_t Balance_GyroX_Calibrated = 0U;
volatile int16_t Balance_GyroX_OffsetRaw = 0;
volatile int16_t Balance_GyroX_ErrorRaw = 0;
volatile float_t Balance_GyroX_Dps = 0.0f;
volatile uint8_t Balance_GyroY_Calibrated = 1U;
volatile int16_t Balance_GyroY_OffsetRaw = 0;
volatile int16_t Balance_GyroY_ErrorRaw = 0;
volatile float_t Balance_GyroY_Dps = 0.0f;
volatile float_t Balance_AccelAngleX_Deg = 0.0f;
volatile float_t Balance_AccelAngleY_Deg = 0.0f;
volatile float_t Balance_AccelAngleZ_Deg = 0.0f;
volatile float_t Balance_AngleX_Deg = 0.0f;
volatile float_t Balance_AngleX_ZeroDeg = 0.0f;
volatile float_t Balance_AngleX_ErrorDeg = 0.0f;
volatile float_t Balance_AngleY_Deg = 0.0f;
volatile float_t Balance_AngleY_ZeroDeg = 0.0f;
volatile float_t Balance_AngleY_ErrorDeg = 0.0f;
volatile float_t Balance_AngleKpTorqueAPerDeg = BALANCE_DEFAULT_ANGLE_KP_TORQUE_A_PER_DEG;
volatile float_t Balance_GyroKdTorqueAPerDps = BALANCE_DEFAULT_GYRO_KD_TORQUE_A_PER_DPS;
volatile float_t Balance_AngleDeadbandDeg = BALANCE_DEFAULT_ANGLE_DEADBAND_DEG;
volatile float_t Balance_FallAngleDeg = BALANCE_DEFAULT_FALL_ANGLE_DEG;
volatile int8_t Balance_GyroX_Direction = -1;
volatile int8_t Balance_GyroY_Direction = -1;
volatile float_t Balance_MinTorqueA = BALANCE_DEFAULT_MIN_TORQUE_A;
volatile float_t Balance_MaxTorqueA = BALANCE_DEFAULT_MAX_TORQUE_A;
volatile float_t Balance_OutputTorqueA = 0.0f;
volatile float_t Balance_TorqueSlewA_PerMs = BALANCE_DEFAULT_TORQUE_SLEW_A_PER_MS;
volatile float_t Balance_Motor1_TorqueDirection = BALANCE_DEFAULT_MOTOR1_TORQUE_DIR;
volatile float_t Balance_Motor2_TorqueDirection = BALANCE_DEFAULT_MOTOR2_TORQUE_DIR;

char BT_UART1_RxString[BT_UART1_RX_STRING_SIZE];
volatile uint8_t BT_UART1_RxStringReady = 0;
volatile uint16_t BT_UART1_RxStringLength = 0;
volatile uint32_t BT_UART1_RxOverflowCount = 0;
volatile HAL_StatusTypeDef BT_UART1_LastRxStatus = HAL_ERROR;
volatile HAL_StatusTypeDef BT_UART1_LastTxStatus = HAL_OK;

static uint8_t Balance_FilterInitialized = 0U;
static uint8_t Balance_StartRequested = 0U;
static float_t Balance_LastOutputTorqueA = 0.0f;
static uint8_t MPU6050_InitDone = 0U;
static uint8_t MPU6050_InitDelayMs = 100U;
static uint8_t MPU6050_RetryDelayMs = 0U;
static uint8_t MPU6050_ReadFailCount = 0U;
static MPU6050_DmaState_t MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_START;
static uint8_t MPU6050_DmaRxBuffer[MPU6050_DMA_RX_SIZE];
static uint8_t MPU6050_DmaWhoAmIBuffer[1];
static uint8_t MPU6050_DmaTxValue = 0U;
static uint8_t MPU6050_PostWriteDelayMs = 0U;
static uint8_t MPU6050_DmaElapsedMs = 0U;
static volatile uint8_t MPU6050_DmaRxComplete = 0U;
static volatile uint8_t MPU6050_DmaTxComplete = 0U;
static volatile uint8_t MPU6050_DmaError = 0U;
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
osThreadId TASK_1MSHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static HAL_StatusTypeDef MPU6050_StartReadDma(uint8_t reg, uint8_t *buffer, uint16_t length);
static HAL_StatusTypeDef MPU6050_StartWriteDma(uint8_t reg, uint8_t value);
static uint8_t MPU6050_DmaTimedOut(void);
static void MPU6050_HandleInitError(void);
static void MPU6050_HandleReadError(void);
static void MPU6050_ProcessDmaSample(void);
static void MPU6050_Update1ms(void);
static float_t Balance_ApplyTorqueLimitA(float_t torqueA);
static float_t Balance_ApplyTorqueSlewA(float_t torqueA);
static void Balance_ResetTorqueOutput(void);
static void Balance_CommandTorqueA(float_t forwardTorqueA);
static void Balance_Control1ms(void);
static void Balance_ServiceStartRequest(void);
static void Balance_StartControl(void);
static void Balance_StopControl(void);
static void KEY1_Task10ms(void);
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
void TASK_1MS_FUN(void const * argument);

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
  osThreadDef(TASK_5MS, TASK_5MS_FUN, osPriorityNormal, 0, 128);
  TASK_5MSHandle = osThreadCreate(osThread(TASK_5MS), NULL);

  /* definition and creation of TASK_10MS */
  osThreadDef(TASK_10MS, TASK_10MS_FUN, osPriorityNormal, 0, 128);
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

  /* definition and creation of TASK_1MS */
  osThreadDef(TASK_1MS, TASK_1MS_FUN, osPriorityNormal, 0, 256);
  TASK_1MSHandle = osThreadCreate(osThread(TASK_1MS), NULL);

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
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(TASK_5MS_PERIOD_MS));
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
  TickType_t lastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    KEY1_Task10ms();
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(KEY1_TASK_PERIOD_MS));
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
  static char uartText[128];
  uint8_t rawIndex;
  uint8_t rawBytes[MPU6050_DMA_RX_SIZE];
  int16_t accelXRaw;
  int16_t accelYRaw;
  int16_t accelZRaw;
  int16_t tempRaw;
  int16_t gyroXRaw;
  int16_t gyroYRaw;
  int16_t gyroZRaw;
  int32_t angleYCentiDeg;
  int32_t angleErrCentiDeg;
  int32_t gyroYCentiDps;
  int length;

  /* Infinite loop */
  for(;;)
  {
    accelXRaw = MPU6050_AccelX_Raw;
    accelYRaw = MPU6050_AccelY_Raw;
    accelZRaw = MPU6050_AccelZ_Raw;
    tempRaw = MPU6050_Temp_Raw;
    gyroXRaw = MPU6050_GyroX_Raw;
    gyroYRaw = MPU6050_GyroY_Raw;
    gyroZRaw = MPU6050_GyroZ_Raw;
    for (rawIndex = 0U; rawIndex < MPU6050_DMA_RX_SIZE; rawIndex++)
    {
      rawBytes[rawIndex] = MPU6050_RawBytes[rawIndex];
    }

    angleYCentiDeg = (int32_t)(Balance_AngleY_Deg * 100.0f);
    angleErrCentiDeg = (int32_t)(Balance_AngleY_ErrorDeg * 100.0f);
    gyroYCentiDps = (int32_t)(Balance_GyroY_Dps * 100.0f);

    BT_UART1_SendString("\x4D\x50\x55\x36\x30\x35\x30\xE7\x8A\xB6\xE6\x80\x81\xE4\xBF\xA1\xE6\x81\xAF\x3A\r\n");

    length = snprintf(uartText, sizeof(uartText), "\xE6\x95\xB0\xE6\x8D\xAE\xE5\xB0\xB1\xE7\xBB\xAA\x3A %u\r\n", (unsigned int)MPU6050_GyroDataReady);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE5\x8A\xA0\xE9\x80\x9F\xE5\xBA\xA6\x58\xE5\x8E\x9F\xE5\xA7\x8B\xE5\x80\xBC\x3A %d\r\n", (int)accelXRaw);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE5\x8A\xA0\xE9\x80\x9F\xE5\xBA\xA6\x59\xE5\x8E\x9F\xE5\xA7\x8B\xE5\x80\xBC\x3A %d\r\n", (int)accelYRaw);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE5\x8A\xA0\xE9\x80\x9F\xE5\xBA\xA6\x5A\xE5\x8E\x9F\xE5\xA7\x8B\xE5\x80\xBC\x3A %d\r\n", (int)accelZRaw);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE6\xB8\xA9\xE5\xBA\xA6\xE5\x8E\x9F\xE5\xA7\x8B\xE5\x80\xBC\x3A %d\r\n", (int)tempRaw);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE9\x99\x80\xE8\x9E\xBA\xE4\xBB\xAA\x58\xE5\x8E\x9F\xE5\xA7\x8B\xE5\x80\xBC\x3A %d\r\n", (int)gyroXRaw);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE9\x99\x80\xE8\x9E\xBA\xE4\xBB\xAA\x59\xE5\x8E\x9F\xE5\xA7\x8B\xE5\x80\xBC\x3A %d\r\n", (int)gyroYRaw);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE9\x99\x80\xE8\x9E\xBA\xE4\xBB\xAA\x5A\xE5\x8E\x9F\xE5\xA7\x8B\xE5\x80\xBC\x3A %d\r\n", (int)gyroZRaw);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE5\xBD\x93\xE5\x89\x8D\xE8\xA7\x92\xE5\xBA\xA6\x59\x28\x30\x2E\x30\x31\xE5\xBA\xA6\x29\x3A %ld\r\n", (long)angleYCentiDeg);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE8\xA7\x92\xE5\xBA\xA6\xE8\xAF\xAF\xE5\xB7\xAE\x28\x30\x2E\x30\x31\xE5\xBA\xA6\x29\x3A %ld\r\n", (long)angleErrCentiDeg);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE8\xA7\x92\xE9\x80\x9F\xE5\xBA\xA6\x59\x28\x30\x2E\x30\x31\xE5\xBA\xA6\x2F\xE7\xA7\x92\x29\x3A %ld\r\n", (long)gyroYCentiDps);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE8\xAF\xBB\xE5\x8F\x96\xE6\x88\x90\xE5\x8A\x9F\xE6\xAC\xA1\xE6\x95\xB0\x3A %lu\r\n", (unsigned long)MPU6050_ReadOkCount);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE8\xAF\xBB\xE5\x8F\x96\xE9\x94\x99\xE8\xAF\xAF\xE6\xAC\xA1\xE6\x95\xB0\x3A %lu\r\n", (unsigned long)MPU6050_ReadErrorCount);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\x48\x41\x4C\xE7\x8A\xB6\xE6\x80\x81\x3A %d\r\n", (int)MPU6050_LastStatus);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\x48\x41\x4C\xE9\x94\x99\xE8\xAF\xAF\xE7\xA0\x81\x3A 0x%08lX\r\n", (unsigned long)MPU6050_LastErrorCode);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\x57\x48\x4F\x5F\x41\x4D\x5F\x49\xE5\xAF\x84\xE5\xAD\x98\xE5\x99\xA8\x3A 0x%02X\r\n", (unsigned int)MPU6050_LastWhoAmI);
    if (length > 0) { BT_UART1_SendString(uartText); }

    length = snprintf(uartText, sizeof(uartText), "\xE8\xB0\x83\xE8\xAF\x95\xE9\x98\xB6\xE6\xAE\xB5\x3A %u\r\n", (unsigned int)MPU6050_DebugStage);
    if (length > 0) { BT_UART1_SendString(uartText); }

    for (rawIndex = 0U; rawIndex < MPU6050_DMA_RX_SIZE; rawIndex++)
    {
      length = snprintf(uartText,
                        sizeof(uartText),
                        "\xE5\x8E\x9F\xE5\xA7\x8B\xE5\xAD\x97\xE8\x8A\x82%02u: 0x%02X\r\n",
                        (unsigned int)rawIndex,
                        (unsigned int)rawBytes[rawIndex]);
      if (length > 0) { BT_UART1_SendString(uartText); }
    }

    BT_UART1_SendString("\r\n");

    osDelay(1000);
  }
  /* USER CODE END TASK_1000MS_FUN */
}

/* USER CODE BEGIN Header_TASK_1MS_FUN */
/**
* @brief Function implementing the TASK_1MS thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TASK_1MS_FUN */
void TASK_1MS_FUN(void const * argument)
{
  /* USER CODE BEGIN TASK_1MS_FUN */
  TickType_t lastWakeTime = xTaskGetTickCount();

  /* Infinite loop */
  for(;;)
  {
    MPU6050_Update1ms();
    Balance_ServiceStartRequest();
    Balance_Control1ms();
    vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(MPU6050_TASK_PERIOD_MS));
  }
  /* USER CODE END TASK_1MS_FUN */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static HAL_StatusTypeDef MPU6050_StartReadDma(uint8_t reg, uint8_t *buffer, uint16_t length)
{
  HAL_StatusTypeDef status;

  MPU6050_DmaRxComplete = 0U;
  MPU6050_DmaError = 0U;
  MPU6050_DmaElapsedMs = 0U;

  status = HAL_I2C_Mem_Read_DMA(&hi2c1,
                                MPU6050_I2C_ADDR,
                                reg,
                                I2C_MEMADD_SIZE_8BIT,
                                buffer,
                                length);

  MPU6050_LastStatus = status;
  MPU6050_LastErrorCode = hi2c1.ErrorCode;

  return status;
}

static HAL_StatusTypeDef MPU6050_StartWriteDma(uint8_t reg, uint8_t value)
{
  HAL_StatusTypeDef status;

  MPU6050_DmaTxValue = value;
  MPU6050_DmaTxComplete = 0U;
  MPU6050_DmaError = 0U;
  MPU6050_DmaElapsedMs = 0U;

  status = HAL_I2C_Mem_Write_DMA(&hi2c1,
                                 MPU6050_I2C_ADDR,
                                 reg,
                                 I2C_MEMADD_SIZE_8BIT,
                                 &MPU6050_DmaTxValue,
                                 1U);

  MPU6050_LastStatus = status;
  MPU6050_LastErrorCode = hi2c1.ErrorCode;

  return status;
}

static uint8_t MPU6050_DmaTimedOut(void)
{
  if (MPU6050_DmaElapsedMs < MPU6050_DMA_TIMEOUT_MS)
  {
    MPU6050_DmaElapsedMs++;
    return 0U;
  }

  MPU6050_LastStatus = HAL_TIMEOUT;
  MPU6050_LastErrorCode = hi2c1.ErrorCode;
  (void)HAL_I2C_Master_Abort_IT(&hi2c1, MPU6050_I2C_ADDR);

  return 1U;
}

static void MPU6050_HandleInitError(void)
{
  MPU6050_GyroDataReady = 0U;
  MPU6050_InitDone = 0U;
  MPU6050_ReadErrorCount++;
  MPU6050_RetryDelayMs = MPU6050_RETRY_DELAY_MS;
  MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_START;
  MPU6050_LastErrorCode = hi2c1.ErrorCode;
}

static void MPU6050_HandleReadError(void)
{
  MPU6050_GyroDataReady = 0U;
  MPU6050_ReadErrorCount++;
  MPU6050_LastErrorCode = hi2c1.ErrorCode;

  if (MPU6050_ReadFailCount < MPU6050_MAX_READ_FAIL_COUNT)
  {
    MPU6050_ReadFailCount++;
  }

  if (MPU6050_ReadFailCount >= MPU6050_MAX_READ_FAIL_COUNT)
  {
    MPU6050_InitDone = 0U;
    MPU6050_RetryDelayMs = MPU6050_RETRY_DELAY_MS;
    MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_START;
  }
  else
  {
    MPU6050_DmaState = MPU6050_DMA_STATE_READY;
  }
}

static void MPU6050_ProcessDmaSample(void)
{
  uint8_t index;

  for (index = 0U; index < MPU6050_DMA_RX_SIZE; index++)
  {
    MPU6050_RawBytes[index] = MPU6050_DmaRxBuffer[index];
  }

  MPU6050_AccelX_Raw = (int16_t)(((uint16_t)MPU6050_DmaRxBuffer[0] << 8) | MPU6050_DmaRxBuffer[1]);
  MPU6050_AccelY_Raw = (int16_t)(((uint16_t)MPU6050_DmaRxBuffer[2] << 8) | MPU6050_DmaRxBuffer[3]);
  MPU6050_AccelZ_Raw = (int16_t)(((uint16_t)MPU6050_DmaRxBuffer[4] << 8) | MPU6050_DmaRxBuffer[5]);
  MPU6050_Temp_Raw = (int16_t)(((uint16_t)MPU6050_DmaRxBuffer[6] << 8) | MPU6050_DmaRxBuffer[7]);
  MPU6050_GyroX_Raw = (int16_t)(((uint16_t)MPU6050_DmaRxBuffer[8] << 8) | MPU6050_DmaRxBuffer[9]);
  MPU6050_GyroY_Raw = (int16_t)(((uint16_t)MPU6050_DmaRxBuffer[10] << 8) | MPU6050_DmaRxBuffer[11]);
  MPU6050_GyroZ_Raw = (int16_t)(((uint16_t)MPU6050_DmaRxBuffer[12] << 8) | MPU6050_DmaRxBuffer[13]);
  MPU6050_GyroDataReady = 1U;
  MPU6050_ReadFailCount = 0U;
  MPU6050_DebugStage = 100U;
  MPU6050_ReadOkCount++;
}

static void MPU6050_Update1ms(void)
{
  HAL_StatusTypeDef status;

  if (MPU6050_InitDelayMs > 0U)
  {
    MPU6050_InitDelayMs--;
    MPU6050_DebugStage = 1U;
    return;
  }

  if (MPU6050_RetryDelayMs > 0U)
  {
    MPU6050_RetryDelayMs--;
    return;
  }

  switch (MPU6050_DmaState)
  {
    case MPU6050_DMA_STATE_WHO_AM_I_START:
      MPU6050_ActiveI2CAddr = MPU6050_I2C_ADDR;
      MPU6050_GyroDataReady = 0U;
      MPU6050_InitDone = 0U;
      MPU6050_DebugStage = 2U;
      status = MPU6050_StartReadDma(MPU6050_REG_WHO_AM_I,
                                    MPU6050_DmaWhoAmIBuffer,
                                    (uint16_t)sizeof(MPU6050_DmaWhoAmIBuffer));
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_WAIT;
      }
      else
      {
        MPU6050_HandleInitError();
      }
      break;

    case MPU6050_DMA_STATE_WHO_AM_I_WAIT:
      if (0U != MPU6050_DmaError)
      {
        MPU6050_HandleInitError();
      }
      else if (0U != MPU6050_DmaRxComplete)
      {
        MPU6050_DmaRxComplete = 0U;
        MPU6050_LastWhoAmI = MPU6050_DmaWhoAmIBuffer[0];
        if (MPU6050_WHO_AM_I_VALUE == MPU6050_LastWhoAmI)
        {
          MPU6050_DmaState = MPU6050_DMA_STATE_PWR_START;
        }
        else
        {
          MPU6050_DebugStage = 3U;
          MPU6050_LastStatus = HAL_ERROR;
          MPU6050_HandleInitError();
        }
      }
      else if (0U != MPU6050_DmaTimedOut())
      {
        MPU6050_HandleInitError();
      }
      else
      {
        /* Wait for DMA completion. */
      }
      break;

    case MPU6050_DMA_STATE_PWR_START:
      MPU6050_DebugStage = 4U;
      status = MPU6050_StartWriteDma(MPU6050_REG_PWR_MGMT_1, 0x00U);
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_PWR_WAIT;
      }
      else
      {
        MPU6050_HandleInitError();
      }
      break;

    case MPU6050_DMA_STATE_PWR_WAIT:
      if (0U != MPU6050_DmaError)
      {
        MPU6050_HandleInitError();
      }
      else if (0U != MPU6050_DmaTxComplete)
      {
        MPU6050_DmaTxComplete = 0U;
        MPU6050_PostWriteDelayMs = 2U;
        MPU6050_DmaState = MPU6050_DMA_STATE_WAKE_DELAY;
      }
      else if (0U != MPU6050_DmaTimedOut())
      {
        MPU6050_HandleInitError();
      }
      else
      {
        /* Wait for DMA completion. */
      }
      break;

    case MPU6050_DMA_STATE_WAKE_DELAY:
      if (MPU6050_PostWriteDelayMs > 0U)
      {
        MPU6050_PostWriteDelayMs--;
      }
      else
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_SMPLRT_START;
      }
      break;

    case MPU6050_DMA_STATE_SMPLRT_START:
      MPU6050_DebugStage = 5U;
      status = MPU6050_StartWriteDma(MPU6050_REG_SMPLRT_DIV, 0x00U);
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_SMPLRT_WAIT;
      }
      else
      {
        MPU6050_HandleInitError();
      }
      break;

    case MPU6050_DMA_STATE_SMPLRT_WAIT:
      if (0U != MPU6050_DmaError)
      {
        MPU6050_HandleInitError();
      }
      else if (0U != MPU6050_DmaTxComplete)
      {
        MPU6050_DmaTxComplete = 0U;
        MPU6050_DmaState = MPU6050_DMA_STATE_CONFIG_START;
      }
      else if (0U != MPU6050_DmaTimedOut())
      {
        MPU6050_HandleInitError();
      }
      else
      {
        /* Wait for DMA completion. */
      }
      break;

    case MPU6050_DMA_STATE_CONFIG_START:
      MPU6050_DebugStage = 6U;
      status = MPU6050_StartWriteDma(MPU6050_REG_CONFIG, 0x03U);
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_CONFIG_WAIT;
      }
      else
      {
        MPU6050_HandleInitError();
      }
      break;

    case MPU6050_DMA_STATE_CONFIG_WAIT:
      if (0U != MPU6050_DmaError)
      {
        MPU6050_HandleInitError();
      }
      else if (0U != MPU6050_DmaTxComplete)
      {
        MPU6050_DmaTxComplete = 0U;
        MPU6050_DmaState = MPU6050_DMA_STATE_ACCEL_START;
      }
      else if (0U != MPU6050_DmaTimedOut())
      {
        MPU6050_HandleInitError();
      }
      else
      {
        /* Wait for DMA completion. */
      }
      break;

    case MPU6050_DMA_STATE_ACCEL_START:
      MPU6050_DebugStage = 7U;
      status = MPU6050_StartWriteDma(MPU6050_REG_ACCEL_CONFIG, 0x00U);
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_ACCEL_WAIT;
      }
      else
      {
        MPU6050_HandleInitError();
      }
      break;

    case MPU6050_DMA_STATE_ACCEL_WAIT:
      if (0U != MPU6050_DmaError)
      {
        MPU6050_HandleInitError();
      }
      else if (0U != MPU6050_DmaTxComplete)
      {
        MPU6050_DmaTxComplete = 0U;
        MPU6050_DmaState = MPU6050_DMA_STATE_GYRO_START;
      }
      else if (0U != MPU6050_DmaTimedOut())
      {
        MPU6050_HandleInitError();
      }
      else
      {
        /* Wait for DMA completion. */
      }
      break;

    case MPU6050_DMA_STATE_GYRO_START:
      MPU6050_DebugStage = 8U;
      status = MPU6050_StartWriteDma(MPU6050_REG_GYRO_CONFIG, 0x00U);
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_GYRO_WAIT;
      }
      else
      {
        MPU6050_HandleInitError();
      }
      break;

    case MPU6050_DMA_STATE_GYRO_WAIT:
      if (0U != MPU6050_DmaError)
      {
        MPU6050_HandleInitError();
      }
      else if (0U != MPU6050_DmaTxComplete)
      {
        MPU6050_DmaTxComplete = 0U;
        MPU6050_InitDone = 1U;
        MPU6050_ReadFailCount = 0U;
        MPU6050_DebugStage = 9U;
        MPU6050_DmaState = MPU6050_DMA_STATE_READY;
      }
      else if (0U != MPU6050_DmaTimedOut())
      {
        MPU6050_HandleInitError();
      }
      else
      {
        /* Wait for DMA completion. */
      }
      break;

    case MPU6050_DMA_STATE_READY:
      if (0U == MPU6050_InitDone)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_START;
        break;
      }
      MPU6050_DebugStage = 10U;
      status = MPU6050_StartReadDma(MPU6050_REG_ACCEL_XOUT_H,
                                    MPU6050_DmaRxBuffer,
                                    (uint16_t)sizeof(MPU6050_DmaRxBuffer));
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_READ_WAIT;
      }
      else
      {
        MPU6050_HandleReadError();
      }
      break;

    case MPU6050_DMA_STATE_READ_WAIT:
      if (0U != MPU6050_DmaError)
      {
        MPU6050_HandleReadError();
      }
      else if (0U != MPU6050_DmaRxComplete)
      {
        MPU6050_DmaRxComplete = 0U;
        MPU6050_ProcessDmaSample();
        MPU6050_DmaState = MPU6050_DMA_STATE_READY;
      }
      else if (0U != MPU6050_DmaTimedOut())
      {
        MPU6050_HandleReadError();
      }
      else
      {
        /* Wait for DMA completion. */
      }
      break;

    default:
      MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_START;
      MPU6050_InitDone = 0U;
      break;
  }
}

static float_t Balance_ApplyTorqueLimitA(float_t torqueA)
{
  float_t minTorque = Balance_MinTorqueA;
  float_t maxTorque = Balance_MaxTorqueA;

  if (minTorque < 0.0f)
  {
    minTorque = -minTorque;
  }

  if (maxTorque < 0.0f)
  {
    maxTorque = -maxTorque;
  }

  if (torqueA > 0.0f)
  {
    if (torqueA < minTorque)
    {
      torqueA = minTorque;
    }
    else if (torqueA > maxTorque)
    {
      torqueA = maxTorque;
    }
    else
    {
      /* Keep torqueA unchanged. */
    }
  }
  else if (torqueA < 0.0f)
  {
    if (torqueA > -minTorque)
    {
      torqueA = -minTorque;
    }
    else if (torqueA < -maxTorque)
    {
      torqueA = -maxTorque;
    }
    else
    {
      /* Keep torqueA unchanged. */
    }
  }
  else
  {
    /* Keep zero torque unchanged. */
  }

  return torqueA;
}

static float_t Balance_ApplyTorqueSlewA(float_t torqueA)
{
  float_t maxStep = Balance_TorqueSlewA_PerMs;
  float_t deltaTorque;

  if (maxStep < 0.0f)
  {
    maxStep = -maxStep;
  }

  if (maxStep <= 0.0f)
  {
    Balance_LastOutputTorqueA = torqueA;
    return torqueA;
  }

  deltaTorque = torqueA - Balance_LastOutputTorqueA;
  if (deltaTorque > maxStep)
  {
    deltaTorque = maxStep;
  }
  else if (deltaTorque < -maxStep)
  {
    deltaTorque = -maxStep;
  }
  else
  {
    /* Use the requested delta directly. */
  }

  Balance_LastOutputTorqueA += deltaTorque;
  return Balance_LastOutputTorqueA;
}

static void Balance_ResetTorqueOutput(void)
{
  Balance_LastOutputTorqueA = 0.0f;
  Balance_OutputTorqueA = 0.0f;
  Balance_CommandTorqueA(0.0f);
}

static void Balance_CommandTorqueA(float_t forwardTorqueA)
{
  qd_f_t motor1CurrentRef;
  qd_f_t motor2CurrentRef;

  forwardTorqueA = Balance_ApplyTorqueLimitA(forwardTorqueA);

  motor1CurrentRef.q = forwardTorqueA * Balance_Motor1_TorqueDirection;
  motor1CurrentRef.d = 0.0f;
  motor2CurrentRef.q = forwardTorqueA * Balance_Motor2_TorqueDirection;
  motor2CurrentRef.d = 0.0f;

  if ((RUN == MC_GetSTMStateMotor1()) && (RUN == MC_GetSTMStateMotor2()))
  {
    MC_SetCurrentReferenceMotor1_F(motor1CurrentRef);
    MC_SetCurrentReferenceMotor2_F(motor2CurrentRef);
  }
}

static void Balance_Control1ms(void)
{
  int16_t gyroYRaw;
  int16_t gyroYError;
  float_t accelAngleXDeg;
  float_t accelAngleYDeg;
  float_t accelAngleZDeg;
  float_t accelXYMagnitude;
  float_t gyroYDps;
  float_t angleYDeg;
  float_t angleErrorDeg;
  float_t outputTorqueA;

  if (0U == MPU6050_GyroDataReady)
  {
    if (0U != Balance_ControlEnabled)
    {
      Balance_ResetTorqueOutput();
    }
    return;
  }

  gyroYRaw = MPU6050_GyroY_Raw;
  accelAngleXDeg = atan2f((float_t)MPU6050_AccelX_Raw,
                          (float_t)MPU6050_AccelZ_Raw) * MPU6050_RAD_TO_DEG;
  accelAngleYDeg = atan2f((float_t)MPU6050_AccelY_Raw,
                          (float_t)MPU6050_AccelZ_Raw) * MPU6050_RAD_TO_DEG;
  accelXYMagnitude = sqrtf(((float_t)MPU6050_AccelX_Raw * (float_t)MPU6050_AccelX_Raw) +
                           ((float_t)MPU6050_AccelY_Raw * (float_t)MPU6050_AccelY_Raw));
  accelAngleZDeg = atan2f(accelXYMagnitude,
                          (float_t)MPU6050_AccelZ_Raw) * MPU6050_RAD_TO_DEG;

  Balance_AccelAngleX_Deg = accelAngleXDeg;
  Balance_AccelAngleY_Deg = accelAngleYDeg;
  Balance_AccelAngleZ_Deg = accelAngleZDeg;

  gyroYError = (int16_t)(gyroYRaw - Balance_GyroY_OffsetRaw);
  Balance_GyroY_ErrorRaw = gyroYError;
  gyroYDps = ((float_t)gyroYError) / MPU6050_GYRO_LSB_PER_DPS;
  Balance_GyroY_Dps = gyroYDps;

  if (0U == Balance_FilterInitialized)
  {
    angleYDeg = accelAngleYDeg;
    Balance_FilterInitialized = 1U;
  }
  else
  {
    angleYDeg = (BALANCE_FILTER_ALPHA * (Balance_AngleY_Deg + (gyroYDps * BALANCE_TASK_PERIOD_SEC))) +
                ((1.0f - BALANCE_FILTER_ALPHA) * accelAngleYDeg);
  }

  Balance_AngleY_Deg = angleYDeg;
  angleErrorDeg = angleYDeg - Balance_AngleY_ZeroDeg;
  Balance_AngleY_ErrorDeg = angleErrorDeg;

  if (0U == Balance_ControlEnabled)
  {
    return;
  }

  if ((angleErrorDeg > Balance_FallAngleDeg) ||
      (angleErrorDeg < -Balance_FallAngleDeg))
  {
    Balance_ResetTorqueOutput();
    return;
  }

  if ((angleErrorDeg < Balance_AngleDeadbandDeg) &&
      (angleErrorDeg > -Balance_AngleDeadbandDeg))
  {
    angleErrorDeg = 0.0f;
  }

  outputTorqueA = ((angleErrorDeg * Balance_AngleKpTorqueAPerDeg) +
                   (gyroYDps * Balance_GyroKdTorqueAPerDps)) *
                  ((float_t)Balance_GyroY_Direction);
  outputTorqueA = Balance_ApplyTorqueSlewA(outputTorqueA);
  Balance_OutputTorqueA = outputTorqueA;
  Balance_CommandTorqueA(outputTorqueA);
}

static void Balance_ServiceStartRequest(void)
{
  MCI_State_t motor1State;
  MCI_State_t motor2State;

  if (0U == Balance_StartRequested)
  {
    return;
  }

  motor1State = MC_GetSTMStateMotor1();
  motor2State = MC_GetSTMStateMotor2();

  if (FAULT_OVER == motor1State)
  {
    (void)MC_AcknowledgeFaultMotor1();
  }

  if (FAULT_OVER == motor2State)
  {
    (void)MC_AcknowledgeFaultMotor2();
  }

  motor1State = MC_GetSTMStateMotor1();
  motor2State = MC_GetSTMStateMotor2();

  if (IDLE == motor1State)
  {
    qd_f_t zeroCurrentRef = {0.0f, 0.0f};

    MC_SetCurrentReferenceMotor1_F(zeroCurrentRef);
    (void)MC_StartMotor1();
  }

  if (IDLE == motor2State)
  {
    qd_f_t zeroCurrentRef = {0.0f, 0.0f};

    MC_SetCurrentReferenceMotor2_F(zeroCurrentRef);
    (void)MC_StartMotor2();
  }

  motor1State = MC_GetSTMStateMotor1();
  motor2State = MC_GetSTMStateMotor2();

  if ((RUN == motor1State) && (RUN == motor2State))
  {
    Balance_StartRequested = 0U;
    Balance_ControlEnabled = 1U;
    Balance_ResetTorqueOutput();
  }
}

static void Balance_StartControl(void)
{
  Balance_ControlEnabled = 0U;
  Balance_StartRequested = 1U;
  Balance_ServiceStartRequest();
}

static void Balance_StopControl(void)
{
  Balance_ControlEnabled = 0U;
  Balance_StartRequested = 0U;
  Balance_ResetTorqueOutput();

  (void)MC_StopMotor1();
  (void)MC_StopMotor2();
}

static void KEY1_Task10ms(void)
{
  static uint8_t lastRawPressed = 0U;
  static uint8_t stablePressed = 0U;
  static uint8_t debounceCount = 0U;

  uint8_t rawPressed;

  rawPressed = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == KEY1_PRESSED_LEVEL) ? 1U : 0U;

  if (rawPressed == lastRawPressed)
  {
    if (debounceCount < KEY1_DEBOUNCE_COUNT)
    {
      debounceCount++;
    }
  }
  else
  {
    debounceCount = 0U;
    lastRawPressed = rawPressed;
  }

  if ((debounceCount >= KEY1_DEBOUNCE_COUNT) && (stablePressed != rawPressed))
  {
    stablePressed = rawPressed;

    if (0U != stablePressed)
    {
      if ((0U == Balance_ControlEnabled) && (0U == Balance_StartRequested))
      {
        Balance_StartControl();
      }
      else
      {
        Balance_StopControl();
      }

    }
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

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance != I2C1)
  {
    return;
  }

  MPU6050_LastStatus = HAL_OK;
  MPU6050_LastErrorCode = hi2c->ErrorCode;
  MPU6050_DmaRxComplete = 1U;
}

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance != I2C1)
  {
    return;
  }

  MPU6050_LastStatus = HAL_OK;
  MPU6050_LastErrorCode = hi2c->ErrorCode;
  MPU6050_DmaTxComplete = 1U;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance != I2C1)
  {
    return;
  }

  MPU6050_LastStatus = HAL_ERROR;
  MPU6050_LastErrorCode = hi2c->ErrorCode;
  MPU6050_DmaError = 1U;
}

/* USER CODE END Application */
