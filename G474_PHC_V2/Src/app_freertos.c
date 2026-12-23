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
#include "mc_api.h"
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
  MPU6050_DMA_STATE_INT_ENABLE_START,
  MPU6050_DMA_STATE_INT_ENABLE_WAIT,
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
#define MPU6050_REG_INT_ENABLE         0x38U
#define MPU6050_REG_PWR_MGMT_1        0x6BU
#define MPU6050_REG_WHO_AM_I          0x75U
#define MPU6050_WHO_AM_I_VALUE        0x68U
#define MPU6050_INT_DATA_RDY_ENABLE    0x01U
#define MPU6050_TASK_PERIOD_MS        1U
#define TASK_5MS_PERIOD_MS            5U
#define MPU6050_RETRY_DELAY_MS        100U
#define MPU6050_MAX_READ_FAIL_COUNT   10U
#define MPU6050_DMA_RX_SIZE           14U
#define MPU6050_DMA_TIMEOUT_MS        10U
#define MPU6050_GYRO_LSB_PER_DPS      65.5f 
#define MPU6050_RAD_TO_DEG            57.2957795f
#define MPU6050_GYRO_CALIBRATION_SAMPLES  500U
#define MPU6050_SAMPLE_PERIOD_S        0.001f
#define MPU6050_COMPLEMENTARY_ALPHA    0.99f

#define BALANCE_KP_A_PER_DEG            0.3f
#define BALANCE_KD_A_PER_DPS            0.02f
#define BALANCE_MAX_CURRENT_A           1.0f
#define BALANCE_MIN_CURRENT_A           0.0f
#define BALANCE_ANGLE_ZERO_DEG          0.0f
#define BALANCE_FALL_ANGLE_DEG          45.0f
#define BALANCE_KEY_DEBOUNCE_MS         30U
#define BALANCE_MOTOR1_DIRECTION        -1.0f
#define BALANCE_MOTOR2_DIRECTION        1.0f
#define BALANCE_COMMAND_TILT_DEG         3.0f
#define BALANCE_SPEED_TARGET_RPM          100.0f
#define BALANCE_SPEED_PI_KP_DEG_PER_RPM   0.004f
#define BALANCE_SPEED_PI_KI_DEG_PER_RPM_S 0.008f
#define BALANCE_SPEED_PI_PERIOD_S         0.010f
#define BALANCE_SPEED_PI_MAX_TILT_DEG     6.0f
#define BALANCE_TURN_CURRENT_A             0.1f
#define BALANCE_TURN_DURATION_10MS         50U

#define BT_UART1_DMA_RX_SIZE          64U
#define BT_UART1_RX_STRING_SIZE       64U
#define BT_UART1_TX_TIMEOUT_MS        20U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
volatile int16_t MPU6050_GyroX_Raw = 0;                         /* X 轴陀螺仪原始值 */
volatile int16_t MPU6050_GyroY_Raw = 0;                         /* Y 轴陀螺仪原始值 */
volatile int16_t MPU6050_GyroZ_Raw = 0;                         /* Z 轴陀螺仪原始值 */
volatile int16_t MPU6050_AccelX_Raw = 0;                        /* X 轴加速度计原始值 */
volatile int16_t MPU6050_AccelY_Raw = 0;                        /* Y 轴加速度计原始值 */
volatile int16_t MPU6050_AccelZ_Raw = 0;                        /* Z 轴加速度计原始值 */
volatile int16_t MPU6050_Temp_Raw = 0;                          /* 温度传感器原始值 */
volatile float MPU6050_AngleX_Deg = 0.0f;                       /* X 轴互补滤波倾角，单位：度 */
volatile float MPU6050_AngleY_Deg = 0.0f;                       /* Y 轴互补滤波倾角，单位：度 */
volatile float MPU6050_GyroX_Dps = 0.0f;                        /* X 轴零偏校正后的角速度，单位：度每秒 */
volatile float MPU6050_GyroY_Dps = 0.0f;                        /* Y 轴零偏校正后的角速度，单位：度每秒 */
volatile int16_t MPU6050_GyroX_Bias_Raw = 0;                    /* X 轴陀螺仪零偏原始值 */
volatile int16_t MPU6050_GyroY_Bias_Raw = 0;                    /* Y 轴陀螺仪零偏原始值 */
volatile int16_t MPU6050_GyroZ_Bias_Raw = 0;                    /* Z 轴陀螺仪零偏原始值 */
volatile uint16_t MPU6050_GyroCalibrationSampleCount = 0U;     /* 零偏校准已累计样本数 */
volatile uint8_t MPU6050_GyroCalibrationDone = 0U;              /* 陀螺仪零偏校准完成标志 */
volatile uint8_t MPU6050_RawBytes[MPU6050_DMA_RX_SIZE];         /* 最近一次 MPU6050 DMA 原始数据 */
volatile uint8_t MPU6050_GyroDataReady = 0;                     /* 有效姿态数据就绪标志 */
volatile uint32_t MPU6050_SampleSequence = 0U;                  /* 成功处理的样本序号 */
volatile HAL_StatusTypeDef MPU6050_LastStatus = HAL_ERROR;      /* 最近一次 MPU6050 HAL 操作状态 */
volatile uint8_t MPU6050_LastWhoAmI = 0U;                       /* 最近读取的 WHO_AM_I 寄存器值 */
volatile uint32_t MPU6050_ReadOkCount = 0U;                     /* MPU6050 成功读取次数 */
volatile uint32_t MPU6050_ReadErrorCount = 0U;                  /* MPU6050 读取或初始化错误次数 */
volatile uint8_t MPU6050_ActiveI2CAddr = MPU6050_I2C_ADDR;      /* 当前使用的 MPU6050 I2C 地址 */
volatile uint8_t MPU6050_DebugStage = 0U;                       /* MPU6050 状态机调试阶段 */
volatile uint32_t MPU6050_LastErrorCode = 0U;                   /* 最近一次 I2C HAL 错误码 */
volatile uint8_t BalanceControlEnabled = 0U;                    /* KEY1 控制的直立环使能标志 */
volatile float BalanceTargetCurrentA = 0.0f;                    /* 直立环输出的目标 Iq，单位：安培 */
volatile float BalanceTargetAngleDeg = 0.0f;                    /* 速度命令输出的目标倾角，单位：度 */
volatile float BalanceTargetSpeedRpm = 0.0f;                    /* 蓝牙命令设定的目标车速，单位：rpm */
volatile float BalanceTurnCurrentA = 0.0f;                      /* 开环转向叠加 Iq，单位：安培 */

char BT_UART1_RxString[BT_UART1_RX_STRING_SIZE];                /* 蓝牙串口接收完成的一行文本 */
volatile uint8_t BT_UART1_RxStringReady = 0;                    /* 蓝牙串口文本接收完成标志 */
volatile uint16_t BT_UART1_RxStringLength = 0;                  /* 蓝牙串口接收文本长度 */
volatile uint32_t BT_UART1_RxOverflowCount = 0;                 /* 蓝牙串口接收缓冲区溢出次数 */
volatile HAL_StatusTypeDef BT_UART1_LastRxStatus = HAL_ERROR;   /* 最近一次蓝牙串口接收状态 */
volatile HAL_StatusTypeDef BT_UART1_LastTxStatus = HAL_OK;      /* 最近一次蓝牙串口发送状态 */

static volatile uint8_t MPU6050_InitDone = 0U;                  /* MPU6050 初始化完成标志 */
static uint8_t MPU6050_InitDelayMs = 100U;                      /* 上电后初始化延迟计数，单位：毫秒 */
static uint8_t MPU6050_RetryDelayMs = 0U;                       /* I2C 失败后的重试延迟计数，单位：毫秒 */
static uint8_t MPU6050_ReadFailCount = 0U;                      /* 连续读取失败次数 */
static volatile MPU6050_DmaState_t MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_START; /* MPU6050 DMA 状态机当前状态 */
static uint8_t MPU6050_DmaRxBuffer[MPU6050_DMA_RX_SIZE];        /* MPU6050 DMA 读取缓冲区 */
static uint8_t MPU6050_DmaWhoAmIBuffer[1];                      /* WHO_AM_I DMA 读取缓冲区 */
static uint8_t MPU6050_DmaTxValue = 0U;                         /* MPU6050 DMA 写入的单字节数据 */
static uint8_t MPU6050_PostWriteDelayMs = 0U;                   /* 寄存器写入后的等待计数，单位：毫秒 */
static uint8_t MPU6050_DmaElapsedMs = 0U;                       /* 当前 DMA 操作已等待时间，单位：毫秒 */
static int32_t MPU6050_GyroX_BiasSum = 0;                       /* X 轴零偏校准原始值累计和 */
static int32_t MPU6050_GyroY_BiasSum = 0;                       /* Y 轴零偏校准原始值累计和 */
static int32_t MPU6050_GyroZ_BiasSum = 0;                       /* Z 轴零偏校准原始值累计和 */
static float MPU6050_FilteredAngleX_Deg = 0.0f;                 /* X 轴互补滤波内部状态，单位：度 */
static float MPU6050_FilteredAngleY_Deg = 0.0f;                 /* Y 轴互补滤波内部状态，单位：度 */
static volatile uint8_t MPU6050_DmaRxComplete = 0U;             /* MPU6050 DMA 读取完成标志 */
static volatile uint8_t MPU6050_DmaTxComplete = 0U;             /* MPU6050 DMA 写入完成标志 */
static volatile uint8_t MPU6050_DmaError = 0U;                  /* MPU6050 I2C DMA 错误标志 */
static volatile uint8_t MPU6050_DataReadyPending = 0U;          /* MPU6050 数据就绪中断待处理标志 */
static uint8_t BalanceKeyPressed = 0U;                          /* KEY1 按下状态锁存 */
static uint8_t BalanceKeyDebounceMs = 0U;                       /* KEY1 按键消抖计数，单位：毫秒 */
static uint8_t BalanceMotorStartRequested = 0U;                 /* 两台电机的直立控制启动请求标志 */
static float BalanceSpeedPiIntegralDeg = 0.0f;                  /* 速度 PI 的积分输出，单位：度 */
static uint16_t BalanceTurnRemaining10Ms = 0U;                  /* 转向剩余时间，单位：10 毫秒 */
static uint8_t BT_UART1_DmaRxBuffer[BT_UART1_DMA_RX_SIZE];      /* 蓝牙串口 DMA 接收缓冲区 */
static char BT_UART1_RxBuildBuffer[BT_UART1_RX_STRING_SIZE];    /* 蓝牙串口当前正在拼接的文本 */
static uint16_t BT_UART1_RxBuildLength = 0;                     /* 当前正在拼接的文本长度 */
static uint8_t BT_UART1_RxStarted = 0;                          /* 蓝牙串口 DMA 接收已启动标志 */

/* USER CODE END Variables */
osThreadId mediumFrequencyHandle;                               /* 中频任务线程句柄 */
osThreadId safetyHandle;                                        /* 安全任务线程句柄 */
osThreadId TASK_5MSHandle;                                      /* 5 毫秒周期任务线程句柄 */
osThreadId TASK_10MSHandle;                                     /* 10 毫秒周期任务线程句柄 */
osThreadId TASK_20MSHandle;                                     /* 20 毫秒周期任务线程句柄 */
osThreadId TASK_50MSHandle;                                     /* 50 毫秒周期任务线程句柄 */
osThreadId TASK_100MSHandle;                                    /* 100 毫秒周期任务线程句柄 */
osThreadId TASK_1000MSHandle;                                   /* 1000 毫秒周期任务线程句柄 */
osThreadId TASK_1MSHandle;                                      /* MPU6050 1 毫秒任务线程句柄 */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static HAL_StatusTypeDef MPU6050_StartReadDma(uint8_t reg, uint8_t *buffer, uint16_t length);
static HAL_StatusTypeDef MPU6050_StartWriteDma(uint8_t reg, uint8_t value);
static uint8_t MPU6050_DmaTimedOut(void);
static void MPU6050_HandleInitError(void);
static void MPU6050_HandleReadError(void);
static void MPU6050_ResetGyroCalibration(void);
static void MPU6050_ProcessDmaSample(void);
static void MPU6050_Update1ms(void);
static void MPU6050_NotifyTaskFromISR(void);
static void BalanceControl_ApplyCurrent(float currentA);
static void BalanceControl_Update1ms(void);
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
  osThreadDef(TASK_1MS, TASK_1MS_FUN, osPriorityAboveNormal, 0, 256);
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
  char command[BT_UART1_RX_STRING_SIZE];
  float motor1SpeedRpm;
  float motor2SpeedRpm;
  float measuredSpeedRpm;
  float speedErrorRpm;
  float targetAngleDeg;

  /* Infinite loop */
  for(;;)
  {
    if (BalanceTurnRemaining10Ms > 0U)
    {
      BalanceTurnRemaining10Ms--;
      if (0U == BalanceTurnRemaining10Ms)
      {
        BalanceTargetSpeedRpm = 0.0f;
        BalanceTargetAngleDeg = 0.0f;
        BalanceSpeedPiIntegralDeg = 0.0f;
        BalanceTurnCurrentA = 0.0f;
      }
    }

    if (0U != BT_UART1_RxStringReady)
    {
      taskENTER_CRITICAL();
      (void)memcpy(command, BT_UART1_RxString, sizeof(command));
      BT_UART1_RxStringReady = 0U;
      taskEXIT_CRITICAL();

      if (0 == strcmp(command, "forward"))
      {
        BalanceTargetSpeedRpm = BALANCE_SPEED_TARGET_RPM;
      }
      else if (0 == strcmp(command, "backward"))
      {
        BalanceTargetSpeedRpm = -BALANCE_SPEED_TARGET_RPM;
      }
      else if (0 == strcmp(command, "stop"))
      {
        BalanceTargetSpeedRpm = 0.0f;
        BalanceTargetAngleDeg = 0.0f;
        BalanceSpeedPiIntegralDeg = 0.0f;
        BalanceTurnCurrentA = 0.0f;
        BalanceTurnRemaining10Ms = 0U;
      }
      else if (0 == strcmp(command, "left"))
      {
        BalanceTurnCurrentA = BALANCE_TURN_CURRENT_A;
        BalanceTurnRemaining10Ms = BALANCE_TURN_DURATION_10MS;
      }
      else if (0 == strcmp(command, "right"))
      {
        BalanceTurnCurrentA = -BALANCE_TURN_CURRENT_A;
        BalanceTurnRemaining10Ms = BALANCE_TURN_DURATION_10MS;
      }
    }

    motor1SpeedRpm = MC_GetAverageMecSpeedMotor1_F();
    motor2SpeedRpm = MC_GetAverageMecSpeedMotor2_F();
    measuredSpeedRpm = (motor1SpeedRpm - motor2SpeedRpm) * 0.5f;
    speedErrorRpm = BalanceTargetSpeedRpm - measuredSpeedRpm;

    BalanceSpeedPiIntegralDeg += BALANCE_SPEED_PI_KI_DEG_PER_RPM_S *
                                 speedErrorRpm *
                                 BALANCE_SPEED_PI_PERIOD_S;
    if (BalanceSpeedPiIntegralDeg > BALANCE_SPEED_PI_MAX_TILT_DEG)
    {
      BalanceSpeedPiIntegralDeg = BALANCE_SPEED_PI_MAX_TILT_DEG;
    }
    else if (BalanceSpeedPiIntegralDeg < -BALANCE_SPEED_PI_MAX_TILT_DEG)
    {
      BalanceSpeedPiIntegralDeg = -BALANCE_SPEED_PI_MAX_TILT_DEG;
    }

    targetAngleDeg = -((BALANCE_SPEED_PI_KP_DEG_PER_RPM * speedErrorRpm) +
                       BalanceSpeedPiIntegralDeg);
    if (targetAngleDeg > BALANCE_SPEED_PI_MAX_TILT_DEG)
    {
      targetAngleDeg = BALANCE_SPEED_PI_MAX_TILT_DEG;
    }
    else if (targetAngleDeg < -BALANCE_SPEED_PI_MAX_TILT_DEG)
    {
      targetAngleDeg = -BALANCE_SPEED_PI_MAX_TILT_DEG;
    }
    BalanceTargetAngleDeg = targetAngleDeg;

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
  /* Infinite loop */
  for(;;)
  {
    (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MPU6050_TASK_PERIOD_MS));
    MPU6050_Update1ms();
    BalanceControl_Update1ms();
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
  MPU6050_ResetGyroCalibration();
  MPU6050_DataReadyPending = 0U;
  MPU6050_InitDone = 0U;
  MPU6050_ReadErrorCount++;
  MPU6050_RetryDelayMs = MPU6050_RETRY_DELAY_MS;
  MPU6050_DmaState = MPU6050_DMA_STATE_WHO_AM_I_START;
  MPU6050_LastErrorCode = hi2c1.ErrorCode;
}

static void MPU6050_HandleReadError(void)
{
  MPU6050_GyroDataReady = 0U;
  MPU6050_DataReadyPending = 0U;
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

static void MPU6050_ResetGyroCalibration(void)
{
  MPU6050_GyroX_BiasSum = 0;
  MPU6050_GyroY_BiasSum = 0;
  MPU6050_GyroZ_BiasSum = 0;
  MPU6050_GyroX_Bias_Raw = 0;
  MPU6050_GyroY_Bias_Raw = 0;
  MPU6050_GyroZ_Bias_Raw = 0;
  MPU6050_GyroCalibrationSampleCount = 0U;
  MPU6050_GyroCalibrationDone = 0U;
  MPU6050_GyroX_Dps = 0.0f;
  MPU6050_GyroY_Dps = 0.0f;
  MPU6050_FilteredAngleX_Deg = 0.0f;
  MPU6050_FilteredAngleY_Deg = 0.0f;
  MPU6050_AngleX_Deg = 0.0f;
  MPU6050_AngleY_Deg = 0.0f;
}

static void MPU6050_ProcessDmaSample(void)
{
  uint8_t index;
  float accelAngleXDeg;
  float accelAngleYDeg;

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
    accelAngleXDeg = atan2f((float)MPU6050_AccelY_Raw,
             (float)MPU6050_AccelZ_Raw) * MPU6050_RAD_TO_DEG;
    accelAngleYDeg = atan2f(-(float)MPU6050_AccelX_Raw,
             sqrtf(((float)MPU6050_AccelY_Raw * (float)MPU6050_AccelY_Raw) +
               ((float)MPU6050_AccelZ_Raw * (float)MPU6050_AccelZ_Raw))) * MPU6050_RAD_TO_DEG;

  if (0U == MPU6050_GyroCalibrationDone)
  {
    MPU6050_GyroX_BiasSum += (int32_t)MPU6050_GyroX_Raw;
    MPU6050_GyroY_BiasSum += (int32_t)MPU6050_GyroY_Raw;
    MPU6050_GyroZ_BiasSum += (int32_t)MPU6050_GyroZ_Raw;
    MPU6050_GyroCalibrationSampleCount++;

    if (MPU6050_GyroCalibrationSampleCount >= MPU6050_GYRO_CALIBRATION_SAMPLES)
    {
      MPU6050_GyroX_Bias_Raw = (int16_t)(MPU6050_GyroX_BiasSum / (int32_t)MPU6050_GYRO_CALIBRATION_SAMPLES);
      MPU6050_GyroY_Bias_Raw = (int16_t)(MPU6050_GyroY_BiasSum / (int32_t)MPU6050_GYRO_CALIBRATION_SAMPLES);
      MPU6050_GyroZ_Bias_Raw = (int16_t)(MPU6050_GyroZ_BiasSum / (int32_t)MPU6050_GYRO_CALIBRATION_SAMPLES);
      MPU6050_GyroCalibrationDone = 1U;
      MPU6050_FilteredAngleX_Deg = accelAngleXDeg;
      MPU6050_FilteredAngleY_Deg = accelAngleYDeg;
    }
  }

  if (0U != MPU6050_GyroCalibrationDone)
  {
    MPU6050_GyroX_Dps = ((float)MPU6050_GyroX_Raw - (float)MPU6050_GyroX_Bias_Raw) / MPU6050_GYRO_LSB_PER_DPS;
    MPU6050_GyroY_Dps = ((float)MPU6050_GyroY_Raw - (float)MPU6050_GyroY_Bias_Raw) / MPU6050_GYRO_LSB_PER_DPS;
    MPU6050_FilteredAngleX_Deg = (MPU6050_COMPLEMENTARY_ALPHA *
                                  (MPU6050_FilteredAngleX_Deg +
                                   (MPU6050_GyroX_Dps * MPU6050_SAMPLE_PERIOD_S))) +
                                 ((1.0f - MPU6050_COMPLEMENTARY_ALPHA) * accelAngleXDeg);
    MPU6050_FilteredAngleY_Deg = (MPU6050_COMPLEMENTARY_ALPHA *
                                  (MPU6050_FilteredAngleY_Deg +
                                   (MPU6050_GyroY_Dps * MPU6050_SAMPLE_PERIOD_S))) +
                                 ((1.0f - MPU6050_COMPLEMENTARY_ALPHA) * accelAngleYDeg);
    MPU6050_AngleX_Deg = MPU6050_FilteredAngleX_Deg;
    MPU6050_AngleY_Deg = MPU6050_FilteredAngleY_Deg;
  }
  else
  {
    MPU6050_GyroX_Dps = 0.0f;
    MPU6050_GyroY_Dps = 0.0f;
  }

  MPU6050_GyroDataReady = 1U;
  MPU6050_SampleSequence++;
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
      MPU6050_ResetGyroCalibration();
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
      status = MPU6050_StartWriteDma(MPU6050_REG_CONFIG, 0x01U);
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
      status = MPU6050_StartWriteDma(MPU6050_REG_ACCEL_CONFIG, 0x08U);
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
      status = MPU6050_StartWriteDma(MPU6050_REG_GYRO_CONFIG, 0x08U);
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
        MPU6050_DmaState = MPU6050_DMA_STATE_INT_ENABLE_START;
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

    case MPU6050_DMA_STATE_INT_ENABLE_START:
      status = MPU6050_StartWriteDma(MPU6050_REG_INT_ENABLE,
                                     MPU6050_INT_DATA_RDY_ENABLE);
      if (HAL_OK == status)
      {
        MPU6050_DmaState = MPU6050_DMA_STATE_INT_ENABLE_WAIT;
      }
      else
      {
        MPU6050_HandleInitError();
      }
      break;

    case MPU6050_DMA_STATE_INT_ENABLE_WAIT:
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

      if (0U == MPU6050_DataReadyPending)
      {
        break;
      }

      MPU6050_DataReadyPending = 0U;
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

static void BalanceControl_ApplyCurrent(float currentA)
{
  qd_f_t motor1CurrentReference;
  qd_f_t motor2CurrentReference;

  motor1CurrentReference.d = 0.0f;
  motor1CurrentReference.q = (BALANCE_MOTOR1_DIRECTION * currentA) +
                             BalanceTurnCurrentA;
  motor2CurrentReference.d = 0.0f;
  motor2CurrentReference.q = (BALANCE_MOTOR2_DIRECTION * currentA) +
                             BalanceTurnCurrentA;

  if (motor1CurrentReference.q > BALANCE_MAX_CURRENT_A)
  {
    motor1CurrentReference.q = BALANCE_MAX_CURRENT_A;
  }
  else if (motor1CurrentReference.q < -BALANCE_MAX_CURRENT_A)
  {
    motor1CurrentReference.q = -BALANCE_MAX_CURRENT_A;
  }

  if (motor2CurrentReference.q > BALANCE_MAX_CURRENT_A)
  {
    motor2CurrentReference.q = BALANCE_MAX_CURRENT_A;
  }
  else if (motor2CurrentReference.q < -BALANCE_MAX_CURRENT_A)
  {
    motor2CurrentReference.q = -BALANCE_MAX_CURRENT_A;
  }

  MC_SetCurrentReferenceMotor1_F(motor1CurrentReference);
  MC_SetCurrentReferenceMotor2_F(motor2CurrentReference);
}

static void BalanceControl_Update1ms(void)
{
  uint8_t keyPressed;
  float targetCurrentA;

  keyPressed = (GPIO_PIN_RESET == HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin)) ? 1U : 0U;

  if (BalanceKeyDebounceMs > 0U)
  {
    BalanceKeyDebounceMs--;
  }

  if ((0U != keyPressed) && (0U == BalanceKeyPressed) && (0U == BalanceKeyDebounceMs))
  {
    BalanceKeyPressed = 1U;
    BalanceKeyDebounceMs = BALANCE_KEY_DEBOUNCE_MS;
    BalanceControlEnabled = (0U == BalanceControlEnabled) ? 1U : 0U;

    if (0U == BalanceControlEnabled)
    {
      BalanceTargetCurrentA = 0.0f;
      BalanceTargetAngleDeg = 0.0f;
      BalanceTurnCurrentA = 0.0f;
      BalanceControl_ApplyCurrent(0.0f);
      (void)MC_StopMotor1();
      (void)MC_StopMotor2();
      BalanceMotorStartRequested = 0U;
    }
  }
  else if (0U == keyPressed)
  {
    BalanceKeyPressed = 0U;
  }

  if (0U == BalanceControlEnabled)
  {
    return;
  }

  if ((0U == MPU6050_GyroDataReady) || (0U == MPU6050_GyroCalibrationDone))
  {
    BalanceTargetCurrentA = 0.0f;
    return;
  }

      if ((MPU6050_AngleX_Deg - BALANCE_ANGLE_ZERO_DEG) > BALANCE_FALL_ANGLE_DEG ||
        (MPU6050_AngleX_Deg - BALANCE_ANGLE_ZERO_DEG) < -BALANCE_FALL_ANGLE_DEG)
  {
    BalanceControlEnabled = 0U;
    BalanceTargetCurrentA = 0.0f;
    BalanceTargetAngleDeg = 0.0f;
    BalanceTurnCurrentA = 0.0f;
    BalanceControl_ApplyCurrent(0.0f);
    (void)MC_StopMotor1();
    (void)MC_StopMotor2();
    BalanceMotorStartRequested = 0U;
    return;
  }

  if (0U == BalanceMotorStartRequested)
  {
    BalanceControl_ApplyCurrent(0.0f);
    (void)MC_StartMotor1();
    (void)MC_StartMotor2();
    BalanceMotorStartRequested = 1U;
  }

  targetCurrentA = (BALANCE_KP_A_PER_DEG *
                    (MPU6050_AngleX_Deg - BALANCE_ANGLE_ZERO_DEG - BalanceTargetAngleDeg)) +
                   (BALANCE_KD_A_PER_DPS * MPU6050_GyroX_Dps);
  if (targetCurrentA > BALANCE_MAX_CURRENT_A)
  {
    targetCurrentA = BALANCE_MAX_CURRENT_A;
  }
  else if (targetCurrentA < -BALANCE_MAX_CURRENT_A)
  {
    targetCurrentA = -BALANCE_MAX_CURRENT_A;
  }
  else if ((targetCurrentA > 0.0f) && (targetCurrentA < BALANCE_MIN_CURRENT_A))
  {
    targetCurrentA = BALANCE_MIN_CURRENT_A;
  }
  else if ((targetCurrentA < 0.0f) && (targetCurrentA > -BALANCE_MIN_CURRENT_A))
  {
    targetCurrentA = -BALANCE_MIN_CURRENT_A;
  }

  BalanceTargetCurrentA = targetCurrentA;
  BalanceControl_ApplyCurrent(targetCurrentA);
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
  MPU6050_NotifyTaskFromISR();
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
  MPU6050_NotifyTaskFromISR();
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
  MPU6050_NotifyTaskFromISR();
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin != I2C_INT_Pin)
  {
    return;
  }

  if (0U != MPU6050_InitDone)
  {
    MPU6050_DataReadyPending = 1U;
    MPU6050_NotifyTaskFromISR();
  }
}

static void MPU6050_NotifyTaskFromISR(void)
{
  BaseType_t higherPriorityTaskWoken = pdFALSE;

  if (NULL != TASK_1MSHandle)
  {
    vTaskNotifyGiveFromISR((TaskHandle_t)TASK_1MSHandle,
                           &higherPriorityTaskWoken);
    portYIELD_FROM_ISR(higherPriorityTaskWoken);
  }
}

/* USER CODE END Application */
