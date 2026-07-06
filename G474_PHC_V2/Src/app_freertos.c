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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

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
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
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
    osDelay(1);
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
    osDelay(1);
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
    osDelay(1);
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
    osDelay(1);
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
    osDelay(1);
  }
  /* USER CODE END TASK_1000MS_FUN */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

