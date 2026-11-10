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
typedef StaticTask_t osStaticThreadDef_t;
typedef StaticSemaphore_t osStaticMutexDef_t;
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
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 128 * 4
};
/* Definitions for CAN_Task */
osThreadId_t CAN_TaskHandle;
uint32_t CAN_TaskBuffer[ 512 ];
osStaticThreadDef_t CAN_TaskControlBlock;
const osThreadAttr_t CAN_Task_attributes = {
  .name = "CAN_Task",
  .stack_mem = &CAN_TaskBuffer[0],
  .stack_size = sizeof(CAN_TaskBuffer),
  .cb_mem = &CAN_TaskControlBlock,
  .cb_size = sizeof(CAN_TaskControlBlock),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for PDU_Task */
osThreadId_t PDU_TaskHandle;
uint32_t PDU_TaskBuffer[ 128 ];
osStaticThreadDef_t PDU_TaskControlBlock;
const osThreadAttr_t PDU_Task_attributes = {
  .name = "PDU_Task",
  .stack_mem = &PDU_TaskBuffer[0],
  .stack_size = sizeof(PDU_TaskBuffer),
  .cb_mem = &PDU_TaskControlBlock,
  .cb_size = sizeof(PDU_TaskControlBlock),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for IO_Task */
osThreadId_t IO_TaskHandle;
uint32_t IO_TaskBuffer[ 128 ];
osStaticThreadDef_t IO_TaskControlBlock;
const osThreadAttr_t IO_Task_attributes = {
  .name = "IO_Task",
  .stack_mem = &IO_TaskBuffer[0],
  .stack_size = sizeof(IO_TaskBuffer),
  .cb_mem = &IO_TaskControlBlock,
  .cb_size = sizeof(IO_TaskControlBlock),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Calc_Task */
osThreadId_t Calc_TaskHandle;
uint32_t Calc_TaskBuffer[ 128 ];
osStaticThreadDef_t Calc_TaskControlBlock;
const osThreadAttr_t Calc_Task_attributes = {
  .name = "Calc_Task",
  .stack_mem = &Calc_TaskBuffer[0],
  .stack_size = sizeof(Calc_TaskBuffer),
  .cb_mem = &Calc_TaskControlBlock,
  .cb_size = sizeof(Calc_TaskControlBlock),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Data_Mutex */
osMutexId_t Data_MutexHandle;
osStaticMutexDef_t Data_MutexControlBlock;
const osMutexAttr_t Data_Mutex_attributes = {
  .name = "Data_Mutex",
  .cb_mem = &Data_MutexControlBlock,
  .cb_size = sizeof(Data_MutexControlBlock),
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Start_CAN_Task(void *argument);
void Start_PDU_Task(void *argument);
void Start_IO_Task(void *argument);
void Start_Calc_Task(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of Data_Mutex */
  Data_MutexHandle = osMutexNew(&Data_Mutex_attributes);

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
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of CAN_Task */
  CAN_TaskHandle = osThreadNew(Start_CAN_Task, NULL, &CAN_Task_attributes);

  /* creation of PDU_Task */
  PDU_TaskHandle = osThreadNew(Start_PDU_Task, NULL, &PDU_Task_attributes);

  /* creation of IO_Task */
  IO_TaskHandle = osThreadNew(Start_IO_Task, NULL, &IO_Task_attributes);

  /* creation of Calc_Task */
  Calc_TaskHandle = osThreadNew(Start_Calc_Task, NULL, &Calc_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Start_CAN_Task */
/**
* @brief Function implementing the CAN_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_CAN_Task */
void Start_CAN_Task(void *argument)
{
  /* USER CODE BEGIN Start_CAN_Task */
  extern void CAN_Task_run(void*);
  CAN_Task_run(argument);
  /* USER CODE END Start_CAN_Task */
}

/* USER CODE BEGIN Header_Start_PDU_Task */
/**
* @brief Function implementing the PDU_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_PDU_Task */
void Start_PDU_Task(void *argument)
{
  /* USER CODE BEGIN Start_PDU_Task */
  extern void PDU_Task_run(void*);
  PDU_Task_run(argument);
  /* USER CODE END Start_PDU_Task */
}

/* USER CODE BEGIN Header_Start_IO_Task */
/**
* @brief Function implementing the IO_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_IO_Task */
void Start_IO_Task(void *argument)
{
  /* USER CODE BEGIN Start_IO_Task */
  extern void IO_Task_run(void*);
  IO_Task_run(argument);
  /* USER CODE END Start_IO_Task */
}

/* USER CODE BEGIN Header_Start_Calc_Task */
/**
* @brief Function implementing the Calc_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Calc_Task */
void Start_Calc_Task(void *argument)
{
  /* USER CODE BEGIN Start_Calc_Task */
  extern void Calc_Task_run(void*);
  Calc_Task_run(argument);
  /* USER CODE END Start_Calc_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

