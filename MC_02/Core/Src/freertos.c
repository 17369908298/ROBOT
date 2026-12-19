/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can_send_task.hpp"
#include "control_task.hpp"
#include "remote_task.hpp"
#include "rtos_perf.hpp"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 原生 FreeRTOS 严格分层优先级（configMAX_PRIORITIES=32, CLZ O(1) 调度，无同级活跃任务） */
#define MC02_PRIO_CONTROL_TASK     (12U)
#define MC02_PRIO_CAN_SEND_TASK    (11U)
#define MC02_PRIO_HOST_COMM_TASK   (9U)
#define MC02_PRIO_VOFA_TASK        (4U)
#define MC02_PRIO_PERF_MONITOR     (2U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
typedef struct
{
  uint32_t stack_overflow_count;
  uint32_t malloc_failed_count;
  char failed_task_name[configMAX_TASK_NAME_LEN];
} Mc02RtosFaultInfo;

volatile Mc02RtosFaultInfo mc02_rtos_fault_info = {0};
/* USER CODE END Variables */
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
extern void xPortSysTickHandler(void);
/* USER CODE END FunctionPrototypes */

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  rtos_perf_init();
  /* 在调度器启动前完成 FDCAN 与 UART 总线初始化及 RX 启动，彻底消除 ISR 懒汉初始化竞态。 */
  can_send_init();
  remote_init_uarts();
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
  /* USB 已提前至 main() 调度前初始化，不再创建每 1 ms 空转的 defaultTask。 */

  /* USER CODE BEGIN RTOS_THREADS */
  TaskHandle_t control_handle = NULL;
  TaskHandle_t can_send_handle = NULL;
  TaskHandle_t remote_handle = NULL;
  TaskHandle_t vofa_handle = NULL;
  configASSERT(xTaskCreate(control_task, "ControlTask", 1024, NULL, MC02_PRIO_CONTROL_TASK, &control_handle) == pdPASS);
  configASSERT(xTaskCreate(can_send_task, "CAN_Send_Task", 768, NULL, MC02_PRIO_CAN_SEND_TASK, &can_send_handle) == pdPASS);
  configASSERT(xTaskCreate(remote_task, "HostCommTask", 768, NULL, MC02_PRIO_HOST_COMM_TASK, &remote_handle) == pdPASS);
  configASSERT(xTaskCreate(vofa_task, "VofaTask", 384, NULL, MC02_PRIO_VOFA_TASK, &vofa_handle) == pdPASS);
  configASSERT(xTaskCreate(perf_monitor_task, "PerfMonitor", 256, NULL, MC02_PRIO_PERF_MONITOR, NULL) == pdPASS);
  can_send_register_task(can_send_handle);
  rtos_perf_register_tasks(control_handle, can_send_handle, remote_handle, NULL, vofa_handle);
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* 为板级库中残留的 osDelay() 调用提供零开销桥接，避免引入 cmsis_os2.c 对 CLZ 调度的限制。 */
int32_t osDelay(uint32_t ticks)
{
  vTaskDelay(ticks);
  return 0;
}

void SysTick_Handler(void)
{
  (void)SysTick->CTRL;
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
    xPortSysTickHandler();
  }
}

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize)
{
  static StaticTask_t idle_tcb;
  static StackType_t idle_stack[configMINIMAL_STACK_SIZE];

  *ppxIdleTaskTCBBuffer = &idle_tcb;
  *ppxIdleTaskStackBuffer = &idle_stack[0];
  *pulIdleTaskStackSize = (uint32_t)configMINIMAL_STACK_SIZE;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  mc02_rtos_fault_info.stack_overflow_count++;
  if (pcTaskName != NULL)
  {
    for (size_t i = 0; i < (configMAX_TASK_NAME_LEN - 1U) && pcTaskName[i] != '\0'; ++i)
    {
      mc02_rtos_fault_info.failed_task_name[i] = pcTaskName[i];
      mc02_rtos_fault_info.failed_task_name[i + 1U] = '\0';
    }
  }
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  mc02_rtos_fault_info.malloc_failed_count++;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
/* USER CODE END Application */

