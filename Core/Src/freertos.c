/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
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
#include "daq_app.h"
#include "usb_device.h"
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
osThreadId usbHandle;
osThreadId acqHandle;
osThreadId cmdHandle;
osMessageQId s_q_blockHandle;
osMessageQId s_q_freeHandle;
osMessageQId s_q_filledHandle;
osMessageQId s_q_cmdHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void daq_task_usb(void const * argument);
void daq_task_acq(void const * argument);
void daq_task_cmd(void const * argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
__weak void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* 栈溢出：停在这个循环里，用调试器看 pcTaskName 是哪个任务 */
   (void)xTask;
   (void)pcTaskName;
   taskDISABLE_INTERRUPTS();
   for (;;)
   {
   }
}
/* USER CODE END 4 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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

  /* Create the queue(s) */
  /* definition and creation of s_q_block */
  osMessageQDef(s_q_block, 2, uint8_t);
  s_q_blockHandle = osMessageCreate(osMessageQ(s_q_block), NULL);

  /* definition and creation of s_q_free */
  osMessageQDef(s_q_free, 2, uint8_t);
  s_q_freeHandle = osMessageCreate(osMessageQ(s_q_free), NULL);

  /* definition and creation of s_q_filled */
  osMessageQDef(s_q_filled, 2, uint8_t);
  s_q_filledHandle = osMessageCreate(osMessageQ(s_q_filled), NULL);

  /* definition and creation of s_q_cmd */
  osMessageQDef(s_q_cmd, 128, uint8_t);
  s_q_cmdHandle = osMessageCreate(osMessageQ(s_q_cmd), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of usb */
  osThreadDef(usb, daq_task_usb, osPriorityHigh, 0, 384);
  usbHandle = osThreadCreate(osThread(usb), NULL);

  /* definition and creation of acq */
  osThreadDef(acq, daq_task_acq, osPriorityAboveNormal, 0, 256);
  acqHandle = osThreadCreate(osThread(acq), NULL);

  /* definition and creation of cmd */
  osThreadDef(cmd, daq_task_cmd, osPriorityNormal, 0, 320);
  cmdHandle = osThreadCreate(osThread(cmd), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  DaqStart();              /* 队列/任务已创建，启动采样链路 */
  MX_USB_DEVICE_Init();    /* 队列已存在，USB 中断可以安全投递命令 */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_daq_task_usb */
/**
  * @brief  Function implementing the usb thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_daq_task_usb */
void daq_task_usb(void const * argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN daq_task_usb */
  DaqTaskUsb(argument);
  /* USER CODE END daq_task_usb */
}

/* USER CODE BEGIN Header_daq_task_acq */
/**
* @brief Function implementing the acq thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_daq_task_acq */
void daq_task_acq(void const * argument)
{
  /* USER CODE BEGIN daq_task_acq */
  DaqTaskAcq(argument);
  /* USER CODE END daq_task_acq */
}

/* USER CODE BEGIN Header_daq_task_cmd */
/**
* @brief Function implementing the cmd thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_daq_task_cmd */
void daq_task_cmd(void const * argument)
{
  /* USER CODE BEGIN daq_task_cmd */
  DaqTaskCmd(argument);
  /* USER CODE END daq_task_cmd */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
