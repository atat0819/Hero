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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "queue.h"
#include "remote_task.hpp"
#include "chassis_task.hpp"
#include "can_send_task.hpp"
#include "usart.h"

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
/* Definitions for start_name */
osThreadId_t start_nameHandle;
const osThreadAttr_t start_name_attributes = {
  .name = "start_name",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for yaokongqi */
osThreadId_t yaokongqiHandle;
const osThreadAttr_t yaokongqi_attributes = {
  .name = "yaokongqi",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
BaseType_t start_remote_control;
BaseType_t start_can_send;
BaseType_t start_chassis;

TaskHandle_t xRemoteHandle;
TaskHandle_t xCanSendHandle;
TaskHandle_t xGimbalHandle;




/* USER CODE END FunctionPrototypes */

void start(void *argument);
void remote_task(void *argument);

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
  /* creation of start_name */
  start_nameHandle = osThreadNew(start, NULL, &start_name_attributes);

  /* creation of yaokongqi */
  yaokongqiHandle = osThreadNew(remote_task, NULL, &yaokongqi_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
	
	start_can_send = xTaskCreate(can_send_task, "CAN_Send_Task", 1024, NULL, osPriorityAboveNormal, &xCanSendHandle);
  start_chassis = xTaskCreate(chassis_task, "Chassis_Task", 256, NULL, osPriorityAboveNormal, &xGimbalHandle);
  // start_remote_control = xTaskCreate(remote_task, "Remote_Control_Task", 256, NULL, osPriorityAboveNormal, &xRemoteHandle);
	
	
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_start */
/**
  * @brief  Function implementing the start_name thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_start */
void start(void *argument)
{
  /* USER CODE BEGIN start */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END start */
}

/* USER CODE BEGIN Header_remote_task */
/**
* @brief Function implementing the yaokongqi thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_remote_task */
//void remote_task(void *argument)
//{
  /* USER CODE BEGIN remote_task */
 // 2. 初始化参数
    // remoteController.SetDeadzone(50.0f);

    // // 3. 启动 DMA 接收 (注意：如果 CubeMX 里配置了 Circular 模式，这里只需调一次)
    // HAL_UARTEx_ReceiveToIdle_DMA(&huart1, receivedata, 18);
    // HAL_UARTEx_ReceiveToIdle_DMA(&huart8, imu_rx_buffer, 64); 
    
    // // 2. 初始化参数
    // remoteController.SetDeadzone(50.0f);
	
  /* Infinite loop */
  //for(;;)
  //{
		
// 因为数据已经由中断直接写入队列了，这个任务的主循环现在只负责做【安全监控】
        
        // 检查遥控器是否断连（比如超过 500ms 没收到数据）
  //       if (!remoteController.isConnected())
  //       {
  //           // 连接丢失，强制重置数据为 0，防止底盘暴走
  //           remoteData.vx = 0.0f;
  //           remoteData.vy = 0.0f;
  //           remoteData.wz = 0.0f;
  //           remoteData.s1 = 0;
  //           remoteData.s2 = 0;
            
  //           // 将清零后的数据写入队列，覆盖掉之前的旧数据
  //           if (remoteDataQueue != NULL) {
  //               xQueueOverwrite(remoteDataQueue, &remoteData);
  //           }
  //       }
  //   osDelay(1);
  // }
  /* USER CODE END remote_task */
//}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

