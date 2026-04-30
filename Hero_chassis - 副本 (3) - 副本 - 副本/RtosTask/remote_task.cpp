#include "remote_task.hpp"
#include "FreeRTOS.h"
#include "task.h"      
#include "queue.h"
#include "cmsis_os.h"
#include "usart.h"
#include <string.h>
#include "BSP/IMU/HI12_imu.hpp"

// ================= 全局变量定义 =================
// 1. IMU 相关
BSP::IMU::HI12_float imu;    // 创建 IMU 对象
uint8_t imu_rx_buffer[64];   // IMU 接收缓冲区
QueueHandle_t IMUDataQueue;  // 用于传递 IMU 数据的队列
IMUData_t imuData;           // IMU 数据结构体


// 2. 遥控器相关
uint8_t receivedata[18];     // 遥控器接收缓冲区
QueueHandle_t remoteDataQueue; // 用于传递遥控器数据的队列
RemoteData_t remoteData;     // 遥控器解析后的数据结构体
float a = 0;

BSP::REMOTE_CONTROL::RemoteController remoteController(100);
extern DMA_HandleTypeDef hdma_usart1_rx;

// ================= 中断回调函数 =================
/**
 * @brief UART DMA 接收完成/空闲中断回调函数
 */

 void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    // 【核心修复】：在函数最开头定义上下文切换标志，供所有 UART 分支使用
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // ---------------- 处理遥控器数据 (UART1) ----------------
    
    
        if (huart->Instance == USART1) // 确保是遥控器串口
        {
            // 1. 解析数据并更新时间戳
            remoteController.parseData(receivedata);
            remoteController.updateTimestamp();
            
            // 2. 填充数据结构（包含死区补偿）
            remoteData.vx = remoteController.DeadzoneCompensation(remoteController.get_left_x());
            remoteData.vy = remoteController.DeadzoneCompensation(remoteController.get_left_y());
            remoteData.wz = remoteController.DeadzoneCompensation(remoteController.get_right_x());
            remoteData.s1 = remoteController.get_s1();
            remoteData.s2 = remoteController.get_s2();
            
            // 3. 直接在中断中将遥控器数据覆盖写入队列
//            if (remoteDataQueue != NULL) {
//                xQueueOverwriteFromISR(remoteDataQueue, &remoteData, &xHigherPriorityTaskWoken);
//            }
            HAL_UARTEx_ReceiveToIdle_DMA(&huart1, receivedata, 18);
						    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);

        }
        
            
        
        
        
        //     /* 如果 Size 不等于 18，说明收到了错乱的包或断帧。
        //        在非 Circular 模式下，建议手动重置一次 DMA 保证对齐 */
        //    HAL_UART_AbortReceive(&huart1);
        //     HAL_UARTEx_ReceiveToIdle_DMA(&huart1, receivedata, 18);
        
    
    // ---------------- 处理 IMU 数据 (UART8) ----------------
    
//     else if (huart->Instance == UART8)
//     {
// // 1. 更新与解析 IMU 数据
//         imu.DataUpdate(imu_rx_buffer);

//         // 获取加速度，单位 g（1g = 9.8 m/s²）
//         imuData.acc_x = imu.GetAcc(0);
//         imuData.acc_y = imu.GetAcc(1);
//         imuData.acc_z = imu.GetAcc(2);
//         // 如果底盘逆运动学需要偏航角，建议在这里也提取 Yaw 数据
//         // imuData.yaw = imu.GetYaw(); 

//         // 2. 直接在中断中将 IMU 数据覆盖写入队列
//         if (IMUDataQueue != NULL) {
//             xQueueOverwriteFromISR(IMUDataQueue, &imuData, &xHigherPriorityTaskWoken);
//         }
            
//         // 3. 重新启动 DMA 接收（HI12 数据帧较长）
//         HAL_UARTEx_ReceiveToIdle_DMA(&huart8, imu_rx_buffer, 64);        
//     }
          
    // 【核心修复】：统一在中断退出前，根据标志位决定是否触发 FreeRTOS 任务调度
    if (xHigherPriorityTaskWoken == pdTRUE) {
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }         
    }



// ================= FreeRTOS 任务 =================
/**
 * @brief 遥控器与传感器监控任务
 */
extern "C" void remote_task(void *argument)
{
  
   
   // 2. 初始化参数
   remoteController.SetDeadzone(0.0f);

   // 3. 启动 DMA 接收 (注意：如果 CubeMX 里配置了 Circular 模式，这里只需调一次)
   HAL_UARTEx_ReceiveToIdle_DMA(&huart1, receivedata, 18);
	    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);

//    HAL_UARTEx_ReceiveToIdle_DMA(&huart8, imu_rx_buffer, 64); 
   
   

   

   for (;;)
   {
       // 因为数据已经由中断直接写入队列了，这个任务的主循环现在只负责做【安全监控】
       
       // 检查遥控器是否断连（比如超过 500ms 没收到数据）
       //if (!remoteController.isConnected())
       {
        //    // 连接丢失，强制重置数据为 0，防止底盘暴走
        //    remoteData.vx = 0.0f;
        //    remoteData.vy = 0.0f;
        //    remoteData.wz = 0.0f;
        //    remoteData.s1 = 0;
        //    remoteData.s2 = 0;
           
        //    // 将清零后的数据写入队列，覆盖掉之前的旧数据
        //    if (remoteDataQueue != NULL) {
        //        xQueueOverwrite(remoteDataQueue, &remoteData);
        //    }
       }
       
       // 延时 10ms，让出 CPU 给底盘和云台解算任务
       osDelay(1); 
   }
}


extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, receivedata, 18);
     } //else if (huart->Instance == UART8) {
    //     HAL_UARTEx_ReceiveToIdle_DMA(&huart8, imu_rx_buffer, 64);
    // }
}
