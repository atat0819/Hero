#include "can_send_task.hpp"
#include "remote_task.hpp"
#include "FreeRTOS.h"
#include "queue.h"
#include "cmsis_os.h"
#include "chassis_task.hpp"
#include "Alg/PID/pid.hpp"
#include "usart.h"
#include "Alg/Filter/Filter.hpp"
#include <math.h>
#include <string.h>
// 必须包含实现类的头文件，否则编译器不知道 CanDevice 是什么
#include "HAL/CAN/impl/can_device_impl.hpp" 
// 确保包含这个头文件以获取 hcan1 的定义
#include "can.h"
#include "../user/core/Alg/ChassisCalculation/OmniCalculation.hpp"
#include "../user/core/BSP/Motor/Dji/DjiMotor.hpp"

QueueHandle_t motorspeedtargetQueue; // 声明一个全局队列句柄，用于在任务之间传递电机转速数据
QueueHandle_t motorCurrentDataQueue; // 声明一个全局队列句柄，用于在任务之间传递电机当前数据
QueueHandle_t chassisCurrentDataQueue; // 声明一个全局队列句柄，用于在任务之间传递底盘当前数据


MotorSpeedTarget_t motorSpeedTarget; // 定义一个全局变量来存储电机速度数据
MotorCurrentData_t motorCurrentData[4]; // 定义一个结构体来存储电机当前数据
chassisCurrentData_t chassisCurrentData; // 定义一个结构体来存储底盘当前数据

float yaw_offset_deg = 0.0f;    //云台偏移量
uint8_t yaw_offset_updated = 0;

// 定义全局变量来存储云台底盘速度数据
Gimbal_Chassis_communicate_t gimbalChassis_communicate = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

uint8_t gimbalChassisSpeedUpdated = 0;

	// 1. 定义物理常数（根据你的麦轮实际参数修改）
	const float wheel_azimuth[4] = {-M_PI/4, M_PI/4, -M_PI/4, M_PI/4}; // 麦克纳姆轮上那些**小辊子（Roller）**相对于轮轴的偏转角度
    //参数解读：{{0.2f, 0.2f}, ...} 表示轮子安装在前方 $20cm$，左侧 $20cm$ 的位置。
	const float wheel_coords[4][2] = {{0.2f, 0.2f}, {-0.2f, 0.2f}, {-0.2f, -0.2f}, {0.2f, -0.2f}}; // 轮子位置
	float azimuth_for_fk[4] = {M_PI/4.0f,7*M_PI/4.0f, 5*M_PI/4.0f,3*M_PI/4.0f   }; // 正运动学使用的轮子方位角（与安装方向相关）


// 2. 实例化三大核心模块
//第一个数字：底盘中心到轮心的距离，第二个数字：轮子半径，第三个数字：电机数  
//第4个参数：麦克纳姆轮上那些**小辊子（Roller）**相对于轮轴的偏转角度 第四个参数：轮子安装位置坐标
	Alg::CalculationBase::Omni_IK ik(0.25f, 0.076f, wheel_azimuth, wheel_coords); // 逆运动学
	Alg::CalculationBase::Omni_FK fk(0.25f, 0.076f, 4.0f, wheel_azimuth, azimuth_for_fk); // 正运动学
	Alg::CalculationBase::Omni_ID id(0.25f, 0.076f, 4.0f, wheel_azimuth, wheel_coords); // 逆动力学


// 模板参数 <N> 表示电机数量
// 4 个底盘电机
const uint8_t chassis_motor_idxs[4] = {1, 2, 3, 4};
BSP::Motor::Dji::GM3508<4> chassis_motor(0x200, chassis_motor_idxs, 0x200);

void ControlTask();
void CAN1_RxCallback(HAL::CAN::Frame& frame);


RemoteData_t ChassisData;



// 创建滤波器
// 参数：滤波系数 α（0-1），越小滤波越强
LPFFilter acc_filter_x(0.2f);
LPFFilter acc_filter_y(0.2f);
LPFFilter acc_filter_z(0.2f);


// 4 个电机，4 个 PID
ALG::PID::PID motor_pid[4] = {
    {0.0f, 0.0f, 0.0f, 20000.0f, 5000.0f, 500.0f},    //电机1
	{0.0f, 0.0f, 0.0f, 20000.0f, 5000.0f, 500.0f},    //电机2
	{0.0f, 0.0f, 0.0f, 20000.0f, 5000.0f, 500.0f},    //电机3
	{0.0f, 0.0f, 0.0f, 20000.0f, 5000.0f, 500.0f}     //电机4	
};

ALG::PID::PID yaw_follow_pid(0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f); //底盘旋转速度PID

float output = 0.0f; // PID 输出变量
float target = 10.0f; // 目标速度（示例值）
// ALG::PID::PID chassis_pid[3] = {
// 	{0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f},    //底盘X轴速度PID
// 	{0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f},    //底盘Y轴速度PID
// 	{0.0f, 0.0f, 0.0f, 10000.0f, 5000.0f, 500.0f}		 //底盘旋转速度PID
// };


void vofa_send(float x1, float x2, float x3, float x4, float x5, float x6);
float motor_target_speed[4];
float motor_output[4];
float current_speed_rads[4];
float c = 2.0f;


extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    HAL::CAN::Frame frame;

    if (hcan->Instance == CAN1)
    {
        if (HAL::CAN::get_can_bus_instance().get_can1().receive(frame))
        {
            // ControlTask();
        }
    }
   
}

extern "C" void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    HAL::CAN::Frame frame;

    if (hcan->Instance == CAN2)
    {
        if (HAL::CAN::get_can_bus_instance().get_can2().receive(frame))
        {
            // ControlTask();
        }
    }

}



extern "C" void can_send_task(void *argument)
{
		 

	// --- 在进入循环前初始化 ---
    // 这行代码执行时会触发 HAL_CAN_Start 和开启接收中断
       
	HAL::CAN::get_can_bus_instance(); // 触发 CAN bus 初始化：HAL_CAN_Start + 激活中断通知

	auto &can1 = HAL::CAN::get_can_bus_instance().get_device(HAL::CAN::CanDeviceId::HAL_Can1);
    auto &can2 = HAL::CAN::get_can_bus_instance().get_device(HAL::CAN::CanDeviceId::HAL_Can2);
/************************************************************************************** */
    can1.register_rx_callback([](const HAL::CAN::Frame &frame) {
        if (frame.id >= 0x201 && frame.id <= 0x204)
    {
        // 这是底盘电机的数据，交给 chassis_motor 解析
        chassis_motor.Parse(frame);
    }
    });
/************************************************************************************** */
   can2.register_rx_callback([](const HAL::CAN::Frame &frame) {
   // 直接把逻辑写在这里
    if (frame.id == 0x301 ) {
       memcpy(&gimbalChassis_communicate.yaw_offset_deg, frame.data, sizeof(float));
       yaw_offset_updated = 1;
   } 
   else if (frame.id == 0x302) {
       memcpy(&gimbalChassis_communicate.vx, &frame.data[0], sizeof(float));
       memcpy(&gimbalChassis_communicate.vy, &frame.data[4], sizeof(float));
       gimbalChassisSpeedUpdated = 1;
   }
   else if (frame.id == 0x303 ) {
       gimbalChassis_communicate.s1 = frame.data[0];
       gimbalChassis_communicate.s2 = frame.data[1];
   }
});
/************************************************************************************** */
    MotorCurrentData_t MotorCurrentData[4];
    
    
    float yaw_offset_rad = 0.0f;
    float wz_cmd = 0.0f;
    float vx_gimbal = 0.0f;
    float vy_gimbal = 0.0f;
    float vx_body = 0.0f;
    float vy_body = 0.0f;




    //IMU的变量
    IMUData_t IMUData;           // IMU 数据结构体

    for (;;)
    {
         //获取底盘旋转速度
         ChassisData.vx = remoteController.get_left_y();
         ChassisData.vy = remoteController.get_left_x();
         ChassisData.wz = remoteController.get_right_x() * c;
         ChassisData.s1 = remoteController.get_s1();
         ChassisData.s2 = remoteController.get_s2();

         ControlTask(); // 获取电机当前数据并更新全局变量





        // 2. 获取电机当前反馈 (当前轮速)
        
        
            // --- A. 运动学逆解算：底盘速度 -> 4个轮子的目标转速 ---
            // 直接解算遥控器给出的目标值
            vx_gimbal = gimbalChassis_communicate.vx;
            vy_gimbal = gimbalChassis_communicate.vy;
           yaw_offset_rad = gimbalChassis_communicate.yaw_offset_deg * M_PI / 180.0f;
           vx_body = vx_gimbal * cosf(yaw_offset_rad) - vy_gimbal * sinf(yaw_offset_rad);
           vy_body = vx_gimbal * sinf(yaw_offset_rad) + vy_gimbal * cosf(yaw_offset_rad);
           wz_cmd = yaw_follow_pid.UpDate(yaw_offset_rad,0.0f);
           //ik.OmniInvKinematics(vx_body, vy_body, wz_cmd, 0.0f, 1.0f, 1.0f);
        ik.OmniInvKinematics(ChassisData.vx, ChassisData.vy, -ChassisData.wz, 0.0f, 1.0f, 1.0f);
            
          current_speed_rads[0] = chassis_motor.getVelocityRads(1) / 19.0f; // 转换为电机轴转速
          current_speed_rads[1] = chassis_motor.getVelocityRads(2) / 19.0f;
          current_speed_rads[2] = chassis_motor.getVelocityRads(3) / 19.0f;
          current_speed_rads[3] = chassis_motor.getVelocityRads(4) / 19.0f;

          motor_target_speed[0] = ik.GetMotor(0);
            motor_target_speed[1] = ik.GetMotor(1);
            motor_target_speed[2] = -ik.GetMotor(2);
            motor_target_speed[3] = -ik.GetMotor(3);
            for (int i = 0; i < 4; i++) {
    // motor_target_speed[i] = ik.GetMotor(i);
     motor_output[i] = motor_pid[i].UpDate(motor_target_speed[i], current_speed_rads[i]);
     chassis_motor.setCAN((int16_t)motor_output[i], i + 1);
 }
 chassis_motor.sendCAN();

           
           //4. 可视化调试 (VOFA+)
           vofa_send(motor_target_speed[0], current_speed_rads[0],
                     motor_target_speed[1], current_speed_rads[1],
                     motor_target_speed[2], current_speed_rads[2]);
        

        // 5. 获取 IMU 数据（如果需要用于控制补偿或发送到 VOFA）
        // if (xQueueReceive(IMUDataQueue, &IMUData, 0) == pdPASS) 
        // {
        //     // 这里可以根据需要将 IMU 数据也通过 VOFA 发送出去，或者用于底盘控制的补偿
        //     //对3个轴分别滤波
        //     float filtered_acc_x = acc_filter_x.filter(IMUData.acc_x);
        //     float filtered_acc_y = acc_filter_y.filter(IMUData.acc_y);
        //     float filtered_acc_z = acc_filter_z.filter(IMUData.acc_z);

            


            
        //}

        // 5. 控制频率建议保持在 1ms ~ 10ms
        osDelay(1); 
    }
}

//开vofa软件的justfloat模式
uint8_t send_str2[sizeof(float) * 8]; // 分配8个float空间（32字节）
void vofa_send(float x1, float x2, float x3, float x4, float x5, float x6) 
{
    const uint8_t sendSize = sizeof(float); // 单浮点数占4字节

    // 将6个浮点数据写入缓冲区（小端模式）
    *((float*)&send_str2[sendSize * 0]) = x1;
    *((float*)&send_str2[sendSize * 1]) = x2;
    *((float*)&send_str2[sendSize * 2]) = x3;
    *((float*)&send_str2[sendSize * 3]) = x4;
    *((float*)&send_str2[sendSize * 4]) = x5;
    *((float*)&send_str2[sendSize * 5]) = x6;

    // 写入帧尾（协议要求 0x00 0x00 0x80 0x7F）
    *((uint32_t*)&send_str2[sizeof(float) * 6]) = 0x7F800000; // 小端存储为 00 00 80 7F

    // 通过DMA发送完整帧（6数据 + 1帧尾 = 7个float，共28字节）
    HAL_UART_Transmit_DMA(&huart8, send_str2, sizeof(float) * 7);
}


 
//从云台数据发送到can2.让底盘接收，用于控制底盘的vx，vy和旋转速度
void CAN2_RxCallback(HAL::CAN::Frame& frame)
{
    if (frame.id == 0x301 && frame.dlc == 4)
    {
        memcpy(&gimbalChassis_communicate.yaw_offset_deg, frame.data, sizeof(float));
        yaw_offset_updated = 1;
    }
    else if (frame.id == 0x302 && frame.dlc == 8)
    {
        memcpy(&gimbalChassis_communicate.vx, &frame.data[0], sizeof(float));
        memcpy(&gimbalChassis_communicate.vy, &frame.data[4], sizeof(float));
        gimbalChassisSpeedUpdated = 1;
    }
    else if (frame.id == 0x303 )
    {
        gimbalChassis_communicate.s1 = frame.data[0];
        gimbalChassis_communicate.s2 = frame.data[1];
    }
}





 void ControlTask() {
    for (int i = 0; i < 4; i++) {
        uint8_t motor_id = i + 1; // 电机逻辑 ID 通常从 1 开始
        
        motorCurrentData[i].angle_deg   = chassis_motor.getAngleDeg(motor_id);
        motorCurrentData[i].angle_rad   = chassis_motor.getAngleRad(motor_id);
        motorCurrentData[i].last_angle  = chassis_motor.getLastAngleDeg(motor_id);
        motorCurrentData[i].delta_angle = chassis_motor.getAddAngleDeg(motor_id);
        motorCurrentData[i].speed_rpm   = chassis_motor.getVelocityRpm(motor_id);
        motorCurrentData[i].speed_rads  = chassis_motor.getVelocityRads(motor_id);   //角速度，用这个控制电机
        motorCurrentData[i].current     = chassis_motor.getCurrent(motor_id);
        motorCurrentData[i].temp        = chassis_motor.getTemperature(motor_id);
        motorCurrentData[i].torque      = chassis_motor.getTorque(motor_id);
    }
}






