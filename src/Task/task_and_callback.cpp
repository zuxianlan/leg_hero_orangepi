/**
  ******************************************************************************
  * @file           : task_and_callback.cpp
  * @author         : Chen Haoran
  * @brief          : None
  * @attention      : None
  * @date           : 2025/11/8
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include <cstring>
#include <iostream>
#include <thread>
#include <chrono>
#include <mutex>
#include <netinet/in.h>
#include "task_and_callback.h"
#include "CRC8_CRC16.h"
#include "Bsp/BspSerialPort.h"
#include "Interaction/robot.h"
#include "user_lib.h"
/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/
float rc_buffer[5][19] = {0};
/* Function Declaration ------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/


Robot robot;
class_Timer timer_1ms;
class_Timer timer_mpc;

using Clock = std::chrono::high_resolution_clock; 
using Duration = std::chrono::duration<double>; 

void mc02_callback(std::vector<uint8_t>& data)
{
    if (verify_CRC16_check_sum(data.data(), sizeof(mc_02_Rx_data) + 2))
    {
        const auto* tmp_buffer = reinterpret_cast<mc_02_Rx_data*>(data.data());
        if (tmp_buffer->header == 0x5A)
        {
            std::lock_guard<std::mutex> lock(robot.mc02_SerialPort.rx_mutex);
            // IMU
            robot.mc02_SerialPort.Rx_Data.gyro[0] = tmp_buffer->gyro[0];
            robot.mc02_SerialPort.Rx_Data.gyro[1] = tmp_buffer->gyro[1];
            robot.mc02_SerialPort.Rx_Data.gyro[2] = tmp_buffer->gyro[2];
            robot.mc02_SerialPort.Rx_Data.accel[0] = tmp_buffer->accel[0];
            robot.mc02_SerialPort.Rx_Data.accel[1] = tmp_buffer->accel[1];
            robot.mc02_SerialPort.Rx_Data.accel[2] = tmp_buffer->accel[2];

            // RC
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[1] = tmp_buffer->RC_ctrl.ch[1];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[2] = tmp_buffer->RC_ctrl.ch[2];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[3] = tmp_buffer->RC_ctrl.ch[3];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[4] = tmp_buffer->RC_ctrl.ch[4];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.rotory_sw[1] = tmp_buffer->RC_ctrl.rotory_sw[1];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.rotory_sw[2] = tmp_buffer->RC_ctrl.rotory_sw[2];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[1] = tmp_buffer->RC_ctrl.sw[1];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[2] = tmp_buffer->RC_ctrl.sw[2];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[3] = tmp_buffer->RC_ctrl.sw[3];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[4] = tmp_buffer->RC_ctrl.sw[4];

            // Motor
            robot.mc02_SerialPort.Rx_Data.Motor_joint[0].Position = tmp_buffer->Motor_joint[0].Position;
            std::cout<< tmp_buffer->Motor_joint[0].Position << std::endl;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[1].Position = tmp_buffer->Motor_joint[1].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[2].Position = tmp_buffer->Motor_joint[2].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[3].Position = tmp_buffer->Motor_joint[3].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[0].Position = tmp_buffer->Motor_wheel[0].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[1].Position = tmp_buffer->Motor_wheel[1].Position;

            robot.mc02_SerialPort.Rx_Data.Motor_joint[0].omega = tmp_buffer->Motor_joint[0].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[1].omega = tmp_buffer->Motor_joint[1].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[2].omega = tmp_buffer->Motor_joint[2].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[3].omega = tmp_buffer->Motor_joint[3].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[0].omega = tmp_buffer->Motor_wheel[0].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[1].omega = tmp_buffer->Motor_wheel[1].omega;

            robot.mc02_SerialPort.Rx_Data.roll = tmp_buffer->roll;
            robot.mc02_SerialPort.Rx_Data.pitch = tmp_buffer->pitch;
            robot.mc02_SerialPort.Rx_Data.yaw = tmp_buffer->yaw;
        }
    }
    else
    {
        std::cout<<"CRC Filed"<<std::endl;
    }
}

void mc02_callback_usb(const uint8_t* data, int length)
{
    if (length < static_cast<int>(sizeof(mc_02_Rx_data) + 2)) return;
    if (verify_CRC16_check_sum(data, sizeof(mc_02_Rx_data) + 2))
    {
        const auto* tmp_buffer = reinterpret_cast<const mc_02_Rx_data*>(data);
        if (tmp_buffer->header == 0x5A)
        {
            std::lock_guard<std::mutex> lock(robot.mc02_SerialPort.rx_mutex);
            // IMU
            robot.mc02_SerialPort.Rx_Data.gyro[0] = -tmp_buffer->gyro[0];
            robot.mc02_SerialPort.Rx_Data.gyro[1] = -tmp_buffer->gyro[1];
            robot.mc02_SerialPort.Rx_Data.gyro[2] = tmp_buffer->gyro[2];
            robot.mc02_SerialPort.Rx_Data.accel[0] = -tmp_buffer->accel[0];
            robot.mc02_SerialPort.Rx_Data.accel[1] = -tmp_buffer->accel[1];
            robot.mc02_SerialPort.Rx_Data.accel[2] = tmp_buffer->accel[2];
            robot.mc02_SerialPort.Rx_Data.motionAccel_b[0] = tmp_buffer->motionAccel_b[0];
            robot.mc02_SerialPort.Rx_Data.motionAccel_b[1] = tmp_buffer->motionAccel_b[1];
            robot.mc02_SerialPort.Rx_Data.motionAccel_b[2] =  tmp_buffer->motionAccel_b[2];

            // RC
            // robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[1] = tmp_buffer->RC_ctrl.ch[1];
            // robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[2] = tmp_buffer->RC_ctrl.ch[2];
            // robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[3] = tmp_buffer->RC_ctrl.ch[3];
            // robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[4] = tmp_buffer->RC_ctrl.ch[4];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[1] = median_filter(tmp_buffer->RC_ctrl.ch[1], rc_buffer[0], 19);
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[2] = median_filter(tmp_buffer->RC_ctrl.ch[2], rc_buffer[1], 19);
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[3] = median_filter(tmp_buffer->RC_ctrl.ch[3], rc_buffer[2], 19);
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.ch[4] = median_filter(tmp_buffer->RC_ctrl.ch[4], rc_buffer[3], 19);
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.rotory_sw[1] = tmp_buffer->RC_ctrl.rotory_sw[1];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.rotory_sw[2] = tmp_buffer->RC_ctrl.rotory_sw[2];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[1] = tmp_buffer->RC_ctrl.sw[1];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[2] = tmp_buffer->RC_ctrl.sw[2];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[3] = tmp_buffer->RC_ctrl.sw[3];
            robot.mc02_SerialPort.Rx_Data.RC_ctrl.sw[4] = tmp_buffer->RC_ctrl.sw[4];

            // Motor
            robot.mc02_SerialPort.Rx_Data.Motor_joint[0].Position = tmp_buffer->Motor_joint[0].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[1].Position = tmp_buffer->Motor_joint[1].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[2].Position = tmp_buffer->Motor_joint[2].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[3].Position = tmp_buffer->Motor_joint[3].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[0].Position = tmp_buffer->Motor_wheel[0].Position;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[1].Position = tmp_buffer->Motor_wheel[1].Position;

            robot.mc02_SerialPort.Rx_Data.Motor_joint[0].omega = tmp_buffer->Motor_joint[0].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[1].omega = tmp_buffer->Motor_joint[1].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[2].omega = tmp_buffer->Motor_joint[2].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_joint[3].omega = tmp_buffer->Motor_joint[3].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[0].omega = tmp_buffer->Motor_wheel[0].omega;
            robot.mc02_SerialPort.Rx_Data.Motor_wheel[1].omega = tmp_buffer->Motor_wheel[1].omega;

            robot.mc02_SerialPort.Rx_Data.roll = tmp_buffer->roll;
            robot.mc02_SerialPort.Rx_Data.pitch = tmp_buffer->pitch;
            robot.mc02_SerialPort.Rx_Data.yaw = tmp_buffer->yaw;

            // robot.mc02_SerialPort.Rx_Data.current[0] = tmp_buffer->current[0];
            // robot.mc02_SerialPort.Rx_Data.current[1] = tmp_buffer->current[1];

            robot.mc02_SerialPort.Rx_Data.motor_yaw_angle = tmp_buffer->motor_yaw_angle;
            robot.mc02_SerialPort.Rx_Data.key = median_filter(tmp_buffer->key, rc_buffer[4], 19);
            
        }
    }
    else
    {
        std::cout<<"CRC Filed"<<std::endl;
    }
}

void mc02_send_data()
{
    auto* tmp_buffer = reinterpret_cast<mc_02_Tx_data*>(robot.mc02_SerialPort.Tx_buffer);

    tmp_buffer->header = 0xA5;

    tmp_buffer->joint_torque_set[0] = robot.Chassis.left_leg.Get_torque1()*1.0;
    tmp_buffer->joint_torque_set[1] = robot.Chassis.left_leg.Get_torque2()*1.0;
    tmp_buffer->joint_torque_set[2] = -robot.Chassis.right_leg.Get_torque1()*1.0;
    tmp_buffer->joint_torque_set[3] = -robot.Chassis.right_leg.Get_torque2()*1.0;
    tmp_buffer->wheel_torque_set[0] = robot.Chassis.Get_T_L()*1.0;
    tmp_buffer->wheel_torque_set[1] = -robot.Chassis.Get_T_R()*1.0;
    tmp_buffer->spin_flag = static_cast<uint8_t> (robot.RC.spin);
    // tmp_buffer->wheel_torque_set[0] = 0.5;
    // tmp_buffer->wheel_torque_set[1] = 0.5;


    append_CRC16_check_sum(robot.mc02_SerialPort.Tx_buffer, sizeof(mc_02_Tx_data) + 2);

    if (robot.mc02_SerialPort.usb.is_connected())
    {
        robot.mc02_SerialPort.usb.send(robot.mc02_SerialPort.Tx_buffer, sizeof(mc_02_Tx_data) + 2);
    }

}

/**
 * @brief 1ms周期回调函数 用于INS、底盘卡尔曼滤波、底盘控制和状态更新
 *        原来的 1ms / 2ms 两个回调合并到同一线程，保证每拍固定按
 *        INS -> 观测 -> 控制 -> 下发 的顺序执行
 */
void TIM_1ms_PeriodElapsedCallback()
{
    // 记录回调起始时间，用于性能测量
    auto start = std::chrono::high_resolution_clock::now();
    {
        // 加锁保护串口接收缓冲区，防止与串口接收中断产生竞争
        std::lock_guard<std::mutex> lock(robot.mc02_SerialPort.rx_mutex);

        robot.INS.INS_Update(robot.mc02_SerialPort.Rx_Data);
        robot.Chassis.Self_Observe();

        robot.FSM_Chassis.TIM_1ms_Calculate_PeriodElapsedCallback();
        robot.Jump_Control();
        robot.UP_staris_Control();
        robot.Chassis.feedback_update();
        robot.Chassis_Control();
        if(robot.Get_jump_flag() == 0)
        {
            robot.Chassis.Ground_Detection();
        }
        Vofa_start();   // 锁内只填数据
    }
    // 发送MC02串口数据
    mc02_send_data();

    // Vofa 发送放在锁外，网络卡顿不影响串口接收
    robot.Vofa_TCP.Start();

    // 计算并输出本轮回调耗时（微秒）
    // auto stop = std::chrono::high_resolution_clock::now();  
    // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(stop - start).count();  
  
    // std::cout << "Elapsed time: " << duration << " us\n"; 

}

/**
 * @brief MPC 周期回调（周期 MPC_CFG::DT = 8 ms）：10 状态全状态线性 MPC
 *        定时器周期与 Robot_MPC::Init() 的 dt 共用 MPC_CFG::DT，保证一致
 *        锁在 MPC_Robot_Calc() 内部（只包数据拷贝），这里不加锁
 */
void TIM_MPC_PeriodElapsedCallback()
{
    robot.Chassis.MPC_Robot_Calc();
}

void Task_Init()
{
    robot.Init();
    // robot.mc02_SerialPort.serial_port_.SetCallbackFunction(mc02_callback);
    robot.mc02_SerialPort.usb.on_data(mc02_callback_usb);

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // timer initialize
    timer_1ms.start(0.001, TIM_1ms_PeriodElapsedCallback);

    timer_mpc.start(MPC_CFG::DT, TIM_MPC_PeriodElapsedCallback);


}

void Vofa_start()
{
    // robot.Vofa_TCP.send_message.v0 = robot.INS.MotionAccel_n[1];
    // robot.Vofa_TCP.send_message.v0 = robot.INS.yaw;
    // robot.Vofa_TCP.send_message.v1 = robot.INS.pitch;
    // robot.Vofa_TCP.send_message.v2 = robot.INS.roll;
    // robot.Vofa_TCP.send_message.v3 = robot.mc02_SerialPort.Rx_Data.motor_yaw_angle;
    // robot.Vofa_TCP.send_message.v4 = robot.Chassis.right_leg.Get_theta();
    // robot.Vofa_TCP.send_message.v5 = robot.Chassis.left_leg.Get_theta();
    // robot.Vofa_TCP.send_message.v6 = robot.FSM_Chassis.Get_Now_Status_Serial();
    // robot.Vofa_TCP.send_message.v7 = robot.RC.axis[2];
    // robot.Vofa_TCP.send_message.v8 = robot.Get_Target_height();
    // robot.Vofa_TCP.send_message.v9 = robot.Chassis.left_leg.Get_L0();
    // robot.Vofa_TCP.send_message.v10 = robot.Chassis.right_leg.Get_L0();
    // robot.Vofa_TCP.send_message.v11 = robot.Chassis.left_leg.Get_torque1();
    // robot.Vofa_TCP.send_message.v12 = robot.Chassis.Get_Heigh();
    // robot.Vofa_TCP.send_message.v13 = robot.Chassis.left_leg.Get_Fn();
    // robot.Vofa_TCP.send_message.v14 = robot.Chassis.right_leg.Get_Fn();
    // robot.Vofa_TCP.send_message.v15 = robot.Chassis.Get_above_flag_r();
    // robot.Vofa_TCP.send_message.v16 = robot.mc02_SerialPort.Rx_Data.Motor_joint[0].Position;
    // robot.Vofa_TCP.send_message.v17 = robot.mc02_SerialPort.Rx_Data.Motor_joint[1].Position;
    // robot.Vofa_TCP.send_message.v18 = robot.mc02_SerialPort.Rx_Data.Motor_joint[2].Position;
    // robot.Vofa_TCP.send_message.v19 = robot.mc02_SerialPort.Rx_Data.Motor_joint[3].Position;
   
    // robot.Vofa_TCP.send_message.v0 = robot.INS.yaw;
    // robot.Vofa_TCP.send_message.v1 = robot.INS.pitch;
    // robot.Vofa_TCP.send_message.v2 = robot.INS.roll;
    // robot.Vofa_TCP.send_message.v3 = robot.INS.gyro[0];//dpitch
    // robot.Vofa_TCP.send_message.v4 = robot.INS.gyro[2];//dyaw
    // robot.Vofa_TCP.send_message.v5 = robot.INS.gyro[1];//droll

    // robot.Vofa_TCP.send_message.v0 = robot.mc02_SerialPort.Rx_Data.Motor_joint[1].Position + 3.1415; //left_phi1
    // robot.Vofa_TCP.send_message.v1 = robot.mc02_SerialPort.Rx_Data.Motor_joint[0].Position; //left_phi4
    // robot.Vofa_TCP.send_message.v2 = 3.1415 - robot.mc02_SerialPort.Rx_Data.Motor_joint[2].Position; //right_phi1
    // robot.Vofa_TCP.send_message.v3 = -robot.mc02_SerialPort.Rx_Data.Motor_joint[3].Position;//right_phi4
    // robot.Vofa_TCP.send_message.v4 = robot.mc02_SerialPort.Rx_Data.Motor_joint[0].omega; // left_dphi4
    // robot.Vofa_TCP.send_message.v5 = robot.mc02_SerialPort.Rx_Data.Motor_joint[1].omega; // left_dphi1
    // robot.Vofa_TCP.send_message.v6 = -robot.mc02_SerialPort.Rx_Data.Motor_joint[2].omega; // right_dphi1
    // robot.Vofa_TCP.send_message.v7 = -robot.mc02_SerialPort.Rx_Data.Motor_joint[3].omega; // right_dphi4

    // robot.Vofa_TCP.send_message.v0 = robot.Chassis.left_leg.Get_theta();
    // robot.Vofa_TCP.send_message.v1 = robot.Chassis.right_leg.Get_theta();

    // robot.Vofa_TCP.send_message.v0 = robot.mc02_SerialPort.Rx_Data.Motor_wheel[0].omega; //left
    // robot.Vofa_TCP.send_message.v1 = robot.mc02_SerialPort.Rx_Data.Motor_wheel[1].omega; //left

    // robot.Vofa_TCP.send_message.v0 = robot.Chassis.left_leg.Get_torque1();  //joint_torque_set[0]
    // robot.Vofa_TCP.send_message.v1 = robot.Chassis.left_leg.Get_torque2();  //joint_torque_set[1]
    // robot.Vofa_TCP.send_message.v2 = -robot.Chassis.right_leg.Get_torque1(); //joint_torque_set[2]
    // robot.Vofa_TCP.send_message.v3 = -robot.Chassis.right_leg.Get_torque2(); //joint_torque_set[3]
    // robot.Vofa_TCP.send_message.v4 = robot.Chassis.Get_T_L();  //wheel_torque_set[0]
    // robot.Vofa_TCP.send_message.v5 = -robot.Chassis.Get_T_R(); //wheel_torque_set[1]

    // robot.Vofa_TCP.send_message.v0 = robot.Chassis.left_leg.Get_L0();
    // robot.Vofa_TCP.send_message.v1 = robot.Chassis.right_leg.Get_L0();
    // robot.Vofa_TCP.send_message.v2 = robot.Chassis.right_leg.Get_theta();
    // robot.Vofa_TCP.send_message.v3 = robot.Chassis.left_leg.Get_theta();

    // robot.Vofa_TCP.send_message.v6 = robot.Chassis.left_leg.Get_Tp();
    // robot.Vofa_TCP.send_message.v7 = robot.Chassis.right_leg.Get_Tp();
    // robot.Vofa_TCP.send_message.v8 = robot.Chassis.left_leg.Get_F0();
    // robot.Vofa_TCP.send_message.v9 = robot.Chassis.right_leg.Get_F0();
    // robot.Vofa_TCP.send_message.v10 = robot.Chassis.left_leg.Get_theta();
    // robot.Vofa_TCP.send_message.v11 = robot.Chassis.right_leg.Get_theta();
    // robot.Vofa_TCP.send_message.v12 = robot.Chassis.MPC_body.u_out(0);
    // robot.Vofa_TCP.send_message.v13 = robot.Chassis.MPC_body.u_out(1);
    // robot.Vofa_TCP.send_message.v14 = robot.Chassis.PID_tp_omega.Get_Out();

    // robot.Vofa_TCP.send_message.v0  = robot.Chassis.Get_average_speed();   // z(0) 轮子说的
    // // robot.Vofa_TCP.send_message.v1  = robot.Chassis.Get_v_filter();           // z(1) 加速度说的
    // robot.Vofa_TCP.send_message.v2 = robot.INS.MotionAccel_b[1];
    //robot.Vofa_TCP.send_message.v3 = robot.mc02_SerialPort.Rx_Data.motionAccel_b[1];
    // robot.Vofa_TCP.send_message.v4 = robot.Chassis.Get_a_filter();

    // robot.Vofa_TCP.send_message.v0  = robot.Chassis.lqr_term[0];   // err0 * K0
    // robot.Vofa_TCP.send_message.v1  = robot.Chassis.lqr_term[1];   // Max(err1*K1, 16)
    // robot.Vofa_TCP.send_message.v2  = robot.Chassis.lqr_term[2];   // -Max(err2*K2, 15)
    // robot.Vofa_TCP.send_message.v3  = robot.Chassis.lqr_term[3];   // err3 * K3
    // robot.Vofa_TCP.send_message.v4 = robot.Chassis.lqr_term[4];   // err4 * K4
    // robot.Vofa_TCP.send_message.v5 = robot.Chassis.lqr_term[5];   // err5 * K5
    // robot.Vofa_TCP.send_message.v6 = robot.Chassis.lqr_term[6];   // err6 * K6
    // robot.Vofa_TCP.send_message.v7 = robot.Chassis.lqr_term[7];   // err7 * K7
    // robot.Vofa_TCP.send_message.v8 = robot.Chassis.lqr_term[8];   // err8 * K8
    // robot.Vofa_TCP.send_message.v9 = robot.Chassis.lqr_term[9];   // err9 * K9

    // robot.Vofa_TCP.send_message.v0 = robot.Chassis.Get_T_mpc(0);
    // robot.Vofa_TCP.send_message.v1 = robot.Chassis.Get_T_mpc(1);
    // robot.Vofa_TCP.send_message.v2 = robot.Chassis.Get_T_mpc(2);
    // robot.Vofa_TCP.send_message.v3 = robot.Chassis.Get_T_mpc(3);
    // robot.Vofa_TCP.send_message.v4 = robot.Chassis.mpc_robot->StepDelta(0);
    // robot.Vofa_TCP.send_message.v5 = robot.Chassis.mpc_robot->StepDelta(1);
    // robot.Vofa_TCP.send_message.v6 = robot.Chassis.mpc_robot->StepDelta(2);
    // robot.Vofa_TCP.send_message.v7 = robot.Chassis.mpc_robot->StepDelta(3);

    // robot.Vofa_TCP.send_message.v8 = robot.Chassis.Get_mpc_ok()   ? 1.0f : 0.0f;
    // robot.Vofa_TCP.send_message.v9 = robot.Chassis.Get_mpc_used() ? 1.0f : 0.0f;
    // robot.Vofa_TCP.send_message.v10 = robot.Chassis.Get_mpc_rebuild_ok() ? 1.0f : 0.0f;
    // robot.Vofa_TCP.send_message.v11 = robot.Chassis.Get_mpc_riccati_ok() ? 1.0f : 0.0f;

    // ===== 10 状态 MPC 上电调试：支持力极性 / 动态力矩边界 / MPC 输出 / 软约束 =====
    // 摩擦约束已删除，支持力估计 Get_mpc_N_est 不再存在
    // // 支持力估计：站稳时两条腿都应为正，约 +180~220 N；为负说明极性反了，FRIC_BOUND_ON 必须先关
    // robot.Vofa_TCP.send_message.v0  = robot.Chassis.Get_mpc_N_est(0);   // 左腿 N [N]
    // robot.Vofa_TCP.send_message.v1  = robot.Chassis.Get_mpc_N_est(1);   // 右腿 N [N]
    // MPC 输出力矩，和 v2~v5 放同一张图看是否贴边
    // ===== 【已停用，保留备查】10 状态 MPC 力矩 / 求解状态 =====
    // robot.Vofa_TCP.send_message.v2  = robot.Chassis.Get_T_mpc(0);       // T_wl
    // robot.Vofa_TCP.send_message.v3  = robot.Chassis.Get_T_mpc(1);       // T_wr
    // robot.Vofa_TCP.send_message.v4  = robot.Chassis.Get_T_mpc(2);       // T_bl
    // robot.Vofa_TCP.send_message.v5  = robot.Chassis.Get_T_mpc(3);       // T_br
    // // 求解状态：used=0 表示本拍退回了 LQR；迭代数偏大（几十以上）对应求解耗时尖峰
    // robot.Vofa_TCP.send_message.v6 = robot.Chassis.Get_mpc_used() ? 1.0f : 0.0f;
    // robot.Vofa_TCP.send_message.v7 = static_cast<float>(robot.Chassis.mpc_robot->Iterations());
    // // 跟随云台模式下 QP 失败的累计次数，切换底盘模式时清零
    // robot.Vofa_TCP.send_message.v8 = static_cast<float>(robot.Chassis.Get_mpc_fail_count());

    // ===== 4 维 MPC 高度环调试（Follow_Gimbal_Control 正常行驶模式）=====
    // 看四条曲线的相对关系：
    //   v0(目标) 台阶 -> v1(规划) 平滑 -> v2(实际) 应贴着 v1 走
    //   v3/v4 是 MPC 输出，若频繁贴 ±150 说明饱和，必须继续放慢 v1 的规划时长
    //   v5/v6 左右腿长，差得太多说明横滚在抢高度
    robot.Vofa_TCP.send_message.v0 = robot.Get_Target_height();          // 摇杆原始目标 [m]
    robot.Vofa_TCP.send_message.v1 = robot.Chassis.current_ref_height;   // 规划器输出的平滑参考 [m]
    robot.Vofa_TCP.send_message.v2 = robot.Chassis.Get_Heigh();          // 实际平均腿长 [m]
    robot.Vofa_TCP.send_message.v3 = robot.Chassis.MPC_body.u_out(0);    // 左腿力修正 [N]
    robot.Vofa_TCP.send_message.v4 = robot.Chassis.MPC_body.u_out(1);    // 右腿力修正 [N]
    robot.Vofa_TCP.send_message.v5 = robot.Chassis.left_leg.Get_L0();    // 左腿长 [m]
    robot.Vofa_TCP.send_message.v6 = robot.Chassis.right_leg.Get_L0();   // 右腿长 [m]
    robot.Vofa_TCP.send_message.v7 = robot.Chassis.left_leg.Get_F0();    // 左腿实际下发力 [N]
    robot.Vofa_TCP.send_message.v8 = robot.Chassis.Get_mpc_used() ? 1.0f : 0.0f;   // 10 状态 MPC 是否接管
    robot.Vofa_TCP.send_message.v9 = robot.Chassis.MPC_body.RiccatiOK() ? 1.0f : 0.0f;  // 终端代价 F 是否正常
    robot.Vofa_TCP.send_message.v10 = robot.Chassis.Get_dHeigh();        // 高度变化率 dH [m/s]（已去滤波，看噪声大小）
    robot.Vofa_TCP.send_message.v11 = robot.Chassis.Get_Height_I();      // 高度环积分项 u_I [N]（看它收敛到多少）

    // // 动态力矩边界：轮通道上下界对称，只看上界；髋通道随 F0 / trim 不对称，上下界都看
    // robot.Vofa_TCP.send_message.v0  = robot.Chassis.Get_mpc_u_hi(0);    // T_wl 上界（≈ μ·N·R_w）
    // robot.Vofa_TCP.send_message.v1  = robot.Chassis.Get_mpc_u_hi(1);    // T_wr 上界
    // robot.Vofa_TCP.send_message.v2  = robot.Chassis.Get_mpc_u_lo(2);    // T_bl 下界
    // robot.Vofa_TCP.send_message.v3  = robot.Chassis.Get_mpc_u_hi(2);    // T_bl 上界
    // robot.Vofa_TCP.send_message.v4  = robot.Chassis.Get_mpc_u_lo(3);    // T_br 下界
    // robot.Vofa_TCP.send_message.v5  = robot.Chassis.Get_mpc_u_hi(3);    // T_br 上界
}

float get_mahony_pitch()
{
    return robot.mc02_SerialPort.Rx_Data.pitch;
}

float get_mahony_yaw()
{
    return robot.mc02_SerialPort.Rx_Data.yaw;
}