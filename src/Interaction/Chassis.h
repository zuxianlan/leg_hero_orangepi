/**
  ******************************************************************************
  * @file           : Chassis.h
  * @author         : Chen Haoran
  * @brief          : None
  * @attention      : None
  * @date           : 2025/11/4
  ******************************************************************************
  */
#ifndef WHEEL_LEG_SYS_CHASSIS_H
#define WHEEL_LEG_SYS_CHASSIS_H
/* Includes ------------------------------------------------------------------*/
#include "dm_mc02.h"
#include "INS.h"
#include "MPC_Control.h"
#include "Algorithm/VMC/VMC&LQR_Calc.h"
#include "Algorithm/PID/PID_Control.h"
#include "Algorithm/Slope/slope.h"
#include "Algorithm/LESO/LESO.h"
#include "Robot_MPC.h"          // 10 状态线性 MPC（注意：必须放在 #define N 之前）
#include <memory>
#include <chrono>               // MPC 输出新鲜度时间戳
/* Define --------------------------------------------------------------------*/

#define spring_forceL 0
#define spring_forceR 0

#define N 15    //预测步数
#define WHEEL_BASE          0.25f    
#define SLIP_DVW_THRESHOLD  0.06f    
#define SLIP_DVB_THRESHOLD  1.20f    
#define SLIP_DBY_THRESHOLD  0.90f    
#define SLIP_TORQUE_FACTOR  0.60f    
#define SLIP_RECOVER_RATE   0.05f    

/* Enum ----------------------------------------------------------------------*/
typedef enum
{
    CHASSIS_ZERO_FORCE, 
    CHASSIS_NO_MOVE, 
    CHASSIS_INFANTRY_FOLLOW_GIMBAL_YAW, 
    CHASSIS_NO_FOLLOW_YAW, 
    CHASSIS_INFANTRY_SPIN, 
    CHASSIS_CHECK_IN,
} Enum_chassis_mode;

typedef enum
{
    NORMAL, 
    OVER_TURN, 
    OVER_TURN_UPSIDE1, 
    OVER_TURN_UPSIDE2, 
    OVER_TURNING1, 
    OVER_TURNING2, 
    ABOVE_GROUND, 
} Enum_chassis_fsm_mode;

typedef enum
{
    APPROACH = 0,
    GET_POSITION,
    UP_STARIS_BEND_LEG,
    OVER
} Enum_up_staris_fsm_mode;

/* Variable && Struct --------------------------------------------------------*/

/* Function Declaration ------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/

class class_Chassis
{
public:
    class_INS* INS{};
    mc_02_serial* mc_02{};

    class_vmc_leg left_leg;
    class_vmc_leg right_leg;

    TrajectoryPlanner height_planner;

    Class_PID PID_Omega;
    Class_PID PID_tp;
    Class_PID PID_tp_omega;

    MPC_Controller MPC_body = MPC_Controller(4, 2, 0, N);

    // 10 状态全状态线性 MPC：替代 LQR 输出 T[0..3]（轮矩L/R + 髋矩L/R）
    std::unique_ptr<Robot_MPC> mpc_robot;
    bool mpc_enable = true;      // ★ 调试开关：false = 完全退回原 LQR
    bool mpc_spin_enable = false; // ★ 调试开关：false = 小陀螺时仍用 LQR 小陀螺分支（MPC 小陀螺权重调试期间用来 A/B）
    float mpc_timeout = static_cast<float>(2.0 * MPC_CFG::DT);  // 输出新鲜度上限 [s]：超过 2 个 MPC 周期未更新就退回 LQR

    Enum_chassis_fsm_mode chassis_fsm_mode;
    Enum_up_staris_fsm_mode chassis_up_fsm_mode;


    float current_ref_height = 0;
    float current_ref_dheight = 0;

    void Init();
    void feedback_update();
    void Zero_Force_Control();
    void Follow_Gimbal_Control();
    void Check_in_Control();
    void Control_leg();
    void Control_leg_left(float target);
    void Control_leg_right(float target);
    void UP_Staris_Control_leg();
    void Self_Observe();
    void Ground_Detection();
    void Slip_Detection_And_Suppression();
    void MPC_Body_Calc();
    void LQR_Calc();
    void MPC_Robot_Calc();          // MPC 任务调用（周期 MPC_CFG::DT）：10 状态 MPC 求解一次
    void MPC_Torque_Bound_Update(); // 1 kHz 调用：按当前腿部状态算 MPC 的动态力矩边界

    inline void Set_Target_X(float __Target_X)                         { Target_X = __Target_X; }
    inline void Set_Target_Velocity(float __Target_Velocity)           { Target_Velocity = __Target_Velocity; }
    inline void Set_Target_height(float __Target_height)               { Target_height = __Target_height; }
    inline void Set_Target_dheight(float __Target_dheight)             { Target_dheight = __Target_dheight; }
    inline void Set_Target_left_f0(float __Target_left_f0)             { Target_left_f0 = __Target_left_f0; }
    inline void Set_Target_right_f0(float __Target_right_f0)           { Target_right_f0 = __Target_right_f0; }
    inline void Set_Target_Yaw(float __Target_Yaw)                     { Target_Yaw = __Target_Yaw; }
    inline void Set_Yaw_Angle(float __Yaw_Angle)                       { Yaw_Angle = __Yaw_Angle; }
    inline void Set_Target_Omega(float __Target_Omega)                 { Target_Omega = __Target_Omega; }
    inline void Set_Target_Roll(float __Target_Roll)                   { Target_Roll = __Target_Roll; }
    inline void Set_Target_Theta(float __Target_Theta)                 { Target_Theta = __Target_Theta; }
    inline void Set_Target_Pitch(float __Target_Pitch)                 { Target_Pitch = __Target_Pitch; }
    inline void Set_Spin_Mode(bool __spin_mode)                        { spin_mode = __spin_mode; }
    inline void Set_last_Target_leg(float __last_Target_leg)           { last_Target_leg = __last_Target_leg; }
    inline void Set_Velocity_filter(float __Velocity_filter)           { Velocity_filter = __Velocity_filter; }
    inline void Set_T_L(float __T_L)                                   { T_L = __T_L; }
    inline void Set_T_R(float __T_R)                                   { T_R = __T_R; }
    inline void Set_above_flag_l(bool __above_flag_l)                  { above_flag_l = __above_flag_l; }
    inline void Set_above_flag_r(bool __above_flag_r)                  { above_flag_r = __above_flag_r; }
    inline void Set_Jump_force(float __Jump_force)                     { Jump_force = __Jump_force; }
    inline void Set_FSM_mod(Enum_chassis_fsm_mode __mod)               { chassis_fsm_mode = __mod; }
    inline void Set_UP_FSM_mod(Enum_up_staris_fsm_mode __mod)          { chassis_up_fsm_mode = __mod; }
    inline float Get_Velocity_filter()                                 { return Velocity_filter; }
    inline float Get_X_filter()                                        { return X_filter; }
    inline float Get_T_L()                                             { return T_L; }
    inline float Get_Tp_L()                                            { return Tp_L; }
    inline float Get_T_R()                                             { return T_R; }
    inline float Get_Tp_R()                                            { return Tp_R; }
    inline bool Get_above_flag_l()                                     { return above_flag_l; }
    inline bool Get_above_flag_r()                                     { return above_flag_r; }
    inline float Get_Heigh()                                           { return Now_height; }
    inline float Get_dHeigh()                                          { return Now_dheight; }   // 高度变化率 [m/s]（未滤波，遥测用）
    inline float Get_Height_I()                                        { return u_I_height; }    // 高度环积分项 [N]（遥测用）
    inline float Get_average_speed()                                   { return average_speed; }
    inline bool  Get_slip_active()                                     { return slip_active; }
    inline float Get_v_filter()                                        { return kf.x_hat(0); }
    inline float Get_a_filter()                                        { return kf.x_hat(1); } 

    /**
     * @brief MPC 输出是否仍可用：输出有效（QP 解或可信的 Fallback）**且** 距今不超过 mpc_timeout。
     */
    inline bool MPC_Output_Fresh() const
    {
        if (!mpc_valid) { return false; }
        const std::chrono::duration<double> d =
                std::chrono::steady_clock::now() - mpc_stamp;
        return d.count() <= static_cast<double>(mpc_timeout);
    }

    float ll,rr = 0;
    float lqr_term[10] = {};
    float T_lqr[4] = {};          // LQR 本拍四通道结果（已含打滑缩放），仅调试用
    inline float Get_T_mpc(int i) const { return T_mpc[i]; }  
    inline bool  Get_mpc_ok()   const { return mpc_ok; }       // QP 本拍是否解成功
    inline bool  Get_mpc_used() const { return mpc_applied; }  // 本拍是否真的用了 MPC
    inline bool  Get_mpc_rebuild_ok() const { return mpc_robot && mpc_robot->RebuildOK(); }
    inline bool  Get_mpc_riccati_ok() const { return mpc_robot && mpc_robot->RiccatiOK(); }
    inline float Get_mpc_u_lo(int i) const  { return mpc_u_lo[i]; }   // MPC 动态力矩下界 [Nm]
    inline float Get_mpc_u_hi(int i) const  { return mpc_u_hi[i]; }   // MPC 动态力矩上界 [Nm]
    inline uint32_t Get_mpc_fail_count() const { return mpc_fail_count; }   // 计数开启以来 QP 求解失败的次数
    // 以下两个必须在 rx_mutex 锁内调用（1 ms 回调里调即可），与 MPC 线程的累加互斥
    inline void Set_mpc_fail_count_on(bool on) { mpc_fail_count_on = on; }
    inline void Reset_mpc_fail_count()         { mpc_fail_count = 0; }

private:
    KalmanFilter kf = KalmanFilter(2,2,0,nullptr,nullptr,nullptr,nullptr,nullptr);

    float Fitting_K[4][10] = {};
    float err[10] = {};

    float spring_forcel = 0;
    float spring_forcer = 0;

    float Target_X = 0;
    float Target_Velocity = 0;
    float Target_height = 0;
    float Target_dheight = 0;
    float Target_left_f0 = 0;
    float Target_right_f0 = 0;
    float Target_Yaw = 0;
    float Target_Omega = 0;
    float Target_Roll = 0;
    float Target_Theta = 0;
    float Target_Pitch = 0.0f;
    float last_Target_leg = 0;
    float last_Target_X = 0;
    float Yaw_Angle = 0;

    float roll = 0;
    float pitch = 0;
    float yaw = 0;

    float Now_height = 0;
    float Now_dheight = 0;        // 高度变化率 [m/s]，直接用实测（已去掉 20Hz 低通）
    float roll_f  = 0;            // 给 MPC 用的 roll（已去掉 20Hz 低通，= INS->roll）
    float droll_f = 0;            // 给 MPC 用的 droll（已去掉 20Hz 低通，= INS->gyro[1]）

    // ===== 4 维 MPC 高度环积分项：消除前馈残差/摩擦造成的静差 =====
    //   只在 MPC_Body_Calc（1 kHz，固定 dt=1ms）里更新；不放进 MPC_Calculate（那里被限速，dt 会抖）
    //   Ki = K_h·ω_I，ω_I ≈ ω_h/3；Q_h=2e7/sv=1 时 K_h≈990 N/m、ω_h≈7.4 rad/s
    //   仿真：40 N 偏置约 0.6 s 抹平，超调 <1 cm；ω_I 超过 ω_h/2 会大幅超调
    float u_I_height      = 0.0f;     // 左右腿共模力修正 [N]（左腿 +，右腿 −）
    float u_I_height_ki   = 2500.0f;  // 积分增益 [N/(m·s)]
    float u_I_height_lim  = 40.0f;    // 积分项限幅 [N]，只需补残差

    float Velocity_filter = 0; 
    float X_filter = 0; 

    float total_yaw = 0;
    float theta_err = 0; 
    float dtheta_err = 0; 

    float Yaw_turn_T = 0;
    float roll_f0 = 0; 
    float leg_tp = 0; 

    float T[4] = {};
    float T_mpc[4] = {};         // MPC 输出：[T_wl, T_wr, T_bl, T_br]
    bool  mpc_ok = false;        // QP 本周期是否求解成功（遥测用；false 时 T_mpc 可能是 Fallback）
    bool  mpc_valid = false;     // T_mpc 能否下发：QP 成功，或 QP 失败但 Fallback 可信
    bool  mpc_applied = false;   // 本拍是否真的采用 MPC 结果
    std::chrono::steady_clock::time_point mpc_stamp{};   // 最后一次 MPC 求解完成的时刻
    float mpc_u_hist[4] = {};    // 上一拍实际生效的通道命令（MPC 决策变量量纲）
    // MPC 动态力矩边界（1 kHz 侧低通后写入，MPC 线程在锁内拷走），初值为静态盒
    float mpc_u_lo[4] = {static_cast<float>(MPC_CFG::U_MIN[0]), static_cast<float>(MPC_CFG::U_MIN[1]),
                         static_cast<float>(MPC_CFG::U_MIN[2]), static_cast<float>(MPC_CFG::U_MIN[3])};
    float mpc_u_hi[4] = {static_cast<float>(MPC_CFG::U_MAX[0]), static_cast<float>(MPC_CFG::U_MAX[1]),
                         static_cast<float>(MPC_CFG::U_MAX[2]), static_cast<float>(MPC_CFG::U_MAX[3])};
    bool     mpc_fail_count_on = false;   // 是否累计 QP 失败次数（由 Robot 按底盘模式设置）
    uint32_t mpc_fail_count = 0;          // QP 求解失败次数（调试用）

    // 记录本拍实际生效的通道命令，供下一拍 Δu 约束当起点
    inline void Record_MPC_History(float wl, float wr, float hl, float hr)
    {
        mpc_u_hist[0] = wl; mpc_u_hist[1] = wr;
        mpc_u_hist[2] = hl; mpc_u_hist[3] = hr;
    }
    float T_L = 0, T_R = 0;
    float Tp_L = 0, Tp_R = 0;

    float M = 50;
    float Jump_force = 0;
    float F_mc = 0;

    bool above_flag_l = false;
    bool above_flag_r = false;
    bool stop_flag = true;
    bool last_stop_flag = true;
    bool spin_mode = false;

    float last_Target_height = 0.0f;


    float dt = 0.002;
    float dt_mpc = 0.002;

    float last_wheel_omega_l = 0.0f;
    float last_wheel_omega_r = 0.0f;
    float slip_factor_l = 1.0f;
    float slip_factor_r = 1.0f;

    float v_wheel_l = 0, v_wheel_r = 0;        
    float last_v_wheel_l = 0, last_v_wheel_r = 0;
    float dv_wheel[2] = {0, 0};                
    float wheel_aver[2][4] = {};              
    float f_dv_wheel[2] = {0, 0};            
    float dv_acc = 0;                         
    float average_speed = 0.0f;

    int   stall_cnt  = 0;              
    bool  stalling   = false;
    bool slip_flag[2] = {false, false};        
    bool slip_active = false;                 
    bool last_slip_flag[2] = {false, false};   
};

float Float_Math_Constrain(float *x, float Min, float Max);



#endif //WHEEL_LEG_SYS_CHASSIS_H