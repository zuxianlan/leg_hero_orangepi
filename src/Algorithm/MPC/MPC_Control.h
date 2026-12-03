/**
  ******************************************************************************
  * @file           : MPC_Control.h
  * @author         : gagami
  * @brief          : None
  * @attention      : None
  * @date           : 2025/9/17
  ******************************************************************************
  */
#ifndef MPC_CONTROL_H
#define MPC_CONTROL_H
/* Includes ------------------------------------------------------------------*/
#include <Eigen/Dense>
#include <qpOASES.hpp>
#include <chrono>
/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/

/* Function Declaration ------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/

class MPC_Controller
{
public:
    Eigen::VectorXd x;
    Eigen::VectorXd x_ref;
    Eigen::MatrixXd u_out;

    Eigen::MatrixXd A;      // 4x4 原始离散模型
    Eigen::MatrixXd B;      // 4x2
    Eigen::MatrixXd Q;      // 4x4 状态权重
    Eigen::MatrixXd R;      // 2x2 控制量（绝对值）权重
    Eigen::MatrixXd Rd;     // 2x2 控制量变化率 Δu 权重（每步 = dt_mpc）★高频增益旋钮
    Eigen::MatrixXd F;      // 6x6 增广系统 [x; u_prev] 的终端代价（= 增广 Riccati 解）
    Eigen::MatrixXd Q_bar;  // 增广状态权重 blkdiag(Qa,...,Qa,F)，Qa = blkdiag(Q, R)
    Eigen::MatrixXd R_bar;  // blkdiag(Rd,...,Rd)

    Eigen::VectorXd u_min;
    Eigen::VectorXd u_max;

    Eigen::VectorXd x_min;
    Eigen::VectorXd x_max;

    MPC_Controller(int n, int p, int y, int N);
    void MPC_Init();

    void Set_x(const Eigen::VectorXd& x_);

    void BuildPredictionMatrices();

    void BuildHessianMatrices();

    void BuildGradientVector();

    void BuildConstraintBounds();

    void MPC_Calculate();

    // 每拍写入当前腿长（A/B/H 随腿长重建）
    void Set_Leg_Length(double L_l, double L_r);

    // 状态突变（倒地自起收腿 / 刚切入正常行驶）后调用：
    // 清掉 QP 工作集和时间限速，下次 MPC_Calculate 会按当前腿长重建并重新 init
    void Reset();

    // Riccati（终端代价 F）是否正常收敛
    bool RiccatiOK() const { return riccati_ok_; }

private:
    int n; 
    int p; 
    int y;
    int N;
    int na;                 // 增广状态维度 = n + p（[x; u_prev]）
    int is_initialized;
    int solver_iterations{};

    qpOASES::SQProblem qp;
    qpOASES::returnValue solver_status;

    // 增广系统 z=[x; u_prev]，输入 Δu：Z = M*z0 + C*ΔU
    Eigen::MatrixXd M;      // (N+1)na x na
    Eigen::MatrixXd C;      // (N+1)na x Np

    // QP 决策变量仍是绝对控制量 U（只有上下界约束），ΔU = D*U - E*u_prev
    //   g = GtQ*(M*z0 - Z_ref) - GuE*u_prev
    Eigen::MatrixXd GtQ;    // Np x (N+1)na：D' C' Q_bar
    Eigen::MatrixXd GuE;    // Np x p      ：D' Hd E
    Eigen::VectorXd z0;     // na：[x; u_prev]
    Eigen::VectorXd z_ref;  // (N+1)na：[x_ref_k; 0]

    Eigen::MatrixXd H; 
    Eigen::VectorXd g; 
    // Δu 硬约束矩阵 |u_k - u_{k-1}| <= du（行优先，qpOASES 要行优先存储）
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A_mat;
    Eigen::VectorXd lb;
    Eigen::VectorXd ub;
    Eigen::VectorXd lba;    // 本实现里 Δu 行只用上界（lba = -1e20）
    Eigen::VectorXd uba;
    Eigen::VectorXd du;     // 每步允许的力矩变化量 [N]（= dt_mpc 内的 Δu 上限）

    Eigen::VectorXd last_control;   // 上一拍实际输出的 u0（= u_prev，不含 Chassis 里的 u_I_height）

    // ===== 4 维模型参数（来自 HerKules_VOCAL_SJ_LQR_v5_14dim.m 的 Step 1.5）=====
    float dt_mpc = 0.002f;      // 离散步长 [s]，必须与实际求解周期一致
    float I_roll = 0.9f;        // 机体绕自身质心的横滚转动惯量 [kg m^2]  ★未实测，待标定
    float R_leg  = 0.22f;       // 左右腿受力线横向间距/2（横滚力臂）[m]
    float d_l    = 4.0f;        // 单腿沿腿方向等效粘性阻尼 [N s/m]      ★未辨识
    float l_c    = 0.037f;      // 机体质心到腿部关节中心点距离 [m]
    float m_b    = 25.542f;     // 机体质量 [kg]
    float m_l    = 2.6183599f;  // 单腿质量 [kg]
    float g_n    = 9.81f;       // 重力加速度 [m/s^2]

    double leg_l_ = 0.18, leg_r_ = 0.18;    // 外部每拍写入的当前腿长
    double model_l_ = 0.0, model_r_ = 0.0;  // 当前模型所用腿长
    bool   model_ready_ = false;            // 模型是否已建立
    bool   riccati_ok_  = false;            // F=Riccati 解是否收敛
    Eigen::MatrixXd P_riccati_;             // 上次解出的增广 Riccati 解 6x6（热启动用）
    bool   solved_once_ = false;            // 是否已经求解过至少一次
    std::chrono::steady_clock::time_point last_solve_{};   // 上次求解时刻（按模型周期限速）
    std::chrono::steady_clock::time_point last_rebuild_{}; // 上次模型重建时刻（最小重建间隔用）

    // 由腿长重建 4 维模型（14 维 Step 1.5 的横滚/高度块）+ 离散化 + M/C/H
    void UpdateModel(double L_l, double L_r);

    void initialize_qp();
};

#endif //MPC_CONTROL_H
