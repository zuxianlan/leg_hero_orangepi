/**
  ******************************************************************************
  * @file           : MPC_Control.cpp
  * @author         : gagami
  * @brief          : None
  * @attention      : None
  * @date           : 2025/9/17
  ******************************************************************************
  */

/**
 * ============================================================================
 * 线性 MPC 实现说明（带 Δu 代价的增广形式）
 * ----------------------------------------------------------------------------
 * 1. 离散模型（原始 4 维）
 *      x_{k+1} = A*x_k + B*u_k
 *
 *    增广：z_k = [x_k; u_{k-1}]（6 维），输入 Δu_k = u_k - u_{k-1}
 *      z_{k+1} = Aa*z_k + Ba*Δu_k
 *      Aa = [A  B]     Ba = [B]
 *           [0  I]          [I]
 *
 *    为什么要 Δu：原来的 u = -K x 是纯静态增益，1 Hz 和 50 Hz 的扰动都按同样的
 *    K_h≈990 N/m、K_dh≈157 N·s/m 打到腿力上，激起轮/胎/连杆的高频模态（上下震）。
 *    加 Rd·Δu² 以后控制器自带一个低通（Rd=1e3 时约 8 Hz 滚降），
 *    低频刚度基本不变，30~50 Hz 的增益降到 1/4~1/6。
 *
 * 2. 预测方程
 *      Z = M*z0 + C*ΔU
 *      Z  : (N+1)*na = 96 维     M : 96 x 6     C : 96 x 30
 *
 * 3. 代价函数
 *      J = Σ_{k=0}^{N-1} [ (z_k - zr_k)' Qa (z_k - zr_k) + Δu_k' Rd Δu_k ]
 *          + (z_N - zr_N)' F (z_N - zr_N)
 *      Qa = blkdiag(Q, R)：Q 罚状态误差，R 罚绝对力（与改动前同一组 Q/R）
 *      zr_k = [x_ref_k; 0]
 *      F  = 增广系统 (Aa, Ba, Qa, Rd) 的离散 Riccati 解
 *      => 无约束时与"带 Δu 代价的无穷时域 LQR"完全相同
 *
 * 4. QP 变量仍取绝对控制量 U
 *      ΔU = D*U - E*u_prev
 *        D：块下二对角（对角 I、次对角 -I），E = [I; 0; ...; 0]
 *      min 1/2 U'HU + g'U
 *      s.t. lb <= U <= ub                    （力矩盒 ±150 N）
 *           |D*U - E*u_prev| <= du          （Δu 硬约束，2*N*p 行一般约束）
 *      Hd = C'*Q_bar*C + R_bar               （ΔU 空间的 Hessian）
 *      H  = D'*Hd*D
 *      g  = D'*C'*Q_bar*(M*z0 - Z_ref) - D'*Hd*E*u_prev
 *    H/g 没有乘 2，等价于整个目标函数乘 1/2，最优解不变。
 *
 *    为什么要 Δu 硬约束：Rd 那种"软惩罚"会连小信号一起拖慢；硬约束只在
 *    大误差时生效（u_prev 必在盒内 -> Δu=0 永远可行，不会不可行）。
 *
 * 5. 求解
 *      第一次：qp.init(H, g, A, lb, ub, lbA, ubA, nWSR)
 *      之后：  qp.hotstart(H, g, A, lb, ub, lbA, ubA, nWSR)
 *      然后：  qp.getPrimalSolution(u_out)，u_out 是绝对力序列，接口不变
 *
 * 6. 本项目维度
 *      n=4, p=2, na=6, N=15
 *      M: 96x6, C: 96x30, Q_bar: 96x96, R_bar: 30x30
 *      H: 30x30, g: 30, lb/ub: 30, A_mat: 60x30, lbA/ubA: 60
 * ============================================================================
 */
/* Includes ------------------------------------------------------------------*/
#include "MPC_Control.h"
#include <iostream>
#include <numbers>
#include <algorithm>
#include <cmath>

/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/

/* Function Declaration ------------------------------------------------------*/

/* Function ------------------------------------------------------------------*/

using namespace Eigen;
using namespace qpOASES;


/* ---------------- 腿长数据集（与 HerKules_VOCAL_SJ_LQR_v5_14dim.m 的 Leg_data_l 一致）------- */
namespace {

constexpr int kLegN = 24;

// 终端代价 F 的整体缩放系数（见 UpdateModel 里的 F = F_SCALE · P）
//   1.0 = 原样使用 Riccati 解：F 就是 cost-to-go，u0 ≈ 无穷时域 LQR 增益（ζ≈0.70）
//   <1  = 缩短"等效预测时域"，闭环整体变软（位置/速度/交叉项一起软）
//   >1  = 比 LQR 更激进（终端罚得更重），一直有效，不会饱和
//   注意 1：这是"整体缩放"，不是只压微分项；它不改 Q/R 的比值，只改终端项权重
//   注意 2：实测增益 K ∝ F_SCALE^0.65 左右（L=0.18, Q_h=2e7/ R=10）：
//           F_SCALE  0.2    0.5    1.0    2.0    5.0
//           K_h      270    581    990   1561   2469
//           K_roll  -358   -689  -1056  -1484  -2076
//   ★ 安全下限：F_SCALE 低于 ~0.15 时 K_roll < k_α/0.435 ≈ 244 N/rad，横滚环连"站住"都不够，
//     建议不要低于 0.2。
constexpr double F_SCALE = 1.0;

// 第一列：腿长 L [m]；第二列：轮心到腿质心距离 l_w [m]
constexpr double kLegL[kLegN] = {
    0.1200,0.1317,0.1435,0.1552,0.1670,0.1787,0.1904,0.2022,
    0.2139,0.2257,0.2374,0.2491,0.2609,0.2726,0.2843,0.2961,
    0.3078,0.3196,0.3313,0.3430,0.3548,0.3665,0.3783,0.3900};
constexpr double kLegW[kLegN] = {
    0.10324,0.10653,0.10979,0.11295,0.11662,0.12042,0.12438,0.12851,
    0.13273,0.13732,0.14159,0.14606,0.15072,0.15541,0.16018,0.16505,
    0.17012,0.17493,0.17994,0.18499,0.19014,0.19529,0.20052,0.20576};

inline double LegClamp(double L) { return std::clamp(L, kLegL[0], kLegL[kLegN - 1]); }

inline int LegIndex(double L)
{
    int i = 0;
    while (i < kLegN - 2 && kLegL[i + 1] < L) ++i;
    return i;
}

// l_w(L)：分段线性插值
double LegLw(double L)
{
    L = LegClamp(L);
    const int i = LegIndex(L);
    const double t = (L - kLegL[i]) / (kLegL[i + 1] - kLegL[i]);
    return kLegW[i] + t * (kLegW[i + 1] - kLegW[i]);
}

// lambda = d(l_w)/dL：取当前区间的斜率
double LegLambda(double L)
{
    L = LegClamp(L);
    const int i = LegIndex(L);
    return (kLegW[i + 1] - kLegW[i]) / (kLegL[i + 1] - kLegL[i]);
}

} // namespace


/**
 * @brief 初始化 MPC 模型、权重、约束，并预计算与 x0 无关的矩阵
 *
 * 状态顺序（n=4）：
 *     x(0) = roll
 *     x(1) = roll_rate
 *     x(2) = height
 *     x(3) = height_rate
 *
 * 控制顺序（p=2）：
 *     u(0) = F_left
 *     u(1) = F_right
 *
 * 该函数只应在启动时调用一次（或模型参数变化后重新调用）。
 * 调用后会重建 M/C/H，并把 is_initialized 清 0，
 * 强制下一次 MPC_Calculate() 重新 init QP。
 */
void MPC_Controller::MPC_Init()
{
    //constexpr double kPi = std::numbers::pi;

    // 控制量限幅：左右腿力 ±150
    u_min << -150.0, -150.0;
    u_max <<  150.0,  150.0;

    // 状态限幅：目前只赋值，未加入 QP 约束
    x_min << -std::numbers::pi / 4.0, -0.5, 0.1, -1.0;
    x_max <<  std::numbers::pi / 4.0,  0.5, 0.38, 1.0;

    // 状态权重 Q：roll/height 大，速度项小
    //   h 项：K_h = 0.698·sqrt(Q_h/R)，ω_h = sqrt(K_h/m_eff)
    //   当前 R=1、m_eff≈26.3 kg（m_b 已改成 25.542）：
    //     Q_h 1.0e7 -> K_h 2207 N/m, ω_h 9.2 rad/s, u=±150 的线性区只有 ±6.8 cm
    //                  行程 0.13~0.37 有 24 cm -> 稍大一点的打杆就全程贴 ±150，进"饱和+限速换向"极限环
    //     Q_h 4.0e6 -> K_h 1400 N/m, ω_h 7.3 rad/s, 线性区 ±10.7 cm   ★当前
    //   注意：R 是左右腿共用、同时影响 roll 和 h 两个通道；只想改高度刚度就改 Q_h，不要动 R。
    //   静差靠 Chassis 里的高度环积分项消除，不再靠堆 K_h。
    Q << 1.5e7, 0.0, 0.0, 0.0,
         0.0, 1.0e3, 0.0, 0.0,
         0.0, 0.0, 7.0e6, 0.0,
         0.0, 0.0, 0.0, 1.0e2;

    // 控制权重 R：左右腿力惩罚 ★带宽旋钮
    //   F 改成 Riccati 解以后，同样的 Q 会让增益跳 3~6 倍，所以这里从 0.9 提到 10，
    //   把高度闭环带宽拉回原来的量级（实测 K_h 2267 N/m，ω_n≈7.9 rad/s，ζ≈0.66）。
    //   实车若仍抖 -> R 继续加大（30/60）；若偏软 -> R 减小（3/1）。
    R << 1.0, 0.0,
         0.0, 1.0;

    // 控制量变化率权重 Rd：罚 Δu = u_k − u_{k−1}（每步 = dt_mpc = 2 ms）
    //   现在"大信号不猛打"这件事已经交给 **Δu 硬约束**（见下面 du=15 N/步），
    //   所以 Rd 只保留一小点，用来压残余高频（软低通），不再承担限速职责。
    //   离线计算（R=1 那一档，L=0.18）：
    //     Rd     新增实极点   1Hz        10Hz       30Hz       50Hz
    //     0(纯 LQR) -         988/157    988/157    988/157    988/157
    //     1e2    -157 rad/s   928/152    871/143    624/102    448/73
    //     1e3    -50 rad/s    802/141    567/100    253/45     159/28
    //     1e4    -17 rad/s    562/117    231/48     84/17      51/11
    //   还抖 -> 3e2 / 1e3；响应太肉 -> 0。注意 Rd 与 dt_mpc 绑定，改 dt 要重调。
    Rd << 1.0e2, 0.0,
          0.0, 1.0e2;

    // 终端权重 F（6x6，增广系统）：★不要在这里调★
    //   这里只是占位 blkdiag(Q, R)，UpdateModel 会用增广 Riccati 解覆盖
    F = MatrixXd::Zero(na, na);
    F.block(0, 0, n, n) = Q;
    F.block(n, n, p, p) = R;

    // ===== Δu 硬约束：|u_k − u_{k−1}| <= du（每步 = dt_mpc = 2 ms）=====
    //   作用：给腿力加速度加一个"硬"上限。和 Rd（软惩罚）不同，小信号完全不受影响，
    //         只有大误差时才会顶到这条限制上 —— 这样既不会像 Rd 那样拖慢小信号，
    //         又能保证"打杆时不会一帧之内把 150 N 全打下去"。
    //   15 N / 2 ms = 7.5 kN/s：0→150 N 需要 20 ms，约等于 4 个控制周期。
    du << 15.0, 15.0;
    //   约束矩阵是常量（D 与 −D），只有 k=0 的右端随 last_control 变（见 BuildConstraintBounds）
    {
        A_mat.setZero();
        for (int k = 0; k < N; ++k)
            for (int j = 0; j < p; ++j)
            {
                const int c = k * p + j;
                A_mat(c, c) = 1.0;                       // 行 c       : +u_k − u_{k−1}
                if (k > 0) A_mat(c, c - p) = -1.0;
                A_mat(N * p + c, c) = -1.0;              // 行 Np+c    : −u_k + u_{k−1}
                if (k > 0) A_mat(N * p + c, c - p) = 1.0;
            }
    }

    // 4 维模型（横滚/高度）由腿长决定：先按标称腿长建一次，之后随腿长在线重建
    UpdateModel(0.18, 0.18);
}
/**
 * @brief 构造函数：分配矩阵维度并创建 QP 求解器
 *
 * 构造时 A/B/Q/R/F 还没有赋值，只建立正确维度的零矩阵/单位阵；
 * 真正的模型参数在 MPC_Init() 中设置，并会重新构建 M/C/H。
 *
 * @param n 状态维度（本项目 4）
 * @param p 控制维度（本项目 2）
 * @param y 输出维度（本项目未使用，传 0）
 * @param N 预测步数（本项目 15）
 */
MPC_Controller::MPC_Controller(const int n, const int p, const int y, const int N) : n(n), p(p), y(y), N(N), na(n + p)
{
    // x0：当前状态
    x = VectorXd::Zero(n);
    // 参考轨迹：(N+1) 个 n 维状态
    x_ref = VectorXd::Zero((N + 1) * n);
    // 最优控制序列：N 个 p 维控制
    u_out = VectorXd::Zero(N * p);

    // 维度先建好，具体值在 MPC_Init() 设置
    A = MatrixXd::Identity(n, n);
    B = MatrixXd::Zero(n, p);
    Q = MatrixXd::Zero(n, n);
    R = MatrixXd::Zero(p, p);
    Rd = MatrixXd::Zero(p, p);
    F = MatrixXd::Zero(na, na);
    // 块对角权重矩阵（增广状态）
    Q_bar = MatrixXd::Identity((N + 1) * na, (N + 1) * na);
    R_bar = MatrixXd::Zero(N * p, N * p);

    // 约束向量
    x_min = VectorXd::Zero(n);
    x_max = VectorXd::Zero(n);
    u_min = VectorXd::Zero(p);
    u_max = VectorXd::Zero(p);

    // 预测矩阵（增广系统）
    M = MatrixXd::Zero((N + 1) * na, na);
    C = MatrixXd::Zero((N + 1) * na, N * p);

    // QP 数据
    H = MatrixXd::Zero(N * p, N * p);
    g = VectorXd::Zero(N * p);
    GtQ = MatrixXd::Zero(N * p, (N + 1) * na);
    GuE = MatrixXd::Zero(N * p, p);
    z0 = VectorXd::Zero(na);
    z_ref = VectorXd::Zero((N + 1) * na);
    // 约束数据：lb/ub 是力矩盒；A_mat/lba/uba 是 Δu 硬约束（2*N*p 行）
    A_mat.setZero(2 * N * p, N * p);
    lb = VectorXd::Zero(N * (p));
    ub = VectorXd::Zero(N * (p));
    lba = VectorXd::Zero(2 * N * p);
    uba = VectorXd::Zero(2 * N * p);
    du  = VectorXd::Zero(p);
    last_control = VectorXd::Zero(p);
    // 尚未初始化 QP
    is_initialized = 0;

    // 30 个变量，2*N*p = 60 个一般约束（Δu 的上下界）
    qp = SQProblem(N * p, 2 * N * p);
    Options options;
    // 实时运行可改为 PL_NONE
    options.printLevel = PL_LOW;
    // 初始化成非成功状态
    solver_status = TERMINAL_LIST_ELEMENT;
    // options.setToMPC();

    qp.setOptions(options);

    // 先用默认 A 建一次 M；MPC_Init() 会重建
    BuildPredictionMatrices();
}

/**
 * @brief 设置当前状态 x0
 *
 * 也可以直接给公有成员 x 赋值。
 */
void MPC_Controller::Set_x(const VectorXd& x_)
{
    x = x_;
}

/**
 * @brief 构建增广预测矩阵 M 和 C
 *
 * 增广系统 z=[x; u_prev]，输入 Δu：
 *     Aa = [A B; 0 I]，Ba = [B; I]
 * 预测方程：
 *     Z = M*z0 + C*ΔU
 *     M_i     = Aa^i                      (i=0..N)
 *     C_{i,j} = Aa^(i-j-1) * Ba           (i=1..N, j=0..i-1)
 *
 * 维度：M: (N+1)na x na = 96 x 6，C: (N+1)na x Np = 96 x 30
 * 只与 A/B/N 有关，腿长变化重建模型时调用。
 */
void MPC_Controller::BuildPredictionMatrices()
{
    MatrixXd Aa = MatrixXd::Zero(na, na);
    Aa.block(0, 0, n, n) = A;
    Aa.block(0, n, n, p) = B;
    Aa.block(n, n, p, p).setIdentity();

    MatrixXd Ba = MatrixXd::Zero(na, p);
    Ba.block(0, 0, n, p) = B;
    Ba.block(n, 0, p, p).setIdentity();

    // M 的第 0 块 = I，M_i = Aa * M_{i-1}
    M.block(0, 0, na, na).setIdentity();
    for (int i = 1; i <= N; i++)
    {
        M.block(i * na, 0, na, na) = Aa * M.block((i - 1) * na, 0, na, na);
    }

    // C_{i,j} = Aa^(i-j-1) * Ba = M_{i-j-1} * Ba
    C.setZero();
    for (int i = 1; i <= N; i++)
    {
        for (int j = 0; j < i; j++)
        {
            C.block(i * na, j * p, na, p) = M.block((i - j - 1) * na, 0, na, na) * Ba;
        }
    }
}

/**
 * @brief 构建 Q_bar、R_bar、QP Hessian H，以及梯度用的预存项 GtQ / GuE
 *
 * Q_bar = blkdiag(Qa, ..., Qa, F)，Qa = blkdiag(Q, R)   // 前 N 块 Qa，最后一块终端 F
 * R_bar = blkdiag(Rd, ..., Rd)                          // N 块 Δu 权重
 * Hd    = C' * Q_bar * C + R_bar                        // ΔU 空间
 *
 * 换回绝对量 U：ΔU = D*U - E*u_prev
 *     H   = D' * Hd * D
 *     GtQ = D' * C' * Q_bar
 *     GuE = D' * Hd * E
 * D 是块下二对角（对角 I、次对角 -I），E = [I; 0; ...; 0]。
 * 这里不显式建 D，直接用"相邻块相减"实现 D' 左乘和 D 右乘。
 *
 * H/g 没有乘 2，等价于目标函数整体缩放 1/2，不影响最优解。
 */
void MPC_Controller::BuildHessianMatrices()
{
    MatrixXd Qa = MatrixXd::Zero(na, na);
    Qa.block(0, 0, n, n) = Q;
    Qa.block(n, n, p, p) = R;

    Q_bar.setZero();
    for (int i = 0; i < N; i++)
    {
        Q_bar.block(i * na, i * na, na, na) = Qa;
    }
    Q_bar.block(N * na, N * na, na, na) = F;

    R_bar.setZero();
    for (int i = 0; i < N; i++)
    {
        R_bar.block(i * p, i * p, p, p) = Rd;
    }

    const MatrixXd CtQ = C.transpose() * Q_bar;     // Np x (N+1)na
    const MatrixXd Hd  = CtQ * C + R_bar;           // Np x Np

    // D' * X：第 j 行块 = X_j - X_{j+1}（最后一块 = X_{N-1}）
    auto DtMul = [this](const MatrixXd& X) {
        MatrixXd Y = X;
        for (int j = 0; j < N - 1; j++)
            Y.middleRows(j * p, p) -= X.middleRows((j + 1) * p, p);
        return Y;
    };
    // X * D：第 j 列块 = X_j - X_{j+1}（最后一块 = X_{N-1}）
    auto MulD = [this](const MatrixXd& X) {
        MatrixXd Y = X;
        for (int j = 0; j < N - 1; j++)
            Y.middleCols(j * p, p) -= X.middleCols((j + 1) * p, p);
        return Y;
    };

    H = MulD(DtMul(Hd));
    H = 0.5 * (H + H.transpose());                  // 消掉舍入造成的非对称
    GtQ = DtMul(CtQ);
    GuE = DtMul(Hd.leftCols(p));                    // Hd * E = Hd 的前 p 列
}


/**
 * @brief 构建 QP 梯度 g
 *
 * z0    = [x; u_prev]
 * Z_ref = [x_ref_k; 0]，k=0..N
 * g     = GtQ*(M*z0 - Z_ref) - GuE*u_prev
 *
 * 维度：g = 30 x 1，每个控制周期调用（x0 / x_ref / u_prev 会变）。
 */
void MPC_Controller::BuildGradientVector()
{
    z0.head(n) = x;
    z0.tail(p) = last_control;

    z_ref.setZero();
    for (int i = 0; i <= N; i++)
    {
        z_ref.segment(i * na, n) = x_ref.segment(i * n, n);
    }

    g = GtQ * (M * z0 - z_ref) - GuE * last_control;
}

/**
 * @brief 构建控制量上下界 lb/ub
 *
 * 把 u_min/u_max 重复 N 次，得到 30 维向量：
 *     lb = [u_min; u_min; ...; u_min]
 *     ub = [u_max; u_max; ...; u_max]
 *
 * 当前 QP 没有一般约束，也没有状态约束：
 *     x_min/x_max 虽然设置了，但没有转成 A_mat/lba/uba 加入 QP。
 * 因此这是一个 box-constrained QP（只有上下界）。
 */
void MPC_Controller::BuildConstraintBounds()
{
   
    for (int i = 0; i < N; i++)
    {
        // 重复 N 次 u_min
        lb.segment(i * p, p) = u_min;
        // 重复 N 次 u_max
        ub.segment(i * p, p) = u_max;
    }

    // ---- Δu 硬约束的右端：|u_k − u_{k−1}| <= du ----
    //   行 c        :  u_k − u_{k−1} <= du      (k=0 时 u_{−1} = last_control)
    //   行 Np + c   : −u_k + u_{k−1} <= du
    //   只有 k=0 那一步的右端依赖上一拍输出，其余步骤全是常数 du。
    lba.setConstant(-1.0e20);
    uba.setConstant( 1.0e20);
    for (int k = 0; k < N; ++k)
    {
        for (int j = 0; j < p; ++j)
        {
            const int c = k * p + j;
            const double up = (k == 0) ? last_control(j) : 0.0;
            uba(c)            = du(j) + up;
            uba(N * p + c)    = du(j) - up;
        }
    }
}

/**
 * @brief 第一次初始化 QP（或 hotstart 失败后重新初始化）
 *
 * qp.init 的参数顺序：
 *     H, g, A, lb, ub, lbA, ubA, nWSR
 *
 * 这里：
 *     A    = A_mat    // Δu 硬约束矩阵（2*N*p 行）
 *     lbA  = lba      // Δu 行只用了上界，lbA = -1e20
 *     ubA  = uba
 *     nWSR = 300      // 最大 working set 迭代次数（带一般约束后要放宽）
 *
 * init 会建立初始工作集和矩阵分解；
 * 之后每个周期用 hotstart 复用这些信息。
 */
void MPC_Controller::initialize_qp()
{
    BuildGradientVector();
    BuildConstraintBounds();

    // 最大 working set 迭代次数
    int nWSR = 300;

    solver_status = qp.init(
        H.data(),
        g.data(),
        A_mat.data(),
        lb.data(),
        ub.data(),
        lba.data(),
        uba.data(),
        nWSR);

    // 记录实际迭代次数，便于调试
    solver_iterations = nWSR;

    // 下次可以 hotstart
    is_initialized = 1;
}

/**
 * @brief 每个控制周期调用一次：构建 g、求解 QP、输出 u_out
 *
 * 流程：
 *   1. 更新 g（x0/x_ref 变了）
 *   2. 更新 lb/ub（本项目是常量）
 *   3. 已初始化 -> hotstart；否则 -> init
 *   4. hotstart 失败 -> 重新 init
 *   5. 取最优解到 u_out
 *
 * u_out 是完整的最优控制序列（30 维）：
 *     [u0(0), u0(1), u1(0), u1(1), ..., u14(0), u14(1)]
 * 调用方只应使用前 p 个（u0），然后下一周期重新求解。
 */
/**
 * @brief 由腿长重建 4 维模型（横滚/高度），并重建 M/C/H
 *
 * 公式来源：HerKules_VOCAL_SJ_LQR_v5_14dim.m 的 Step 1.5
 *   先在 q=[l_l;l_r] 下写 M2*ddq + D2*dq + K2*q = [F_l;F_r]，再变换到 [alpha;H]
 *   M2 = 质量阵（机体 + 腿质心竖直动能 + 横滚惯量平行轴项）
 *   D2 = d_l*I（腿轴向粘性阻尼）
 *   K2 = -k_alpha/(4*R_leg^2)*[1 -1; -1 1]（重力负刚度，倒立摆）
 *   A4_pos = -T*M2^-1*K2*T^-1, A4_vel = -T*M2^-1*D2*T^-1, B4_acc = T*M2^-1
 *
 * 状态顺序 [roll, droll, height, dheight]，输入 [F_l, F_r]
 */
void MPC_Controller::UpdateModel(double L_l, double L_r)
{
    const double lwl = LegLw(L_l);
    const double lwr = LegLw(L_r);
    const double lam_l = LegLambda(L_l);
    const double lam_r = LegLambda(L_r);

    // ---- 14 维 Step 1.5：横滚/高度 4 维块 ----
    const double H0 = 0.5 * (L_l + L_r);
    const double I_alpha = I_roll
                         + m_b * (H0 + l_c) * (H0 + l_c)
                         + m_l * (lwl * lwl + lwr * lwr)
                         + m_l * R_leg * R_leg * (lam_l * lam_l + lam_r * lam_r);
    const double k_alpha = m_b * g_n * (H0 + l_c) + m_l * g_n * (lwl + lwr);
    const double M_ha = m_l * R_leg * (lam_r * lam_r - lam_l * lam_l);

    Eigen::Matrix2d J;
    J << 1.0, -1.0,
        -1.0, 1.0;

    Eigen::Matrix2d M2;
    M2 << m_b / 4.0 + m_l * lam_l * lam_l - M_ha / (2.0 * R_leg), m_b / 4.0,
          m_b / 4.0, m_b / 4.0 + m_l * lam_r * lam_r + M_ha / (2.0 * R_leg);
    M2 += (I_alpha / (4.0 * R_leg * R_leg)) * J;

    const Eigen::Matrix2d D2 = d_l * Eigen::Matrix2d::Identity();
    const Eigen::Matrix2d K2 = -(k_alpha / (4.0 * R_leg * R_leg)) * J;

    // [alpha; H] = T_ah * [l_l; l_r]
    Eigen::Matrix2d T_ah;
    T_ah << -1.0 / (2.0 * R_leg), 1.0 / (2.0 * R_leg),
             0.5,                  0.5;

    const Eigen::Matrix2d M2i = M2.inverse();
    const Eigen::Matrix2d T_ahi = T_ah.inverse();

    const Eigen::Matrix2d A4_pos = -T_ah * M2i * K2 * T_ahi;
    const Eigen::Matrix2d A4_vel = -T_ah * M2i * D2 * T_ahi;
    const Eigen::Matrix2d B4_acc =  T_ah * M2i;

    // ---- 连续模型 ----
    Eigen::Matrix4d Ac = Eigen::Matrix4d::Zero();
    Eigen::Matrix<double, 4, 2> Bc = Eigen::Matrix<double, 4, 2>::Zero();

    Ac(0, 1) = 1.0;
    Ac(2, 3) = 1.0;
    Ac(1, 0) = A4_pos(0, 0);  Ac(1, 2) = A4_pos(0, 1);
    Ac(1, 1) = A4_vel(0, 0);  Ac(1, 3) = A4_vel(0, 1);
    Ac(3, 0) = A4_pos(1, 0);  Ac(3, 2) = A4_pos(1, 1);
    Ac(3, 1) = A4_vel(1, 0);  Ac(3, 3) = A4_vel(1, 1);

    Bc(1, 0) = B4_acc(0, 0);  Bc(1, 1) = B4_acc(0, 1);
    Bc(3, 0) = B4_acc(1, 0);  Bc(3, 1) = B4_acc(1, 1);

    // ---- 离散化：二阶 Taylor（与 10 维 MPC 一致）----
    const double dt2 = double(dt_mpc) * double(dt_mpc);
    const double dtd = double(dt_mpc);
    const Eigen::Matrix4d I4 = Eigen::Matrix4d::Identity();
    const Eigen::Matrix4d Ad = I4 + Ac * dtd + 0.5 * Ac * Ac * dt2;
    const Eigen::Matrix<double, 4, 2> Bd =
        (I4 * dtd + 0.5 * Ac * dt2) * Bc;

    A = Ad;
    B = Bd;

    // ---- 终端代价 F：取增广系统的离散 Riccati 解 P（无穷时域最优 cost-to-go）----
    //  增广 z=[x; u_prev]、输入 Δu：Aa=[A B;0 I]，Ba=[B;I]，Qa=blkdiag(Q,R)，Ra=Rd
    //  P = Qa + Aa'PAa - Aa'PBa(Rd + Ba'PBa)^-1 Ba'PAa
    //  作用：
    //    1) 无约束时 MPC 的解 = 带 Δu 代价的无穷时域 LQR，F 不是调参量
    //    2) 闭环阻尼由 Q/R/Rd 决定，不靠终端权重硬撑
    //    3) N 只在约束（±150 N）起作用时才影响结果
    {
        using Mat6  = Eigen::Matrix<double, 6, 6>;
        using Mat62 = Eigen::Matrix<double, 6, 2>;
        using Mat26 = Eigen::Matrix<double, 2, 6>;

        // 全部用固定尺寸矩阵：避免每轮迭代的堆分配
        Mat6 Af = Mat6::Zero();
        Af.block<4, 4>(0, 0) = A;
        Af.block<4, 2>(0, 4) = B;
        Af.block<2, 2>(4, 4).setIdentity();

        Mat62 Bf = Mat62::Zero();
        Bf.block<4, 2>(0, 0) = B;
        Bf.block<2, 2>(4, 0).setIdentity();

        Mat6 Qf = Mat6::Zero();
        Qf.block<4, 4>(0, 0) = Q;
        Qf.block<2, 2>(4, 4) = R;
        const Eigen::Matrix2d Rf = Rd;

        // 用上一次的解热启动（腿长变化很慢，通常几次迭代就够）
        const bool warm = (P_riccati_.rows() == 6);
        Mat6 P = warm ? Mat6(P_riccati_) : Qf;
        double rel = 1.0;

        for (int it = 0; it < (warm ? 80 : 1000); ++it)
        {
            const Mat26 BtP = Bf.transpose() * P;
            const Eigen::Matrix2d S = Rf + BtP * Bf;
            const Mat26 Kk  = S.ldlt().solve(BtP * Af);
            const Mat6  Acl = Af - Bf * Kk;
            const Mat6  Pn  = Qf + Acl.transpose() * P * Acl
                                 + Kk.transpose() * Rf * Kk;

            const double err = (Pn - P).cwiseAbs().maxCoeff();
            const double sc  = 1.0 + P.cwiseAbs().maxCoeff();
            P = 0.5 * (Pn + Pn.transpose());
            rel = err / sc;

            // P 的量级 1e9；1e-4 的相对误差对增益的影响 <0.5%，足够
            if (rel < 1e-4) break;
        }

        if (P.allFinite())
        {
            F = P;                 // ★ 终端代价 = 增广 Riccati 解
            P_riccati_ = P;        // 热启动用未缩放的原解
            riccati_ok_ = (rel < 1e-3);

            // ---- 终端代价整体缩放：F ← F_SCALE · P ----
            //   1.0 = cost-to-go（等价无穷时域 LQR）；<1 等效缩短预测时域、整体变软。
            F *= F_SCALE;
        }
        else
        {
            riccati_ok_ = false;   // 发散时保留上一次的 F，不让 QP 拿到 NaN
        }
    }

    BuildPredictionMatrices();
    BuildHessianMatrices();

    model_l_ = L_l;
    model_r_ = L_r;
    model_ready_ = true;

    // 不重置 is_initialized：SQProblem::hotstart 带 H 参数，可直接用新 H 复用工作集
    //（比重开 QP 快很多）。若 hotstart 失败，MPC_Calculate 里会自动走 initialize_qp()。
}

void MPC_Controller::Set_Leg_Length(double L_l, double L_r)
{
    leg_l_ = L_l;
    leg_r_ = L_r;
}

/**
 * @brief 状态突变后复位：丢弃 QP 工作集、清时间限速、强制按当前腿长重建模型
 *
 * 使用场景：倒地自起（收腿会让 h/dh 阶跃）、从其它底盘模式切回正常行驶。
 * 不复位的话，QP 会带着上一套工作集和旧模型继续算，容易出现大幅瞬态。
 */
void MPC_Controller::Reset()
{
    is_initialized = 0;    // 下次强制 initialize_qp()
    solved_once_   = false; // 绕过一次时间限速
    model_ready_   = false; // 强制按当前腿长重建 A/B/F/H
}

/**
 * @brief 每个控制周期调用一次：按需重建模型 -> 构建 g -> 求解 QP -> 输出 u_out
 *
 * 与旧版的区别：
 *   1) 模型 A/B 不再是手写常数，而是由腿长在线重建（腿长变化 >2mm 时）
 *   2) H 随模型变化，求解器从 QProblem 换成 SQProblem，hotstart 要带上 H
 *   3) 按模型周期限速：调用快于 dt_mpc 时直接返回上次的解，保证"周期=模型 dt"
 */
void MPC_Controller::MPC_Calculate()
{
    // ---- 按模型周期限速（避免 1ms 调用、2ms 模型的不匹配）----
    const auto now = std::chrono::steady_clock::now();
    if (solved_once_ &&
        std::chrono::duration<double>(now - last_solve_).count() < 0.8 * double(dt_mpc))
    {
        return;   // 还没到下一次求解时刻，u_out 保持上一拍
    }
    last_solve_ = now;
    solved_once_ = true;

    // ---- 腿长变化 -> 重建模型 + H ----
    //   阈值 2 mm -> 5 mm，并加 10 ms 最小间隔：否则腿一旦上下摆超过 ±2 mm，
    //   每次求解（500 Hz）都会重算 6 维 DARE + M/C/H，并在环路里持续注入小扰动，
    //   "摆动 -> 重建 -> 摆动"会自己维持住（回到低腿长也不消失）。
    {
        constexpr double kLegRebuildThr = 5e-3;   // [m]
        constexpr double kRebuildPeriod = 0.010;  // [s]
        const bool leg_changed = std::fabs(leg_l_ - model_l_) > kLegRebuildThr ||
                                 std::fabs(leg_r_ - model_r_) > kLegRebuildThr;
        const bool period_ok = std::chrono::duration<double>(now - last_rebuild_).count() > kRebuildPeriod;
        if (!model_ready_ || (leg_changed && period_ok))
        {
            UpdateModel(leg_l_, leg_r_);
            last_rebuild_ = now;
        }
    }

    // 每周期更新 g
    BuildGradientVector();
    // lb/ub（力矩盒）不变；Δu 行的右端每拍随 last_control 更新
    BuildConstraintBounds();

    // 已初始化：热启动
    if (is_initialized)
    {
        int nWSR = 300;

        // SQProblem：H 可能变化，hotstart 需要传入 H；A_mat/lba/uba 是 Δu 硬约束
        solver_status = qp.hotstart(
            H.data(), g.data(), A_mat.data(),
            lb.data(), ub.data(),
            lba.data(), uba.data(), nWSR
        );

        // 失败则重新 init
        if (solver_status != qpOASES::SUCCESSFUL_RETURN)
        {
            initialize_qp();
        }
    }
    else
    {
        initialize_qp();
    }

    // 30 维最优解写入 u_out（绝对力序列，与改动前接口一致）
    qp.getPrimalSolution(u_out.data());

    // 记下本拍实际输出的 u0，作为下一拍 Δu 的基准 u_prev
    if (u_out.topRows(p).allFinite())
    {
        last_control = u_out.topRows(p);
    }

    // 下周期可以 hotstart
    is_initialized = true;
}
