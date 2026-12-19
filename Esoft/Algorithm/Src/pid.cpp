/**
 * @file    pid.cpp
 * @author  KurumiPunch
 * @brief   PID 控制器的两种实现。
 * @provides 提供的接口：PID 类的构造函数、Calculate()、Reset()、SetParams()、SetMode() 及内部位置式/增量式计算实现。
 * @boundary 职责边界：只负责 PID 运算、积分/输出限幅和历史误差维护；不访问外设，不做任务调度。
 * @deps    依赖关系：pid.hpp。
 * @usage   使用方法：由 PID 的使用者通过头文件接口调用构造函数与 Calculate()/Reset()/SetParams()/SetMode()，无需直接包含本 .cpp。
 */

#include "pid.hpp"

/**
 * @brief 把值限制在 ±limit 内。
 * @param value 待限幅的数值。
 * @param limit 对称限幅的绝对值上界。
 * @note 改变：无，只返回限幅结果。
 */
static float ClampSymmetric(float value, float limit)
{
    /* 实现：把输入夹在 [-limit, limit] 内并返回。改变：无，不修改任何状态。 */
    return (value > limit) ? limit : ((value < -limit) ? -limit : value);
}

/**
 * @brief 构造并设定全部参数，历史状态清零。
 * @param kp 比例增益。
 * @param ki 积分增益，单位 1/s。
 * @param kd 微分增益，单位 s。
 * @param output_limit 输出限幅的绝对值。
 * @param integral_limit 积分项限幅的绝对值。
 * @param mode 计算方式，默认位置式。
 * @note 改变：保存增益、限幅和模式，历史状态清零。
 */
PID::PID(float kp, float ki, float kd, float output_limit, float integral_limit, Mode mode)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      output_limit_(output_limit),
      integral_limit_(integral_limit),
      mode_(mode),
      integral_(0.0f),
      output_prev_(0.0f),
      error_prev1_(0.0f),
      error_prev2_(0.0f)
{
}

/**
 * @brief 清空全部历史状态。
 * @note 改变：integral_、output_prev_、error_prev1_、error_prev2_ 清零。
 */
void PID::Reset(void)
{
    /* 实现：清空积分、上次输出和两拍历史误差。改变：integral_、output_prev_、error_prev1_、error_prev2_。 */
    integral_ = 0.0f;
    output_prev_ = 0.0f;
    error_prev1_ = 0.0f;
    error_prev2_ = 0.0f;
}

/**
 * @brief 运行时修改增益。
 * @param kp 新的比例增益。
 * @param ki 新的积分增益，单位 1/s。
 * @param kd 新的微分增益，单位 s。
 * @note 改变：更新 kp_/ki_/kd_，不清历史状态。
 */
void PID::SetParams(float kp, float ki, float kd)
{
    /* 实现：更新三个增益系数。改变：kp_、ki_、kd_；保留当前历史状态。 */
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

/**
 * @brief 切换计算方式，方式变化时清空历史。
 * @param mode 目标计算方式；与当前模式不同时清空历史。
 * @note 改变：模式变化时更新 mode_ 并调用 Reset；模式相同时不变。
 */
void PID::SetMode(Mode mode)
{
    /* 实现：模式变化时切换计算方式并清空历史。改变：mode_；切换时调用 Reset 清空四个历史状态。 */
    if (mode != mode_)
    {
        mode_ = mode;
        Reset();
    }
}

/**
 * @brief 推进一拍并返回控制量。
 * @param target 目标值。
 * @param current 当前反馈值。
 * @param dt_s 距上次计算的时间间隔，单位 s。
 * @note 改变：按当前模式更新内部历史状态，返回限幅后的控制量。
 */
float PID::Calculate(float target, float current, float dt_s)
{
    /* 实现：根据目标和反馈计算本拍误差。改变：仅局部 error，不直接修改成员。 */
    const float error = target - current;

    /* 实现：按当前模式选择位置式或增量式计算。改变：由被调用的计算函数更新内部历史状态并返回输出。 */
    return (mode_ == Mode::Incremental) ? CalculateIncremental(error, dt_s) : CalculatePositional(error, dt_s);
}

/**
 * @brief 位置式计算，输出控制量绝对值。
 * @param error 本次误差（目标值减当前值）。
 * @param dt_s 距上次计算的时间间隔，单位 s。
 * @note 改变：更新 integral_、error_prev1_，返回限幅后的输出。
 */
float PID::CalculatePositional(float error, float dt_s)
{
    /* 实现：用相邻两拍误差计算微分项。改变：仅局部 derivative。 */
    const float derivative = (error - error_prev1_) / dt_s;

    /* 实现：试探性累加积分并计算总输出；若输出已经饱和且误差还会继续推向饱和，则放弃本次积分更新（抗积分饱和）。改变：仅在不饱和或误差反向时更新 integral_。 */
    const float next_integral = ClampSymmetric(integral_ + error * dt_s, integral_limit_);
    const float raw = (kp_ * error) + (ki_ * next_integral) + (kd_ * derivative);
    const bool saturated = ((raw >= output_limit_) && (error > 0.0f)) || ((raw <= -output_limit_) && (error < 0.0f));
    if (!saturated)
    {
        integral_ = next_integral;
    }

    /* 实现：限制总输出并保存本次误差。改变：error_prev1_；返回 output。 */
    const float output = ClampSymmetric(raw, output_limit_);

    error_prev1_ = error;
    return output;
}

/**
 * @brief 增量式计算，返回累加后的输出。
 * @param error 本次误差（目标值减当前值）。
 * @param dt_s 距上次计算的时间间隔，单位 s。
 * @note 改变：更新 output_prev_、error_prev2_、error_prev1_，返回限幅后的输出。
 */
float PID::CalculateIncremental(float error, float dt_s)
{
    /* 实现：按增量式公式用本次误差和历史误差计算输出增量。改变：仅局部 delta。 */
    const float delta = (kp_ * (error - error_prev1_)) + (ki_ * error * dt_s) +
                        (kd_ * (error - (2.0f * error_prev1_) + error_prev2_) / dt_s);

    /* 实现：把增量累加到上次输出并限幅。改变：output_prev_。 */
    output_prev_ = ClampSymmetric(output_prev_ + delta, output_limit_);

    /* 实现：保存两拍历史误差并返回累加后的输出。改变：error_prev2_、error_prev1_；返回 output_prev_。 */
    error_prev2_ = error_prev1_;
    error_prev1_ = error;

    return output_prev_;
}
