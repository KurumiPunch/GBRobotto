/**
 * @file    pid.hpp
 * @author  KurumiPunch
 * @brief   PID 控制器：位置式与增量式两种实现。
 * @provides 提供的接口：PID 类及其 Mode 枚举、构造函数、Calculate()、Reset()、SetParams()、Kp()/Ki()/Kd()、SetMode() 接口。
 * @boundary 职责边界：只负责位置式/增量式 PID 数学计算、限幅和历史状态管理；不依赖硬件、单位由参数约定。
 * @deps    依赖关系：无直接依赖（仅使用基础 C++ 类型）。
 * @usage   使用方法：在需要闭环计算的位置构造 PID 对象（默认位置式），每个控制周期调用 Calculate(target, current, dt_s)；
 *          需要增量式时调用 SetMode(PID::Mode::Incremental)，调整参数用 SetParams()，复位用 Reset()。
 */

#ifndef __PID_HPP
#define __PID_HPP

/** @brief PID 控制器。 */
class PID
{
public:
    /** @brief 计算方式。 */
    enum class Mode
    {
        Positional,  /**< 位置式 */
        Incremental, /**< 增量式 */
    };

    /**
     * @brief 构造并设置增益与限幅参数。
     * @param kp 比例增益。
     * @param ki 积分增益，单位 1/s。
     * @param kd 微分增益，单位 s。
     * @param output_limit 输出限幅的绝对值。
     * @param integral_limit 积分项限幅的绝对值。
     * @param mode 计算方式，默认位置式。
     * @note 改变：保存增益、限幅和模式，历史状态清零。
     */
    PID(float kp, float ki, float kd, float output_limit, float integral_limit, Mode mode = Mode::Positional);

    /**
     * @brief 推进一拍并返回控制量。
     * @param target 目标值。
     * @param current 当前反馈值。
     * @param dt_s 距上次计算的时间间隔，单位 s。
     * @note 改变：更新积分/历史误差/上次输出（按当前模式），返回限幅后的控制量。
     */
    float Calculate(float target, float current, float dt_s);

    /**
     * @brief 清空积分、历史误差和上次输出。
     * @note 改变：integral_、output_prev_、error_prev1_、error_prev2_ 清零。
     */
    void Reset(void);

    /**
     * @brief 运行时修改增益。
     * @param kp 新的比例增益。
     * @param ki 新的积分增益，单位 1/s。
     * @param kd 新的微分增益，单位 s。
     * @note 改变：更新 kp_/ki_/kd_，不清历史状态。
     */
    void SetParams(float kp, float ki, float kd);

    /**
     * @brief 读取比例增益。
     * @note 无，只读返回。
     */
    float Kp(void) const { return kp_; }

    /**
     * @brief 读取积分增益。
     * @note 无，只读返回。
     */
    float Ki(void) const { return ki_; }

    /**
     * @brief 读取微分增益。
     * @note 无，只读返回。
     */
    float Kd(void) const { return kd_; }

    /**
     * @brief 切换计算方式，方式变化时清空历史。
     * @param mode 目标计算方式；与当前模式不同时清空历史。
     * @note 改变：模式变化时更新 mode_ 并调用 Reset 清空历史；模式相同时不变。
     */
    void SetMode(Mode mode);

private:
    /**
     * @brief 位置式计算。
     * @param error 本次误差（目标值减当前值）。
     * @param dt_s 距上次计算的时间间隔，单位 s。
     * @note 改变：累加并限幅 integral_，更新 error_prev1_，返回限幅后的输出。
     */
    float CalculatePositional(float error, float dt_s);

    /**
     * @brief 增量式计算。
     * @param error 本次误差（目标值减当前值）。
     * @param dt_s 距上次计算的时间间隔，单位 s。
     * @note 改变：更新 output_prev_、error_prev2_、error_prev1_，返回限幅后的输出。
     */
    float CalculateIncremental(float error, float dt_s);

    float kp_; /**< 比例增益 */
    float ki_; /**< 积分增益，1/s */
    float kd_; /**< 微分增益，s */

    float output_limit_;   /**< 输出限幅 */
    float integral_limit_; /**< 积分限幅，仅位置式使用 */

    Mode mode_; /**< 当前计算方式 */

    float integral_;    /**< 位置式：积分累计 */
    float output_prev_; /**< 增量式：u[k-1] */
    float error_prev1_; /**< 两式共用：e[k-1] */
    float error_prev2_; /**< 增量式：e[k-2] */
};

#endif  // __PID_HPP
