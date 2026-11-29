/**
 * @file    pid.h
 * @brief   轻量级 PID 控制器 —— 位置式 / 增量式 / 抗积分饱和 / 前馈
 *
 * 纯 C99 实现，不依赖任何 MCU 库（不 include HAL、不用 printf），
 * 算法层与硬件层完全解耦，可直接移植到 STM32 / MSPM0 / PC 仿真。
 *
 * @author  陈康
 * @date    2026-11-29
 * @version 1.0.0
 */

#ifndef PID_H
#define PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 接口返回值 */
typedef enum {
    PID_OK      =  0,   /**< 成功 */
    PID_E_NULL  = -1,   /**< 传入空指针 */
    PID_E_PARAM = -2    /**< 参数非法（如 dt <= 0、上限 < 下限）*/
} pid_status_t;

/** @brief 控制器形式 */
typedef enum {
    PID_POSITIONAL  = 0,    /**< 位置式：输出即控制量绝对值 */
    PID_INCREMENTAL = 1     /**< 增量式：输出为控制量，内部按增量累加 */
} pid_mode_t;

/** @brief PID 控制器实例（一个被控对象对应一个实例，可多实例并行） */
typedef struct {
    /* ---------------- 可调参数 ---------------- */
    float kp;               /**< 比例增益 */
    float ki;               /**< 积分增益，单位 1/s */
    float kd;               /**< 微分增益，单位 s */
    float dt;               /**< 采样周期，单位 s（必须与调用周期一致）*/

    float out_min;          /**< 输出下限（对应执行器物理下限）*/
    float out_max;          /**< 输出上限（对应执行器物理上限）*/
    float i_min;            /**< 积分项下限 —— 抗饱和第一道防线 */
    float i_max;            /**< 积分项上限 */

    float ff_gain;          /**< 前馈增益，0 表示关闭 */

    float i_deadzone;       /**< 积分死区：|e| 小于该值时不累加积分，抑制静差抖动 */

    float d_lpf;            /**< 微分一阶低通系数 (0,1]，1.0 表示不滤波 */

    pid_mode_t mode;        /**< 位置式 / 增量式 */
    uint8_t    aw;          /**< 抗积分饱和使能：1=开（默认），0=关（仅用于对比实验）*/

    /* ---------------- 内部状态（用户不要手动改）---------------- */
    float out;              /**< 上一拍输出 */
    float integ;            /**< 积分累加器 */
    float e_prev;           /**< e[k-1] */
    float e_prev2;          /**< e[k-2]，增量式二阶差分用 */
    float fb_prev;          /**< 上一拍反馈值，微分先行用 */
    float d_state;          /**< 微分低通滤波状态 */
    uint8_t inited;         /**< 初始化标志 */
} pid_t;

/**
 * @brief  初始化控制器
 * @param  p   控制器实例
 * @param  kp  比例增益
 * @param  ki  积分增益
 * @param  kd  微分增益
 * @param  dt  采样周期（秒），必须 > 0
 * @return PID_OK / PID_E_NULL / PID_E_PARAM
 *
 * @note   默认输出限幅 [0, 1]、积分限幅与输出限幅一致、
 *         前馈关闭、微分不滤波、模式为位置式。
 */
pid_status_t pid_init(pid_t *p, float kp, float ki, float kd, float dt);

/**
 * @brief 设置输出限幅（务必设置成执行器真实物理范围）
 */
pid_status_t pid_set_output_limit(pid_t *p, float min, float max);

/**
 * @brief 设置积分项限幅。抗饱和的关键：给积分器一个"天花板"，
 *        防止误差长期存在时积分器积到天文数字，退饱和要花很久。
 * @note  设为很大的值即等于关闭这道防线（不推荐）。
 */
pid_status_t pid_set_integral_limit(pid_t *p, float min, float max);

/** @brief 设置前馈增益，0 表示关闭前馈 */
pid_status_t pid_set_feedforward(pid_t *p, float gain);

/** @brief 切换控制形式 */
void pid_set_mode(pid_t *p, pid_mode_t mode);

/**
 * @brief 开关抗积分饱和，默认开启
 * @param enable 1=开，0=关
 * @note  关掉只用于做对比实验（看没有抗饱和会炸成什么样），
 *        实际项目永远不要关。
 */
void pid_set_antiwindup(pid_t *p, uint8_t enable);

/**
 * @brief 设置微分低通系数。实际工程里 D 项对噪声极其敏感，
 *        必须滤波，常用 0.1 ~ 0.3。
 * @param alpha (0,1]，越小滤波越强、相位滞后越大
 */
void pid_set_d_lpf(pid_t *p, float alpha);

/** @brief 清零所有内部状态（换目标、重新使能时调用） */
void pid_reset(pid_t *p);

/**
 * @brief  执行一次 PID 运算（无前馈）
 * @param  p         控制器实例
 * @param  setpoint  目标值
 * @param  feedback  反馈值（传感器测量值）
 * @return 本拍控制量
 */
float pid_update(pid_t *p, float setpoint, float feedback);

/**
 * @brief  执行一次 PID 运算（带前馈）
 * @param  ff_signal 前馈输入量，例如目标加速度 / 目标角速度
 * @return 本拍控制量
 *
 * @note   前馈走的是"开环通路"，不等误差出现就提前给力，
 *         能显著降低跟随滞后；PID 只负责补前馈没算准的残差。
 */
float pid_update_ex(pid_t *p, float setpoint, float feedback, float ff_signal);

/** @brief 读取上一拍输出（调试/日志用） */
float pid_last_output(const pid_t *p);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */
