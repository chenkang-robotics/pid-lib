/**
 * @file    pid.c
 * @brief   PID 控制器实现
 *
 * 设计要点：
 *   1. 位置式用【微分先行】—— 只对反馈微分，设定值突变不产生微分冲击；
 *   2. 增量式用【误差二阶差分】—— 标准教材形式，输出天然是增量；
 *   3. 抗积分饱和用【积分限幅 + 条件积分】双保险；
 *   4. 所有接口做空指针/参数校验，不用 assert（嵌入式 release 版 assert 会被裁掉）。
 */

#include "pid.h"
#include <math.h>

/* ------------------------------------------------------------------ */
/* 内部工具                                                            */
/* ------------------------------------------------------------------ */

/** 限幅 */
static float clampf(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/** 控制器是否可用 */
static int pid_ready(const pid_t *p)
{
    return (p != 0) && (p->inited != 0U);
}

/* ------------------------------------------------------------------ */
/* 初始化与配置                                                        */
/* ------------------------------------------------------------------ */

pid_status_t pid_init(pid_t *p, float kp, float ki, float kd, float dt)
{
    if (p == 0) {
        return PID_E_NULL;
    }
    if (!(dt > 0.0f)) {         /* 顺带挡住 NaN：NaN 与任何数比较都为 false */
        return PID_E_PARAM;
    }

    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->dt = dt;

    p->out_min = 0.0f;
    p->out_max = 1.0f;
    p->i_min   = 0.0f;
    p->i_max   = 1.0f;

    p->ff_gain   = 0.0f;
    p->i_deadzone = 0.0f;
    p->d_lpf     = 1.0f;        /* 默认不滤波，实际使用建议 0.1~0.3 */
    p->mode      = PID_POSITIONAL;
    p->aw        = 1U;          /* 抗饱和默认开启 */

    p->out      = 0.0f;
    p->integ    = 0.0f;
    p->e_prev   = 0.0f;
    p->e_prev2  = 0.0f;
    p->fb_prev  = 0.0f;
    p->d_state  = 0.0f;
    p->inited   = 1U;

    return PID_OK;
}

pid_status_t pid_set_output_limit(pid_t *p, float min, float max)
{
    if (!pid_ready(p)) {
        return PID_E_NULL;
    }
    if (!(max > min)) {
        return PID_E_PARAM;
    }
    p->out_min = min;
    p->out_max = max;
    return PID_OK;
}

pid_status_t pid_set_integral_limit(pid_t *p, float min, float max)
{
    if (!pid_ready(p)) {
        return PID_E_NULL;
    }
    if (!(max > min)) {
        return PID_E_PARAM;
    }
    p->i_min = min;
    p->i_max = max;
    return PID_OK;
}

pid_status_t pid_set_feedforward(pid_t *p, float gain)
{
    if (!pid_ready(p)) {
        return PID_E_NULL;
    }
    p->ff_gain = gain;
    return PID_OK;
}

void pid_set_mode(pid_t *p, pid_mode_t mode)
{
    if (!pid_ready(p)) {
        return;
    }
    if (p->mode != mode) {
        /* 切换形式时清掉历史，否则 e_prev / out 会串味 */
        p->e_prev  = 0.0f;
        p->e_prev2 = 0.0f;
        p->out     = 0.0f;
        p->mode    = mode;
    }
}

void pid_set_d_lpf(pid_t *p, float alpha)
{
    if (!pid_ready(p)) {
        return;
    }
    p->d_lpf = clampf(alpha, 0.01f, 1.0f);
}

void pid_set_antiwindup(pid_t *p, uint8_t enable)
{
    if (!pid_ready(p)) {
        return;
    }
    p->aw = (enable != 0U) ? 1U : 0U;
}

void pid_reset(pid_t *p)
{
    if (p == 0) {
        return;
    }
    p->out     = 0.0f;
    p->integ   = 0.0f;
    p->e_prev  = 0.0f;
    p->e_prev2 = 0.0f;
    p->fb_prev = 0.0f;
    p->d_state = 0.0f;
}

/* ------------------------------------------------------------------ */
/* 核心运算                                                            */
/* ------------------------------------------------------------------ */

float pid_update(pid_t *p, float setpoint, float feedback)
{
    return pid_update_ex(p, setpoint, feedback, 0.0f);
}

float pid_update_ex(pid_t *p, float setpoint, float feedback, float ff_signal)
{
    float e;            /* 当前误差 */
    float d;            /* 微分项 */
    float ff;           /* 前馈项 */
    float out;

    if (!pid_ready(p)) {
        return 0.0f;
    }

    e = setpoint - feedback;

    /* ---------------- 前馈 ---------------- */
    /* 前馈是开环量：不经过误差，直接按目标的"变化趋势"提前给力。
       云台跟踪目标时，加速度前馈能把纯 PID 的相位滞后补掉一大半。 */
    ff = p->ff_gain * ff_signal;

    /* ---------------- 微分项 ---------------- */
    if (p->mode == PID_POSITIONAL) {
        /* 微分先行：d = -Kd * d(fb)/dt
           优点：设定值阶跃时 d(fb)/dt 是连续变化的，不会算出无穷大的尖峰；
                 传统对误差微分 d(e)/dt 在设定值突变那一拍会炸出一个巨大冲击，
                 电机上表现为"咔"一下的电流尖峰。 */
        float d_raw = -p->kd * (feedback - p->fb_prev) / p->dt;
        p->d_state = p->d_lpf * d_raw + (1.0f - p->d_lpf) * p->d_state;
        d = p->d_state;
        p->fb_prev = feedback;
    } else {
        d = 0.0f;       /* 增量式的 D 在增量公式里统一算 */
    }

    if (p->mode == PID_POSITIONAL) {
        /* ================= 位置式 ================= */
        float pp = p->kp * e;

        /* 积分：误差够大才积（死区抑制静差抖动）*/
        if (fabsf(e) >= p->i_deadzone) {
            p->integ += p->ki * e * p->dt;

            /* 抗饱和第一道：积分项单独限幅
               注意：这一道是【无条件】生效的，不受 aw 开关控制。
               原因是它属于基础保护 —— 积分器必须有个上限，否则一旦
               关掉抗饱和，积分会一路涨到浮点溢出，输出彻底失控。
               aw 开关只负责第二道（条件积分）这种"高级"策略。
               早期版本把两道都写在 if (aw) 里，导致 aw=0 时两道一起失效，
               实验数据上表现为"关掉抗饱和"和"什么都没做"完全一样。 */
            p->integ = clampf(p->integ, p->i_min, p->i_max);
        }

        out = pp + p->integ + d + ff;

        /* 抗饱和第二道：条件积分（clamping）
           输出已经顶到天花板，而误差还在往同方向推 —— 说明执行器已经
           出力到极限了，这时候继续积分毫无意义，只会让积分器越积越深，
           等目标下来时要花很长时间才能"退饱和"，表现为巨大超调。 */
        if (p->aw) {
            if (out > p->out_max) {
                out = p->out_max;
                if (e > 0.0f) {
                    p->integ -= p->ki * e * p->dt;
                    p->integ = clampf(p->integ, p->i_min, p->i_max);
                }
            } else if (out < p->out_min) {
                out = p->out_min;
                if (e < 0.0f) {
                    p->integ -= p->ki * e * p->dt;
                    p->integ = clampf(p->integ, p->i_min, p->i_max);
                }
            }
        }

        /* 输出限幅永远生效：这是执行器的物理边界，和抗饱和是两回事 */
        out = clampf(out, p->out_min, p->out_max);
    } else {
        /* ================= 增量式 ================= */
        /* Δu[k] = Kp*(e[k]-e[k-1]) + Ki*dt*e[k] + Kd*(e[k]-2e[k-1]+e[k-2])/dt
           特点：公式里没有积分累加器，输出本身就是增量，
                 天然不会"积分积到爆表"；缺点是切换手动/自动时要处理输出初值。 */
        float du = p->kp * (e - p->e_prev)
                 + p->ki * e * p->dt
                 + p->kd * (e - 2.0f * p->e_prev + p->e_prev2) / p->dt;

        if (!(fabsf(e) >= p->i_deadzone)) {
            /* 死区内只保留 P/D 两个增量，不积 */
            du = p->kp * (e - p->e_prev)
               + p->kd * (e - 2.0f * p->e_prev + p->e_prev2) / p->dt;
        }

        out = p->out + du;          /* 在上一拍输出上累加 */

        /* 增量式抗饱和：输出已饱和且增量还要往同方向推，就丢弃这一拍增量 */
        if (out > p->out_max) {
            out = p->out_max;
        } else if (out < p->out_min) {
            out = p->out_min;
        }

        p->e_prev2 = p->e_prev;
        p->e_prev  = e;
    }

    p->out = out;
    return out;
}

float pid_last_output(const pid_t *p)
{
    if (p == 0) {
        return 0.0f;
    }
    return p->out;
}
