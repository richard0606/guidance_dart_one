/**
 * @file    pid.c
 * @brief   RM飞镖双轴PID控制器实现
 * @details 位置式PID + 微分先行 + 条件积分抗饱和 + 前馈
 *
 * 核心公式 (增量式推导，位置式实现):
 *   P = Kp * e
 *   I = Ki * ∫e·dt (条件积分: 输出饱和时冻结)
 *   D = -Kd * d(feedback)/dt (微分先行，避免目标突变冲击)
 *   FF = ff_gain * d(target)/dt (前馈)
 *   output = P + I + D + FF (限幅 + Slew Rate)
 *
 * 适用场景:
 *   - 500Hz控制频率 (dt=0.002s)
 *   - 高速飞行器 (<1s飞行时间)
 *   - 高震动环境 (需要强微分滤波)
 *   - 尾翼舵面控制 (需要Slew Rate保护)
 *
 * @version 3.0
 * @date    2026-05-26
 */

#include "pid.h"

/* ======================== 工具函数 ======================== */

/**
 * @brief 快速浮点限幅
 */
static inline float clampf(float x, float min, float max)
{
    if (x > max) return max;
    if (x < min) return min;
    return x;
}

/**
 * @brief 符号函数
 */
static inline float signf(float x)
{
    if (x > 0.0f) return 1.0f;
    if (x < 0.0f) return -1.0f;
    return 0.0f;
}

/**
 * @brief 角度wrap到 [-180, 180]
 * @details 处理yaw轴360°→0°不连续问题
 *          例如: 350° → -10°, -350° → 10°
 */
float PID_WrapAngle(float angle)
{
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* ======================== 单环PID实现 ======================== */

/**
 * @brief 初始化PID控制器
 *
 * @details 参数单位说明 (以角速度环为例):
 *   kp=0.8:  每1°/s误差输出0.8°舵面偏转
 *   ki=0.1:  每1°误差持续1秒，累积0.1°/s角速度目标
 *   kd=0.01: 角速度变化100°/s²时输出1°舵面偏转
 *   dt=0.002: 500Hz控制频率
 */
void PID_Init(pid_t *pid, float kp, float ki, float kd,
              float max_out, float max_iout, float dt, float d_alpha)
{
    memset(pid, 0, sizeof(pid_t));

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_output = max_out;
    pid->max_iout = max_iout;
    pid->dt = dt;
    pid->d_lpf_alpha = clampf(d_alpha, 0.0f, 1.0f);

    /* 默认配置 */
    pid->d_mode = PID_D_ON_MEASUREMENT;     /* 微分先行 (推荐) */
    pid->anti_windup = PID_ANTI_WINDUP_CONDITIONAL;  /* 条件积分 */
    pid->deadband = 0.0f;                   /* 无死区 */
    pid->feedforward = 0.0f;                /* 无前馈 */
    pid->output_slew_rate = 0.0f;           /* 无变化率限幅 */

    pid->initialized = 1;
}

/**
 * @brief PID计算 (核心函数)
 *
 * @details 完整计算流程:
 *
 *   ┌─────────────────────────────────────────────────┐
 *   │ 1. 误差计算                                      │
 *   │    e = target - feedback                         │
 *   │    (yaw轴做±180° wrap)                           │
 *   ├─────────────────────────────────────────────────┤
 *   │ 2. 死区处理                                      │
 *   │    if |e| < deadband → e = 0                     │
 *   ├─────────────────────────────────────────────────┤
 *   │ 3. P项: pout = Kp * e                           │
 *   ├─────────────────────────────────────────────────┤
 *   │ 4. I项 (条件积分):                               │
 *   │    if 输出未饱和 → integral += e * dt            │
 *   │    integral = clamp(±max_iout)                   │
 *   │    iout = Ki * integral                          │
 *   ├─────────────────────────────────────────────────┤
 *   │ 5. D项 (微分先行):                               │
 *   │    D_ON_MEASUREMENT: d = -Kd * d(feedback)/dt   │
 *   │    D_ON_ERROR:       d = Kd * d(error)/dt       │
 *   │    一阶低通滤波: d = α*d_raw + (1-α)*d_last     │
 *   ├─────────────────────────────────────────────────┤
 *   │ 6. 前馈项: ffout = ff * d(target)/dt             │
 *   ├─────────────────────────────────────────────────┤
 *   │ 7. 输出: output = P + I + D + FF                 │
 *   │    输出限幅: clamp(±max_output)                  │
 *   │    Slew Rate限幅: |Δoutput| ≤ rate * dt          │
 *   └─────────────────────────────────────────────────┘
 */
float PID_Calc(pid_t *pid, float target, float feedback)
{
    if (!pid->initialized) return 0.0f;

    float dt = pid->dt;

    /* 保存输入 */
    pid->target = target;
    pid->feedback = feedback;

    /* === Step 1: 计算误差 === */
    pid->error = target - feedback;

    /* === Step 2: 死区处理 === */
    /* 小误差时直接归零，避免噪声引起的舵面抖动
     * 适用于: 舵机死区、传感器噪声带 */
    if (pid->deadband > 0.0f) {
        if (fabsf(pid->error) < pid->deadband) {
            pid->error = 0.0f;
        } else {
            /* 死区外减去死区宽度，保持输出连续 */
            pid->error -= signf(pid->error) * pid->deadband;
        }
    }

    /* === Step 3: P项 === */
    pid->pout = pid->kp * pid->error;

    /* === Step 4: I项 (条件积分抗饱和) === */
    /* 条件积分: 只有当输出未饱和，或者误差方向会使输出脱离饱和时才积分
     * 这比"先积分再限幅"更有效，从根本上防止积分饱和 */
    float tentative_output = pid->pout + pid->iout + pid->dout;

    uint8_t integrate = 1;
    if (pid->anti_windup == PID_ANTI_WINDUP_CONDITIONAL) {
        /* 输出已经饱和，且误差方向会让输出更饱和 → 冻结积分 */
        if (tentative_output > pid->max_output && pid->error > 0.0f) {
            integrate = 0;
        }
        if (tentative_output < -pid->max_output && pid->error < 0.0f) {
            integrate = 0;
        }
    }

    if (integrate) {
        /* 梯形积分: integral += 0.5 * (e + e_last) * dt
         * 比矩形积分精度更高，500Hz下dt=0.002s */
        pid->integral += 0.5f * (pid->error + pid->error_last) * dt;
    }

    /* 积分限幅 (双重保护) */
    pid->integral = clampf(pid->integral, -pid->max_iout, pid->max_iout);
    pid->iout = pid->ki * pid->integral;

    /* === Step 5: D项 (微分先行) === */
    float d_raw;

    if (pid->d_mode == PID_D_ON_MEASUREMENT) {
        /* 微分先行: D = -Kd * d(feedback)/dt
         * 优势: 目标突变时不会产生微分尖峰
         * 对飞镖至关重要: 视觉目标可能突变 */
        d_raw = -(pid->feedback - pid->feedback_last) / dt;
    } else {
        /* 经典微分: D = Kd * d(error)/dt */
        d_raw = (pid->error - pid->error_last) / dt;
    }

    /* 一阶低通滤波: y = α*x + (1-α)*y_last
     * 抑制陀螺仪高频噪声和舵面震动
     * α=0.7 → 截止频率约250Hz@500Hz采样 */
    pid->derivative = pid->d_lpf_alpha * d_raw +
                      (1.0f - pid->d_lpf_alpha) * pid->d_last;
    pid->d_last = pid->derivative;
    pid->dout = pid->kd * pid->derivative;

    /* === Step 6: 前馈项 === */
    /* 前馈: FF = ff_gain * d(target)/dt
     * 减少跟踪误差，提高响应速度
     * 特别适合视觉引导: 目标变化可以提前补偿 */
    if (pid->feedforward > 0.0f) {
        float target_rate = (pid->target - pid->target_last) / dt;
        pid->ffout = pid->feedforward * target_rate;
    } else {
        pid->ffout = 0.0f;
    }

    /* === Step 7: 输出合成 + 限幅 === */
    pid->output = pid->pout + pid->iout + pid->dout + pid->ffout;

    /* 输出限幅 */
    pid->output = clampf(pid->output, -pid->max_output, pid->max_output);

    /* 输出变化率限幅 (Slew Rate Limiter)
     * 防止舵面突变，保护机械结构
     * 对于<1s飞行时间的飞镖，可能需要禁用以获得最快响应 */
    if (pid->output_slew_rate > 0.0f) {
        float max_delta = pid->output_slew_rate * dt;
        float delta = pid->output - pid->output_last;
        delta = clampf(delta, -max_delta, max_delta);
        pid->output = pid->output_last + delta;
    }

    /* 保存历史 */
    pid->error_last = pid->error;
    pid->feedback_last = pid->feedback;
    pid->target_last = pid->target;
    pid->output_last = pid->output;

    return pid->output;
}

/**
 * @brief 重置PID内部状态
 * @details 清除所有历史数据，用于:
 *   - 模式切换时 (待命→制导)
 *   - 重新解锁时
 *   - 目标大幅变化时
 */
void PID_Reset(pid_t *pid)
{
    pid->error = 0.0f;
    pid->error_last = 0.0f;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;
    pid->d_last = 0.0f;
    pid->feedback_last = 0.0f;
    pid->target_last = 0.0f;
    pid->output_last = 0.0f;
    pid->pout = 0.0f;
    pid->iout = 0.0f;
    pid->dout = 0.0f;
    pid->ffout = 0.0f;
    pid->output = 0.0f;
}

/**
 * @brief 运行时修改PID增益
 * @details 允许在线调参，无需重启控制器
 */
void PID_SetGains(pid_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

/**
 * @brief 设置死区
 */
void PID_SetDeadband(pid_t *pid, float deadband)
{
    pid->deadband = fabsf(deadband);
}

/**
 * @brief 设置前馈增益
 */
void PID_SetFeedforward(pid_t *pid, float ff)
{
    pid->feedforward = ff;
}

/**
 * @brief 设置输出变化率限幅
 */
void PID_SetSlewRate(pid_t *pid, float rate)
{
    pid->output_slew_rate = fabsf(rate);
}

/* ======================== 级联PID实现 ======================== */

/**
 * @brief 初始化级联PID (双环)
 *
 * @details 飞镖双轴控制架构:
 *
 *   角度目标 ──> [外环PID] ──> 角速度目标 ──> [内环PID] ──> 舵面偏转
 *                   ↑ (角度)          ↑ (角速度)
 *
 * 外环: 较低带宽，主要负责角度跟踪
 * 内环: 高带宽，快速抑制角速度扰动
 *
 * 设计原则:
 *   内环带宽 > 外环带宽 (通常5~10倍)
 *   内环先调稳，再调外环
 */
void CascadePID_Init(cascade_pid_t *cascade,
                     float outer_kp, float outer_ki, float outer_kd,
                     float inner_kp, float inner_ki, float inner_kd,
                     float outer_max, float inner_max,
                     float dt, float outer_d_alpha, float inner_d_alpha)
{
    memset(cascade, 0, sizeof(cascade_pid_t));

    /* 外环 (姿态环) - 输出为角速度目标 */
    PID_Init(&cascade->outer, outer_kp, outer_ki, outer_kd,
             outer_max, outer_max * 0.3f, dt, outer_d_alpha);
    cascade->outer.d_mode = PID_D_ON_MEASUREMENT;      /* 微分先行 */
    cascade->outer.anti_windup = PID_ANTI_WINDUP_CONDITIONAL;

    /* 内环 (角速度环) - 输出为舵面偏转 */
    PID_Init(&cascade->inner, inner_kp, inner_ki, inner_kd,
             inner_max, inner_max * 0.5f, dt, inner_d_alpha);
    cascade->inner.d_mode = PID_D_ON_MEASUREMENT;      /* 微分先行 */
    cascade->inner.anti_windup = PID_ANTI_WINDUP_CONDITIONAL;

    cascade->wrap_yaw = 0;
}

/**
 * @brief 级联PID计算
 *
 * @details 控制流程:
 *
 *   target(°) ──→ ┌──────────┐ ──→ rate_cmd(°/s) ──→ ┌──────────┐ ──→ output(°)
 *                  │ 外环PID  │                        │ 内环PID  │
 *   angle_fb ───→ │ Kp,Ki,Kd │    rate_fb ─────────→ │ Kp,Ki,Kd │
 *   (姿态角)      └──────────┘    (角速度)            └──────────┘
 *
 * 计算步骤:
 *   1. 外环: e_angle = target - angle_fb → rate_cmd
 *   2. 内环: e_rate = rate_cmd - rate_fb → servo_output
 */
float CascadePID_Calc(cascade_pid_t *cascade,
                      float target, float outer_fb, float inner_fb)
{
    float rate_cmd;

    /* 保存输入 */
    cascade->outer_target = target;
    cascade->outer_feedback = outer_fb;
    cascade->inner_feedback = inner_fb;

    /* Yaw轴角度wrap (处理360°→0°不连续) */
    if (cascade->wrap_yaw) {
        float error = target - outer_fb;
        error = PID_WrapAngle(error);
        /* 临时修改feedback使误差正确 */
        outer_fb = target - error;
    }

    /* 外环: 角度 → 角速度目标 */
    rate_cmd = PID_Calc(&cascade->outer, target, outer_fb);
    cascade->rate_cmd = rate_cmd;

    /* 内环: 角速度目标 → 舵面偏转 */
    cascade->final_output = PID_Calc(&cascade->inner, rate_cmd, inner_fb);

    return cascade->final_output;
}

/**
 * @brief 带前馈的级联PID计算
 * @details 在内环目标上直接叠加前馈量
 *          前馈可以补偿视觉系统的延迟
 */
float CascadePID_CalcFF(cascade_pid_t *cascade,
                        float target, float outer_fb, float inner_fb,
                        float feedforward)
{
    float rate_cmd;

    cascade->outer_target = target;
    cascade->outer_feedback = outer_fb;
    cascade->inner_feedback = inner_fb;

    /* Yaw轴角度wrap */
    if (cascade->wrap_yaw) {
        float error = target - outer_fb;
        error = PID_WrapAngle(error);
        outer_fb = target - error;
    }

    /* 外环: 角度 → 角速度目标 */
    rate_cmd = PID_Calc(&cascade->outer, target, outer_fb);

    /* 叠加前馈 */
    rate_cmd += feedforward;
    cascade->rate_cmd = rate_cmd;

    /* 内环: 角速度目标 → 舵面偏转 */
    cascade->final_output = PID_Calc(&cascade->inner, rate_cmd, inner_fb);

    return cascade->final_output;
}

/**
 * @brief 重置级联PID
 */
void CascadePID_Reset(cascade_pid_t *cascade)
{
    PID_Reset(&cascade->outer);
    PID_Reset(&cascade->inner);
    cascade->rate_cmd = 0.0f;
    cascade->final_output = 0.0f;
}

/**
 * @brief 设置yaw轴角度wrap
 */
void CascadePID_SetYawWrap(cascade_pid_t *cascade, uint8_t enable)
{
    cascade->wrap_yaw = enable;
}
