/**
 * @file    pid.h
 * @brief   RM飞镖双轴PID控制器
 * @details 针对高速飞行器优化的双环级联PID
 *
 * 改进点 (相比基础PID):
 *   1. 显式dt参数 - 参数与采样频率解耦，换频率不用重新调参
 *   2. 微分先行(D-on-Measurement) - 目标突变时不会产生微分尖峰
 *   3. 条件积分(Conditional Integration) - 输出饱和时停止积分，比事后限幅更有效
 *   4. Yaw角度wrap - 处理360°→0°不连续
 *   5. 前馈项(Feedforward) - 视觉偏差直接前馈，减少相位滞后
 *   6. 死区(Deadband) - 小误差时抑制噪声引起的抖动
 *   7. 输出变化率限幅(Slew Rate) - 保护舵机
 *   8. 完整调试输出 - P/I/D/FF各分量独立可读
 *
 * @version 3.0
 * @date    2026-05-26
 */

#ifndef __PID_H
#define __PID_H

#include "dart_config.h"

/* ======================== PID模式枚举 ======================== */

/**
 * @brief 微分项计算模式
 * @details 对控制性能影响很大:
 *   D_ON_ERROR:        d(error)/dt - 经典形式，目标突变时有微分尖峰
 *   D_ON_MEASUREMENT:  d(feedback)/dt - 推荐！目标突变无冲击，高速飞行器必须用
 */
typedef enum {
    PID_D_ON_ERROR = 0,         /* 微分作用于误差 (经典) */
    PID_D_ON_MEASUREMENT        /* 微分作用于测量值 (推荐) */
} pid_d_mode_t;

/**
 * @brief 积分抗饱和模式
 */
typedef enum {
    PID_ANTI_WINDUP_CLAMP = 0,  /* 限幅式 - 积分值硬限幅 (简单有效) */
    PID_ANTI_WINDUP_CONDITIONAL /* 条件式 - 输出饱和时冻结积分 (更优) */
} pid_anti_windup_t;

/* ======================== PID结构体 ======================== */

/**
 * @brief PID控制器结构体
 * @details 适用于500Hz控制环，针对高速飞行器优化
 *
 * 参数单位约定:
 *   角度: 度 (°)
 *   角速度: 度/秒 (°/s)
 *   时间: 秒 (s)
 *   输出: 由具体应用决定 (舵面偏转度 or 角速度目标°/s)
 */
typedef struct {
    /* --- PID增益 --- */
    float kp;                   /* 比例增益 */
    float ki;                   /* 积分增益 (单位: 1/s，已包含dt) */
    float kd;                   /* 微分增益 (单位: s，已包含dt) */

    /* --- 限幅参数 --- */
    float max_output;           /* 输出限幅 (绝对值) */
    float max_iout;             /* 积分项限幅 (绝对值) */

    /* --- 微分滤波 --- */
    float d_lpf_alpha;          /* 微分低通滤波系数 (0~1, 越大滤波越弱) */

    /* --- 微分模式 --- */
    pid_d_mode_t d_mode;        /* 微分计算模式 */

    /* --- 抗饱和模式 --- */
    pid_anti_windup_t anti_windup;

    /* --- 死区 --- */
    float deadband;             /* 死区宽度 (误差绝对值<deadband时输出0) */

    /* --- 前馈 --- */
    float feedforward;          /* 前馈增益 (前馈量 = ff_gain * d(target)/dt) */
    float target_last;          /* 上一次目标值 (用于计算d(target)/dt) */

    /* --- 输出变化率限幅 --- */
    float output_slew_rate;     /* 输出最大变化率 (单位/秒, 0=不限制) */

    /* --- 内部状态 --- */
    float error;                /* 当前误差 */
    float error_last;           /* 上一次误差 */
    float integral;             /* 积分累积 */
    float derivative;           /* 微分值 (滤波后) */
    float d_last;               /* 上一次微分值 (低通滤波用) */
    float feedback_last;        /* 上一次反馈值 (D-on-Measurement用) */
    float output_last;          /* 上一次输出 (Slew Rate用) */

    /* --- 输出分量 (调试用) --- */
    float pout;                 /* P输出 */
    float iout;                 /* I输出 */
    float dout;                 /* D输出 */
    float ffout;                /* 前馈输出 */
    float output;               /* 总输出 (P+I+D+FF, 限幅后) */

    /* --- 输入输出记录 --- */
    float target;               /* 目标值 */
    float feedback;             /* 反馈值 */

    /* --- 控制周期 --- */
    float dt;                   /* 采样周期 (秒) */

    /* --- 状态标志 --- */
    uint8_t initialized;
} pid_t;

/* ======================== 级联PID结构体 ======================== */

/**
 * @brief 级联PID控制器 (双环)
 * @details 飞镖双轴控制核心:
 *
 *   角度目标 ──> [外环(姿态PID)] ──> 角速度目标 ──> [内环(速率PID)] ──> 舵面偏转
 *                   ↑                                     ↑
 *               姿态角反馈                           角速度反馈
 *
 * 外环频率: 500Hz (与内环同步)
 * 内环频率: 500Hz
 */
typedef struct {
    pid_t outer;                /* 外环 (姿态环) */
    pid_t inner;                /* 内环 (角速度环) */

    /* --- 调试记录 --- */
    float outer_target;         /* 外环目标 (角度) */
    float outer_feedback;       /* 外环反馈 (角度) */
    float inner_feedback;       /* 内环反馈 (角速度) */
    float rate_cmd;             /* 外环输出 = 内环目标 (角速度) */
    float final_output;         /* 内环输出 (舵面偏转) */

    /* --- Yaw轴wrap标志 --- */
    uint8_t wrap_yaw;           /* 是否对yaw轴做角度wrap (0~360→±180) */
} cascade_pid_t;

/* ======================== 单环PID接口 ======================== */

/**
 * @brief 初始化PID控制器
 * @param pid       PID结构体指针
 * @param kp        比例增益
 * @param ki        积分增益 (单位 1/s)
 * @param kd        微分增益 (单位 s)
 * @param max_out   输出限幅
 * @param max_iout  积分限幅
 * @param dt        控制周期 (秒)
 * @param d_alpha   微分滤波系数 (0.3~0.8)
 */
void PID_Init(pid_t *pid, float kp, float ki, float kd,
              float max_out, float max_iout, float dt, float d_alpha);

/**
 * @brief PID计算
 * @param pid       PID结构体指针
 * @param target    目标值
 * @param feedback  反馈值
 * @return          PID输出
 */
float PID_Calc(pid_t *pid, float target, float feedback);

/**
 * @brief 重置PID内部状态
 */
void PID_Reset(pid_t *pid);

/**
 * @brief 运行时修改PID增益
 */
void PID_SetGains(pid_t *pid, float kp, float ki, float kd);

/**
 * @brief 设置死区
 * @param pid       PID结构体指针
 * @param deadband  死区宽度 (0=禁用)
 */
void PID_SetDeadband(pid_t *pid, float deadband);

/**
 * @brief 设置前馈增益
 * @param pid  PID结构体指针
 * @param ff   前馈增益 (0=禁用)
 */
void PID_SetFeedforward(pid_t *pid, float ff);

/**
 * @brief 设置输出变化率限幅
 * @param pid   PID结构体指针
 * @param rate  最大变化率 (单位/秒, 0=不限制)
 */
void PID_SetSlewRate(pid_t *pid, float rate);

/* ======================== 级联PID接口 ======================== */

/**
 * @brief 初始化级联PID (双环)
 * @param cascade       级联PID结构体指针
 * @param outer_kp/ki/kd   外环PID增益
 * @param inner_kp/ki/kd   内环PID增益
 * @param outer_max     外环输出限幅 (角速度目标限幅)
 * @param inner_max     内环输出限幅 (舵面偏转限幅)
 * @param dt            控制周期 (秒)
 * @param outer_d_alpha 外环微分滤波系数
 * @param inner_d_alpha 内环微分滤波系数
 */
void CascadePID_Init(cascade_pid_t *cascade,
                     float outer_kp, float outer_ki, float outer_kd,
                     float inner_kp, float inner_ki, float inner_kd,
                     float outer_max, float inner_max,
                     float dt, float outer_d_alpha, float inner_d_alpha);

/**
 * @brief 级联PID计算
 * @param cascade   级联PID结构体指针
 * @param target    外环目标值 (角度)
 * @param outer_fb  外环反馈 (角度)
 * @param inner_fb  内环反馈 (角速度)
 * @return          最终输出 (内环输出, 即舵面偏转量)
 *
 * @details 计算流程:
 *   1. 外环PID: angle_error → rate_cmd (角速度目标)
 *   2. 内环PID: rate_error → servo_cmd (舵面偏转)
 */
float CascadePID_Calc(cascade_pid_t *cascade,
                      float target, float outer_fb, float inner_fb);

/**
 * @brief 带前馈的级联PID计算
 * @param cascade       级联PID结构体指针
 * @param target        外环目标值 (角度)
 * @param outer_fb      外环反馈 (角度)
 * @param inner_fb      内环反馈 (角速度)
 * @param feedforward   前馈量 (直接加到内环目标上)
 * @return              最终输出
 */
float CascadePID_CalcFF(cascade_pid_t *cascade,
                        float target, float outer_fb, float inner_fb,
                        float feedforward);

/**
 * @brief 重置级联PID
 */
void CascadePID_Reset(cascade_pid_t *cascade);

/**
 * @brief 设置yaw轴角度wrap
 * @param cascade 级联PID结构体指针
 * @param enable  1=启用wrap (0~360→±180), 0=禁用
 */
void CascadePID_SetYawWrap(cascade_pid_t *cascade, uint8_t enable);

/* ======================== 工具函数 ======================== */

/**
 * @brief 角度wrap到 [-180, 180]
 * @param angle 输入角度
 * @return wrap后的角度
 */
float PID_WrapAngle(float angle);

#endif /* __PID_H */
