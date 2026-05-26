/**
 * @file    state_machine.h
 * @brief   RM飞镖飞控状态机
 * @details 管理飞镖从待机到飞行结束的完整生命周期
 *
 * 状态转移图:
 *
 *   STANDBY ──(arm_cmd)──> ARMED ──(accel>thresh 5ms)──> LAUNCH_DETECT
 *      ↑                    ↑                                  │
 *      │                    │                           (accel>thresh 15ms)
 *      │                    │                                  │
 *      │                    │                                  ▼
 *      │                    │                            RAIL_EXIT (50ms)
 *      │                    │                                  │
 *      │                    │                           (rail_time OK)
 *      │                    │                                  │
 *      │                    │                                  ▼
 *      │                    │                         ATTITUDE_STABLE (30ms)
 *      │                    │                                  │
 *      │                    │                          (attitude OK)
 *      │                    │                                  │
 *      │                    │                                  ▼
 *      │                    └──────────────(disarm)────── GUIDING (800ms)
 *      │                                                       │
 *      │                                                (timeout)
 *      │                                                       │
 *      └─────────────────────────────────────────────── FINISHED
 *
 *   任意状态 ──(error)──> ERROR
 *   任意状态 ──(disarm)──> STANDBY (非飞行状态)
 *
 * @version 3.0
 * @date    2026-05-26
 */

#ifndef __STATE_MACHINE_H
#define __STATE_MACHINE_H

#include "dart_config.h"

/* ======================== 状态配置常量 ======================== */

/* 发射检测参数 */
#define LAUNCH_ACCEL_THRESH_G       15.0f   /* 发射加速度阈值 (g) */
#define LAUNCH_CONFIRM_MS           5       /* 发射确认时间 (ms) - 加速度持续超阈值 */
#define LAUNCH_DEBOUNCE_MS          2       /* 发射消抖时间 (ms) */

/* 离轨阶段参数 */
#define RAIL_EXIT_TIME_MS           50      /* 离轨延时 (ms) - 确保飞镖完全离轨 */
#define RAIL_EXIT_MIN_ACCEL_G       5.0f    /* 离轨最小加速度 (g) - 检测是否卡轨 */

/* 姿态稳定阶段参数 */
#define ATTITUDE_STABLE_TIME_MS     30      /* 姿态稳定时间 (ms) - AHRS收敛 */
#define ATTITUDE_STABLE_PITCH_DEG   45.0f   /* 姿态稳定pitch阈值 (°) */
#define ATTITUDE_STABLE_RATE_DPS    500.0f  /* 姿态稳定角速度阈值 (°/s) */

/* 飞行阶段参数 */
#define DART_FLIGHT_TIME_MS_CFG     800     /* 最大飞行时间 (ms) */

/* 安全保护参数 */
#define IMU_HEALTH_TIMEOUT_MS       50      /* IMU数据超时 (ms) */
#define SERVO_FAILSAFE_ANGLE_DEG    30.0f   /* 舵机失效偏转角 (°) */
#define STATE_TIMEOUT_MS            2000    /* 状态超时 (ms) - 防止卡死 */

/* ======================== 状态枚举 ======================== */

/**
 * @brief 系统状态枚举
 * @details 按飞行时序排列，数值递增
 */
typedef enum {
    STATE_STANDBY = 0,      /* 0: 待机 - 等待解锁指令 */
    STATE_ARMED,            /* 1: 已解锁 - 等待发射 */
    STATE_LAUNCH_DETECT,    /* 2: 发射检测 - 确认发射中 */
    STATE_RAIL_EXIT,        /* 3: 离轨延时 - 等待飞镖离开发射架 */
    STATE_ATTITUDE_STABLE,  /* 4: 姿态稳定 - AHRS收敛等待 */
    STATE_GUIDING,          /* 5: 视觉制导 - PID控制飞行 */
    STATE_FINISHED,         /* 6: 飞行结束 - 超时/命中 */
    STATE_ERROR             /* 7: 错误 - 安全停机 */
} system_state_t;

/**
 * @brief 系统事件枚举
 * @details 触发状态转移的事件
 */
typedef enum {
    EVENT_NONE = 0,             /* 无事件 */
    EVENT_ARM_CMD,              /* 解锁指令 */
    EVENT_DISARM_CMD,           /* 锁定指令 */
    EVENT_LAUNCH_ACCEL,         /* 加速度超阈值 (瞬时) */
    EVENT_LAUNCH_CONFIRMED,     /* 发射确认 (持续超阈值) */
    EVENT_RAIL_EXIT_DONE,       /* 离轨完成 */
    EVENT_ATTITUDE_STABLE,      /* 姿态稳定 */
    EVENT_FLIGHT_TIMEOUT,       /* 飞行超时 */
    EVENT_IMU_ERROR,            /* IMU故障 */
    EVENT_SERVO_ERROR,          /* 舵机故障 */
    EVENT_STATE_TIMEOUT,        /* 状态超时 (防卡死) */
    EVENT_RESET                 /* 系统重置 */
} system_event_t;

/**
 * @brief 发射检测状态
 * @details 独立追踪加速度持续时间，避免误触发
 */
typedef struct {
    uint8_t  accel_exceeded;        /* 加速度是否超阈值 */
    uint32_t exceed_start_tick;     /* 超阈值开始时刻 */
    uint32_t exceed_duration_ms;    /* 持续超阈值时间 */
    float    max_accel_g;           /* 检测到的最大加速度 (g) */
    uint8_t  confirmed;             /* 发射确认标志 */
} launch_detector_t;

/**
 * @brief 系统健康状态
 * @details 各子系统运行状态，用于故障检测
 */
typedef struct {
    uint8_t  imu_healthy;           /* IMU数据正常 */
    uint8_t  imu_data_timeout;      /* IMU数据超时 */
    uint32_t imu_last_data_tick;    /* 最近一次IMU数据时间戳 */
    uint32_t imu_error_count;       /* IMU错误计数 */

    uint8_t  servo_healthy;         /* 舵机正常 */
    uint32_t servo_error_count;     /* 舵机错误计数 */

    uint8_t  vision_available;      /* 视觉数据可用 */
    uint8_t  pid_saturated;         /* PID输出饱和 */
} health_status_t;

/**
 * @brief 状态机句柄
 * @details 包含状态、事件、健康监控、发射检测
 */
typedef struct {
    /* 状态 */
    system_state_t current_state;       /* 当前状态 */
    system_state_t prev_state;          /* 前一状态 */

    /* 事件 */
    system_event_t pending_event;       /* 待处理事件 */
    system_event_t last_event;          /* 最近一次事件 */

    /* 时间戳 */
    uint32_t state_enter_tick;          /* 进入当前状态的时刻 */
    uint32_t launch_tick;               /* 发射确认时刻 */
    uint32_t flight_time_ms;            /* 已飞行时间 */

    /* 发射检测 */
    launch_detector_t launch;           /* 发射检测器 */

    /* 健康状态 */
    health_status_t health;             /* 系统健康状态 */

    /* 标志 */
    uint8_t is_armed;                   /* 解锁标志 */
    uint8_t pid_enabled;                /* PID使能标志 */
    uint8_t servo_enabled;              /* 舵机使能标志 */

    /* 统计 */
    uint32_t state_transitions;         /* 状态转移计数 */
    uint32_t total_flight_time_ms;      /* 累计飞行时间 */

    /* 调试 */
    char last_event_name[16];           /* 最近事件名称 */
    char last_state_name[16];           /* 最近状态名称 */
} state_machine_t;

/* ======================== 状态机接口 ======================== */

/**
 * @brief 初始化状态机
 * @param sm 状态机句柄
 */
void SM_Init(state_machine_t *sm);

/**
 * @brief 触发事件
 * @param sm    状态机句柄
 * @param event 事件类型
 * @details 事件被缓存，在SM_Update中处理
 *          多次触发同一事件只保留最后一次
 */
void SM_TriggerEvent(state_machine_t *sm, system_event_t event);

/**
 * @brief 更新状态机 (主循环调用)
 * @param sm 状态机句柄
 * @details 周期性调用 (100Hz):
 *   1. 更新健康状态
 *   2. 处理待处理事件
 *   3. 执行当前状态逻辑
 *   4. 检查状态超时
 */
void SM_Update(state_machine_t *sm);

/* ======================== 发射检测接口 ======================== */

/**
 * @brief 更新发射检测器
 * @param sm        状态机句柄
 * @param accel_g   当前加速度 (单位: g)
 * @details 在IMU任务中调用 (1kHz)
 *          检测加速度是否持续超过阈值
 */
void SM_UpdateLaunchDetector(state_machine_t *sm, float accel_g);

/* ======================== 健康监控接口 ======================== */

/**
 * @brief 报告IMU数据就绪
 * @param sm 状态机句柄
 * @details 在IMU任务中每次读取成功后调用
 */
void SM_ReportIMUData(state_machine_t *sm);

/**
 * @brief 报告IMU错误
 * @param sm 状态机句柄
 */
void SM_ReportIMUError(state_machine_t *sm);

/**
 * @brief 报告舵机状态
 * @param sm        状态机句柄
 * @param healthy   1=正常, 0=故障
 */
void SM_ReportServoStatus(state_machine_t *sm, uint8_t healthy);

/**
 * @brief 报告视觉数据状态
 * @param sm        状态机句柄
 * @param available 1=可用, 0=超时
 */
void SM_ReportVisionStatus(state_machine_t *sm, uint8_t available);

/**
 * @brief 报告PID饱和状态
 * @param sm        状态机句柄
 * @param saturated 1=饱和, 0=正常
 */
void SM_ReportPIDSaturated(state_machine_t *sm, uint8_t saturated);

/* ======================== 查询接口 ======================== */

/**
 * @brief 获取当前状态
 */
system_state_t SM_GetState(state_machine_t *sm);

/**
 * @brief 获取状态名称
 */
const char* SM_GetStateName(system_state_t state);

/**
 * @brief 获取事件名称
 */
const char* SM_GetEventName(system_event_t event);

/**
 * @brief 获取已飞行时间 (ms)
 */
uint32_t SM_GetFlightTime(state_machine_t *sm);

/**
 * @brief 检查PID是否使能
 * @retval 1 PID应执行控制
 * @retval 0 PID应停止输出
 */
uint8_t SM_IsPIDEnabled(state_machine_t *sm);

/**
 * @brief 检查舵机是否使能
 * @retval 1 舵机应响应控制
 * @retval 0 舵机应锁定/回中
 */
uint8_t SM_IsServoEnabled(state_machine_t *sm);

/**
 * @brief 检查是否在飞行中 (LAUNCH_DETECT ~ GUIDING)
 */
uint8_t SM_IsInFlight(state_machine_t *sm);

/**
 * @brief 获取状态停留时间 (ms)
 */
uint32_t SM_GetStateDuration(state_machine_t *sm);

#endif /* __STATE_MACHINE_H */
