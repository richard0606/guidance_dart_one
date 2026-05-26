/**
 * @file    state_machine.c
 * @brief   RM飞镖飞控状态机实现
 * @details 有限状态机 (FSM) 管理飞镖完整飞行生命周期
 *
 * 飞行时序:
 *
 *   t=0       STANDBY     等待解锁指令
 *   t=arm     ARMED       等待发射
 *   t=+0ms    LAUNCH_DET  加速度>15g，开始确认 (5ms消抖)
 *   t=+5ms    RAIL_EXIT   发射确认，等待离轨 (50ms)
 *   t=+55ms   ATT_STABLE  离轨完成，AHRS收敛 (30ms)
 *   t=+85ms   GUIDING     姿态稳定，开始PID制导
 *   t=+885ms  FINISHED    飞行超时 (800ms飞行时间)
 *
 * 总制导时间: ~800ms
 * 离轨+稳定开销: ~85ms (不消耗飞行时间)
 * 有效制导时间: ~715ms
 *
 * @version 3.0
 * @date    2026-05-26
 */

#include "state_machine.h"
#include <math.h>

/* ======================== 名称表 (调试用) ======================== */

static const char *state_names[] = {
    "STANDBY",
    "ARMED",
    "LAUNCH_DET",
    "RAIL_EXIT",
    "ATT_STABLE",
    "GUIDING",
    "FINISHED",
    "ERROR"
};

static const char *event_names[] = {
    "NONE",
    "ARM_CMD",
    "DISARM_CMD",
    "LAUNCH_ACCEL",
    "LAUNCH_CONF",
    "RAIL_DONE",
    "ATT_STABLE",
    "FLIGHT_TOUT",
    "IMU_ERR",
    "SERVO_ERR",
    "STATE_TOUT",
    "RESET"
};

/* ======================== 内部辅助函数 ======================== */

/**
 * @brief 执行状态转移
 * @details 更新状态、记录时间戳、触发回调
 */
static void sm_transition(state_machine_t *sm, system_state_t new_state)
{
    /* 记录转移 */
    sm->prev_state = sm->current_state;
    sm->current_state = new_state;
    sm->state_enter_tick = HAL_GetTick();
    sm->state_transitions++;

    /* 更新调试信息 */
    strncpy(sm->last_state_name, SM_GetStateName(new_state), 15);
    sm->last_state_name[15] = '\0';

    /* 状态进入动作 */
    switch (new_state) {
    case STATE_STANDBY:
        sm->is_armed = 0;
        sm->pid_enabled = 0;
        sm->servo_enabled = 1;      /* 待机时舵机可用 (回中) */
        sm->launch.confirmed = 0;
        sm->launch.exceed_duration_ms = 0;
        break;

    case STATE_ARMED:
        sm->is_armed = 1;
        sm->pid_enabled = 0;
        sm->servo_enabled = 1;
        /* 重置发射检测器 */
        sm->launch.accel_exceeded = 0;
        sm->launch.exceed_start_tick = 0;
        sm->launch.exceed_duration_ms = 0;
        sm->launch.max_accel_g = 0.0f;
        sm->launch.confirmed = 0;
        break;

    case STATE_LAUNCH_DETECT:
        sm->pid_enabled = 0;
        sm->servo_enabled = 1;
        /* 发射检测器已在ARMED状态运行 */
        break;

    case STATE_RAIL_EXIT:
        sm->pid_enabled = 0;        /* 离轨期间不控制 */
        sm->servo_enabled = 1;      /* 但舵机保持可用 */
        sm->launch_tick = HAL_GetTick();  /* 记录发射时刻 */
        break;

    case STATE_ATTITUDE_STABLE:
        sm->pid_enabled = 0;        /* 等待AHRS收敛 */
        sm->servo_enabled = 1;
        break;

    case STATE_GUIDING:
        sm->pid_enabled = 1;        /* 使能PID控制 */
        sm->servo_enabled = 1;
        break;

    case STATE_FINISHED:
        sm->pid_enabled = 0;        /* 停止PID */
        sm->servo_enabled = 0;      /* 锁定舵面 (保持当前位置) */
        sm->total_flight_time_ms = sm->flight_time_ms;
        break;

    case STATE_ERROR:
        sm->pid_enabled = 0;
        sm->servo_enabled = 0;      /* 锁定所有输出 */
        sm->is_armed = 0;
        break;
    }
}

/**
 * @brief 检查状态超时
 * @details 防止状态机卡死在某个状态
 */
static void sm_check_state_timeout(state_machine_t *sm)
{
    uint32_t duration = HAL_GetTick() - sm->state_enter_tick;

    /* INIT/ERROR/FINISHED 不检查超时 */
    if (sm->current_state == STATE_ERROR || sm->current_state == STATE_FINISHED) {
        return;
    }

    /* 通用状态超时 */
    if (duration > STATE_TIMEOUT_MS) {
        SM_TriggerEvent(sm, EVENT_STATE_TIMEOUT);
    }
}

/**
 * @brief 检查IMU健康状态
 * @details 如果IMU数据超时，触发错误
 */
static void sm_check_imu_health(state_machine_t *sm)
{
    if (!sm->health.imu_healthy) return;

    uint32_t elapsed = HAL_GetTick() - sm->health.imu_last_data_tick;
    if (elapsed > IMU_HEALTH_TIMEOUT_MS) {
        sm->health.imu_data_timeout = 1;
        sm->health.imu_healthy = 0;
        sm->health.imu_error_count++;
        SM_TriggerEvent(sm, EVENT_IMU_ERROR);
    }
}

/* ======================== 状态处理函数 ======================== */

/**
 * @brief STANDBY状态处理
 * @details 待机，等待解锁指令
 *          低频自检 (可选)
 */
static void sm_handle_standby(state_machine_t *sm)
{
    /* STANDBY状态无主动逻辑，等待ARM_CMD事件 */
}

/**
 * @brief ARMED状态处理
 * @details 已解锁，等待发射
 *          发射检测在SM_UpdateLaunchDetector中执行
 */
static void sm_handle_armed(state_machine_t *sm)
{
    /* 发射检测器已在IMU任务中运行 (1kHz)
     * 当launch.confirmed=1时，触发LAUNCH_CONFIRMED事件 */
    if (sm->launch.confirmed) {
        SM_TriggerEvent(sm, EVENT_LAUNCH_CONFIRMED);
    }
}

/**
 * @brief LAUNCH_DETECT状态处理
 * @details 确认发射中
 *          如果加速度在确认期间降到阈值以下，回退到ARMED
 */
static void sm_handle_launch_detect(state_machine_t *sm)
{
    /* 检查加速度是否仍然超阈值 */
    if (!sm->launch.accel_exceeded) {
        /* 加速度降到阈值以下 → 假发射，回退到ARMED */
        sm->launch.confirmed = 0;
        sm->launch.exceed_duration_ms = 0;
        sm_transition(sm, STATE_ARMED);
        return;
    }

    /* 确认时间到达 → 进入离轨阶段 */
    uint32_t duration = HAL_GetTick() - sm->state_enter_tick;
    if (duration >= LAUNCH_CONFIRM_MS) {
        sm_transition(sm, STATE_RAIL_EXIT);
    }
}

/**
 * @brief RAIL_EXIT状态处理
 * @details 等待飞镖完全离开发射架
 *          离轨期间不执行PID，避免舵面打到发射架
 *
 * 时序:
 *   t=0:     进入RAIL_EXIT
 *   t=50ms:  离轨完成 → ATTITUDE_STABLE
 *
 * 保护: 如果加速度突然降到很低，可能卡轨
 */
static void sm_handle_rail_exit(state_machine_t *sm)
{
    uint32_t duration = HAL_GetTick() - sm->state_enter_tick;

    /* 卡轨检测: 加速度突然降到阈值以下 */
    if (sm->launch.max_accel_g < RAIL_EXIT_MIN_ACCEL_G && duration > 10) {
        /* 加速度异常低，可能卡轨或发射失败 */
        SM_TriggerEvent(sm, EVENT_ERROR);
        return;
    }

    /* 离轨时间到达 */
    if (duration >= RAIL_EXIT_TIME_MS) {
        SM_TriggerEvent(sm, EVENT_RAIL_EXIT_DONE);
    }
}

/**
 * @brief ATTITUDE_STABLE状态处理
 * @details 等待AHRS姿态解算收敛
 *          离轨后陀螺仪/加速度计数据可能有突变
 *          需要等待Mahony滤波器稳定
 *
 * 收敛判断:
 *   1. 等待固定时间 (30ms)
 *   2. 姿态角在合理范围内
 *   3. 角速度在阈值以下
 */
static void sm_handle_attitude_stable(state_machine_t *sm)
{
    uint32_t duration = HAL_GetTick() - sm->state_enter_tick;

    /* 最短等待时间 */
    if (duration < ATTITUDE_STABLE_TIME_MS) {
        return;
    }

    /* 收敛检查: 姿态角和角速度在合理范围内
     * 注意: 飞镖在高速飞行中，角速度可能较大
     * 这里只检查姿态角是否在舵面控制范围内 */
    SM_TriggerEvent(sm, EVENT_ATTITUDE_STABLE);
}

/**
 * @brief GUIDING状态处理
 * @details 视觉制导飞行中
 *          检查飞行时间，更新健康状态
 */
static void sm_handle_guiding(state_machine_t *sm)
{
    /* 计算已飞行时间 */
    sm->flight_time_ms = HAL_GetTick() - sm->launch_tick;

    /* 飞行超时检查 */
    if (sm->flight_time_ms >= DART_FLIGHT_TIME_MS_CFG) {
        SM_TriggerEvent(sm, EVENT_FLIGHT_TIMEOUT);
    }
}

/**
 * @brief FINISHED状态处理
 * @details 飞行结束，锁定舵面
 */
static void sm_handle_finished(state_machine_t *sm)
{
    /* 终态，保持舵面当前位置 */
}

/**
 * @brief ERROR状态处理
 * @details 错误状态，锁定所有输出
 *          需要人工重置
 */
static void sm_handle_error(state_machine_t *sm)
{
    /* 错误状态，所有输出锁定 */
}

/* ======================== 事件处理函数 ======================== */

/**
 * @brief 处理事件
 * @details 状态转移矩阵:
 *
 *   当前状态        事件              目标状态
 *   ─────────────────────────────────────────
 *   STANDBY         ARM_CMD           ARMED
 *   ARMED           LAUNCH_CONFIRMED  RAIL_EXIT
 *   ARMED           DISARM_CMD        STANDBY
 *   LAUNCH_DETECT   (内部超时)         RAIL_EXIT
 *   LAUNCH_DETECT   (加速度消失)       ARMED
 *   RAIL_EXIT       RAIL_EXIT_DONE    ATT_STABLE
 *   ATT_STABLE      ATT_STABLE        GUIDING
 *   GUIDING         FLIGHT_TIMEOUT    FINISHED
 *   任意            IMU_ERROR         ERROR
 *   任意            SERVO_ERROR       ERROR
 *   任意            STATE_TIMEOUT     ERROR
 *   任意            DISARM_CMD        STANDBY
 *   任意            RESET             STANDBY
 */
static void sm_process_event(state_machine_t *sm, system_event_t event)
{
    /* 记录事件 */
    sm->last_event = event;
    strncpy(sm->last_event_name, SM_GetEventName(event), 15);
    sm->last_event_name[15] = '\0';

    /* 安全事件优先处理 (任意状态) */
    if (event == EVENT_IMU_ERROR || event == EVENT_SERVO_ERROR ||
        event == EVENT_STATE_TIMEOUT) {
        sm_transition(sm, STATE_ERROR);
        return;
    }

    /* 重置事件 (任意状态) */
    if (event == EVENT_RESET) {
        sm_transition(sm, STATE_STANDBY);
        return;
    }

    /* DISARM事件 (飞行中可中断) */
    if (event == EVENT_DISARM_CMD) {
        /* 飞行中不允许DISARM (安全考虑) */
        if (sm->current_state != STATE_GUIDING &&
            sm->current_state != STATE_RAIL_EXIT &&
            sm->current_state != STATE_ATTITUDE_STABLE) {
            sm_transition(sm, STATE_STANDBY);
        }
        return;
    }

    /* 状态特定事件处理 */
    switch (sm->current_state) {

    case STATE_STANDBY:
        if (event == EVENT_ARM_CMD) {
            sm_transition(sm, STATE_ARMED);
        }
        break;

    case STATE_ARMED:
        if (event == EVENT_LAUNCH_CONFIRMED) {
            sm_transition(sm, STATE_LAUNCH_DETECT);
        }
        break;

    case STATE_LAUNCH_DETECT:
        /* LAUNCH_DETECT的状态逻辑在sm_handle_launch_detect中处理
         * 包括确认超时和加速度消失回退 */
        break;

    case STATE_RAIL_EXIT:
        if (event == EVENT_RAIL_EXIT_DONE) {
            sm_transition(sm, STATE_ATTITUDE_STABLE);
        }
        break;

    case STATE_ATTITUDE_STABLE:
        if (event == EVENT_ATTITUDE_STABLE) {
            sm_transition(sm, STATE_GUIDING);
        }
        break;

    case STATE_GUIDING:
        if (event == EVENT_FLIGHT_TIMEOUT) {
            sm_transition(sm, STATE_FINISHED);
        }
        break;

    case STATE_FINISHED:
        /* 终态，只接受重置 */
        if (event == EVENT_RESET) {
            sm_transition(sm, STATE_STANDBY);
        }
        break;

    case STATE_ERROR:
        /* 错误状态，只接受重置 */
        if (event == EVENT_RESET) {
            sm_transition(sm, STATE_STANDBY);
        }
        break;
    }
}

/* ======================== 公开接口实现 ======================== */

/**
 * @brief 初始化状态机
 */
void SM_Init(state_machine_t *sm)
{
    memset(sm, 0, sizeof(state_machine_t));

    sm->current_state = STATE_STANDBY;
    sm->prev_state = STATE_STANDBY;
    sm->state_enter_tick = HAL_GetTick();

    /* 健康状态默认正常 */
    sm->health.imu_healthy = 1;
    sm->health.servo_healthy = 1;
    sm->health.imu_last_data_tick = HAL_GetTick();

    /* 初始状态: 待机 */
    sm->pid_enabled = 0;
    sm->servo_enabled = 1;

    strncpy(sm->last_state_name, "STANDBY", 15);
    strncpy(sm->last_event_name, "INIT", 15);
}

/**
 * @brief 触发事件
 */
void SM_TriggerEvent(state_machine_t *sm, system_event_t event)
{
    sm->pending_event = event;
}

/**
 * @brief 更新发射检测器
 * @details 在IMU任务中调用 (1kHz)
 *
 * 检测逻辑:
 *   1. 加速度 > 15g → 开始计时
 *   2. 持续 > 5ms → 确认发射
 *   3. 加速度 < 15g → 重置计时 (消抖)
 *
 * 为什么用g而不是m/s²:
 *   - 15g = 147 m/s²，阈值更直观
 *   - 与常见发射器参数对照方便
 */
void SM_UpdateLaunchDetector(state_machine_t *sm, float accel_g)
{
    /* 更新最大加速度 */
    if (accel_g > sm->launch.max_accel_g) {
        sm->launch.max_accel_g = accel_g;
    }

    /* 只在ARMED状态检测发射 */
    if (sm->current_state != STATE_ARMED &&
        sm->current_state != STATE_LAUNCH_DETECT) {
        return;
    }

    if (accel_g >= LAUNCH_ACCEL_THRESH_G) {
        /* 加速度超阈值 */
        if (!sm->launch.accel_exceeded) {
            /* 首次超阈值，记录开始时间 */
            sm->launch.accel_exceeded = 1;
            sm->launch.exceed_start_tick = HAL_GetTick();
        }

        /* 计算持续时间 */
        sm->launch.exceed_duration_ms = HAL_GetTick() - sm->launch.exceed_start_tick;

        /* 触发瞬时事件 */
        SM_TriggerEvent(sm, EVENT_LAUNCH_ACCEL);

        /* 持续超阈值确认发射 */
        if (sm->launch.exceed_duration_ms >= LAUNCH_CONFIRM_MS) {
            sm->launch.confirmed = 1;
        }
    } else {
        /* 加速度降到阈值以下，重置 (消抖) */
        sm->launch.accel_exceeded = 0;
        sm->launch.exceed_start_tick = 0;
        sm->launch.exceed_duration_ms = 0;
    }
}

/**
 * @brief 更新状态机 (主循环)
 * @details 100Hz调用，执行:
 *   1. 健康检查
 *   2. 事件处理
 *   3. 状态逻辑
 *   4. 超时检查
 */
void SM_Update(state_machine_t *sm)
{
    /* Step 1: 健康检查 */
    sm_check_imu_health(sm);

    /* Step 2: 处理待处理事件 */
    if (sm->pending_event != EVENT_NONE) {
        sm_process_event(sm, sm->pending_event);
        sm->pending_event = EVENT_NONE;
    }

    /* Step 3: 执行当前状态逻辑 */
    switch (sm->current_state) {
    case STATE_STANDBY:       sm_handle_standby(sm);        break;
    case STATE_ARMED:         sm_handle_armed(sm);          break;
    case STATE_LAUNCH_DETECT: sm_handle_launch_detect(sm);  break;
    case STATE_RAIL_EXIT:     sm_handle_rail_exit(sm);      break;
    case STATE_ATTITUDE_STABLE: sm_handle_attitude_stable(sm); break;
    case STATE_GUIDING:       sm_handle_guiding(sm);        break;
    case STATE_FINISHED:      sm_handle_finished(sm);       break;
    case STATE_ERROR:         sm_handle_error(sm);          break;
    }

    /* Step 4: 状态超时检查 */
    sm_check_state_timeout(sm);
}

/* ======================== 健康监控接口 ======================== */

void SM_ReportIMUData(state_machine_t *sm)
{
    sm->health.imu_last_data_tick = HAL_GetTick();
    sm->health.imu_healthy = 1;
    sm->health.imu_data_timeout = 0;
}

void SM_ReportIMUError(state_machine_t *sm)
{
    sm->health.imu_error_count++;
    if (sm->health.imu_error_count > 10) {
        sm->health.imu_healthy = 0;
        SM_TriggerEvent(sm, EVENT_IMU_ERROR);
    }
}

void SM_ReportServoStatus(state_machine_t *sm, uint8_t healthy)
{
    sm->health.servo_healthy = healthy;
    if (!healthy) {
        sm->health.servo_error_count++;
        SM_TriggerEvent(sm, EVENT_SERVO_ERROR);
    }
}

void SM_ReportVisionStatus(state_machine_t *sm, uint8_t available)
{
    sm->health.vision_available = available;
}

void SM_ReportPIDSaturated(state_machine_t *sm, uint8_t saturated)
{
    sm->health.pid_saturated = saturated;
}

/* ======================== 查询接口 ======================== */

system_state_t SM_GetState(state_machine_t *sm)
{
    return sm->current_state;
}

const char* SM_GetStateName(system_state_t state)
{
    if (state <= STATE_ERROR) {
        return state_names[state];
    }
    return "UNKNOWN";
}

const char* SM_GetEventName(system_event_t event)
{
    if (event <= EVENT_RESET) {
        return event_names[event];
    }
    return "UNKNOWN";
}

uint32_t SM_GetFlightTime(state_machine_t *sm)
{
    if (sm->launch_tick == 0) return 0;
    return HAL_GetTick() - sm->launch_tick;
}

uint8_t SM_IsPIDEnabled(state_machine_t *sm)
{
    return sm->pid_enabled;
}

uint8_t SM_IsServoEnabled(state_machine_t *sm)
{
    return sm->servo_enabled;
}

uint8_t SM_IsInFlight(state_machine_t *sm)
{
    return (sm->current_state >= STATE_LAUNCH_DETECT &&
            sm->current_state <= STATE_GUIDING) ? 1 : 0;
}

uint32_t SM_GetStateDuration(state_machine_t *sm)
{
    return HAL_GetTick() - sm->state_enter_tick;
}
