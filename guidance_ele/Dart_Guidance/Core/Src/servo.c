/**
 * @file    servo.c
 * @brief   PWM舵机控制实现
 * @details 角度→PWM线性映射，支持限幅和锁定
 *
 * PWM信号规格:
 *   频率: 333Hz (数字舵机标准)
 *   脉宽: 500us ~ 2500us
 *   中位: 1500us
 *
 * 角度映射:
 *   -45° → 500us
 *    0°  → 1500us
 *   +45° → 2500us
 *
 * @version 2.0
 * @date    2026-05-25
 */

#include "servo.h"

/* ======================== 内部辅助函数 ======================== */

/**
 * @brief 角度转PWM脉宽
 * @param angle    角度 (度)
 * @param min_us   最小脉宽
 * @param max_us   最大脉宽
 * @param min_deg  最小角度
 * @param max_deg  最大角度
 * @return 脉宽 (us)
 */
static uint16_t angle_to_pulse(float angle, uint16_t min_us, uint16_t max_us,
                                float min_deg, float max_deg)
{
    /* 线性映射: angle ∈ [min_deg, max_deg] → pulse ∈ [min_us, max_us] */
    float ratio = (angle - min_deg) / (max_deg - min_deg);
    float pulse = (float)min_us + ratio * (float)(max_us - min_us);

    /* 限幅 */
    if (pulse < (float)min_us) pulse = (float)min_us;
    if (pulse > (float)max_us) pulse = (float)max_us;

    return (uint16_t)pulse;
}

/**
 * @brief PWM脉宽转角度
 */
static float pulse_to_angle(uint16_t pulse, uint16_t min_us, uint16_t max_us,
                             float min_deg, float max_deg)
{
    float ratio = (float)(pulse - min_us) / (float)(max_us - min_us);
    return min_deg + ratio * (max_deg - min_deg);
}

/**
 * @brief 设置定时器PWM比较值
 * @details 直接操作寄存器，比HAL更快
 */
static void set_pwm_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint16_t pulse_us)
{
    /* 将脉宽(us)转换为定时器计数值 */
    uint32_t compare = (uint32_t)pulse_us;  /* 预分频后1MHz, 1us=1计数 */

    /* 直接写寄存器，避免HAL开销 */
    switch (channel) {
        case TIM_CHANNEL_1:
            htim->Instance->CCR1 = compare;
            break;
        case TIM_CHANNEL_2:
            htim->Instance->CCR2 = compare;
            break;
        case TIM_CHANNEL_3:
            htim->Instance->CCR3 = compare;
            break;
        case TIM_CHANNEL_4:
            htim->Instance->CCR4 = compare;
            break;
        default:
            break;
    }
}

/* ======================== 公开接口实现 ======================== */

/**
 * @brief 初始化舵机
 */
void Servo_Init(servo_handle_t *handle, TIM_HandleTypeDef *htim)
{
    memset(handle, 0, sizeof(servo_handle_t));
    handle->htim = htim;

    /* Pitch舵机配置 */
    handle->servos[SERVO_CH_PITCH].angle_min = SERVO_PITCH_MIN_DEG;
    handle->servos[SERVO_CH_PITCH].angle_max = SERVO_PITCH_MAX_DEG;
    handle->servos[SERVO_CH_PITCH].pulse_min = SERVO_PITCH_MIN_US;
    handle->servos[SERVO_CH_PITCH].pulse_max = SERVO_PITCH_MAX_US;
    handle->servos[SERVO_CH_PITCH].angle_deg = 0.0f;
    handle->servos[SERVO_CH_PITCH].is_locked = 0;

    /* Yaw舵机配置 */
    handle->servos[SERVO_CH_YAW].angle_min = SERVO_YAW_MIN_DEG;
    handle->servos[SERVO_CH_YAW].angle_max = SERVO_YAW_MAX_DEG;
    handle->servos[SERVO_CH_YAW].pulse_min = SERVO_YAW_MIN_US;
    handle->servos[SERVO_CH_YAW].pulse_max = SERVO_YAW_MAX_US;
    handle->servos[SERVO_CH_YAW].angle_deg = 0.0f;
    handle->servos[SERVO_CH_YAW].is_locked = 0;

    /* 启动PWM输出 */
    HAL_TIM_PWM_Start(htim, SERVO_PITCH_CHANNEL);
    HAL_TIM_PWM_Start(htim, SERVO_YAW_CHANNEL);

    /* 回中 */
    Servo_CenterAll(handle);
}

/**
 * @brief 设置舵机角度
 * @details 核心函数: 角度 → 限幅 → PWM转换 → 输出
 */
void Servo_SetAngle(servo_handle_t *handle, servo_channel_t ch, float angle)
{
    if (ch >= SERVO_CH_COUNT) return;
    servo_t *s = &handle->servos[ch];

    /* 锁定检查 */
    if (s->is_locked) return;

    /* 角度限幅 */
    if (angle < s->angle_min) angle = s->angle_min;
    if (angle > s->angle_max) angle = s->angle_max;

    /* 角度→脉宽转换 */
    uint16_t pulse = angle_to_pulse(angle, s->pulse_min, s->pulse_max,
                                     s->angle_min, s->angle_max);

    /* 选择定时器通道 */
    uint32_t tim_ch;
    if (ch == SERVO_CH_PITCH) {
        tim_ch = SERVO_PITCH_CHANNEL;
    } else {
        tim_ch = SERVO_YAW_CHANNEL;
    }

    /* 设置PWM */
    set_pwm_compare(handle->htim, tim_ch, pulse);

    /* 更新状态 */
    s->angle_deg = angle;
    s->pulse_us = pulse;
}

/**
 * @brief 直接设置PWM脉宽
 */
void Servo_SetPulse(servo_handle_t *handle, servo_channel_t ch, uint16_t pulse_us)
{
    if (ch >= SERVO_CH_COUNT) return;
    servo_t *s = &handle->servos[ch];

    if (s->is_locked) return;

    /* 脉宽限幅 */
    if (pulse_us < s->pulse_min) pulse_us = s->pulse_min;
    if (pulse_us > s->pulse_max) pulse_us = s->pulse_max;

    uint32_t tim_ch = (ch == SERVO_CH_PITCH) ? SERVO_PITCH_CHANNEL : SERVO_YAW_CHANNEL;

    set_pwm_compare(handle->htim, tim_ch, pulse_us);

    s->pulse_us = pulse_us;
    s->angle_deg = pulse_to_angle(pulse_us, s->pulse_min, s->pulse_max,
                                   s->angle_min, s->angle_max);
}

/**
 * @brief 锁定舵机
 */
void Servo_Lock(servo_handle_t *handle, servo_channel_t ch)
{
    if (ch >= SERVO_CH_COUNT) return;
    handle->servos[ch].is_locked = 1;
}

/**
 * @brief 解锁舵机
 */
void Servo_Unlock(servo_handle_t *handle, servo_channel_t ch)
{
    if (ch >= SERVO_CH_COUNT) return;
    handle->servos[ch].is_locked = 0;
}

/**
 * @brief 舵机回中
 */
void Servo_Center(servo_handle_t *handle, servo_channel_t ch)
{
    if (ch >= SERVO_CH_COUNT) return;
    servo_t *s = &handle->servos[ch];

    if (s->is_locked) return;

    uint16_t center_us = (s->pulse_min + s->pulse_max) / 2;
    uint32_t tim_ch = (ch == SERVO_CH_PITCH) ? SERVO_PITCH_CHANNEL : SERVO_YAW_CHANNEL;

    set_pwm_compare(handle->htim, tim_ch, center_us);

    s->pulse_us = center_us;
    s->angle_deg = 0.0f;
}

/**
 * @brief 全部舵机回中
 */
void Servo_CenterAll(servo_handle_t *handle)
{
    Servo_Center(handle, SERVO_CH_PITCH);
    Servo_Center(handle, SERVO_CH_YAW);
}

/**
 * @brief 获取舵机当前角度
 */
float Servo_GetAngle(servo_handle_t *handle, servo_channel_t ch)
{
    if (ch >= SERVO_CH_COUNT) return 0.0f;
    return handle->servos[ch].angle_deg;
}
