/**
 * @file    servo.h
 * @brief   PWM舵机控制模块
 * @details 控制pitch和yaw两个舵机
 *          支持角度→PWM转换、限幅保护、紧急锁定
 *
 * @version 2.0
 * @date    2026-05-25
 */

#ifndef __SERVO_H
#define __SERVO_H

#include "dart_config.h"

/**
 * @brief 舵机通道枚举
 */
typedef enum {
    SERVO_CH_PITCH = 0,     /* 俯仰舵机 */
    SERVO_CH_YAW,           /* 偏航舵机 */
    SERVO_CH_COUNT          /* 舵机数量 */
} servo_channel_t;

/**
 * @brief 舵机状态
 */
typedef struct {
    float angle_deg;        /* 当前角度 (度) */
    float angle_min;        /* 最小角度 */
    float angle_max;        /* 最大角度 */
    uint16_t pulse_us;      /* 当前PWM脉宽 (us) */
    uint16_t pulse_min;     /* 最小脉宽 (us) */
    uint16_t pulse_max;     /* 最大脉宽 (us) */
    uint8_t is_locked;      /* 锁定标志 (锁定时舵机不动) */
} servo_t;

/**
 * @brief 舵机组句柄
 */
typedef struct {
    servo_t servos[SERVO_CH_COUNT];
    TIM_HandleTypeDef *htim;    /* 定时器句柄 */
} servo_handle_t;

/**
 * @brief 初始化舵机
 * @param handle 舵机句柄
 * @param htim   定时器句柄
 */
void Servo_Init(servo_handle_t *handle, TIM_HandleTypeDef *htim);

/**
 * @brief 设置舵机角度
 * @param handle 舵机句柄
 * @param ch     舵机通道
 * @param angle  目标角度 (度)
 * @details 自动限幅到有效范围，转换为PWM脉宽
 */
void Servo_SetAngle(servo_handle_t *handle, servo_channel_t ch, float angle);

/**
 * @brief 设置舵机PWM脉宽 (直接控制)
 * @param handle   舵机句柄
 * @param ch       舵机通道
 * @param pulse_us 脉宽 (us)
 */
void Servo_SetPulse(servo_handle_t *handle, servo_channel_t ch, uint16_t pulse_us);

/**
 * @brief 锁定舵机
 * @details 锁定后SetAngle/SetPulse不会生效
 */
void Servo_Lock(servo_handle_t *handle, servo_channel_t ch);

/**
 * @brief 解锁舵机
 */
void Servo_Unlock(servo_handle_t *handle, servo_channel_t ch);

/**
 * @brief 舵机回中
 * @details 将指定舵机回到中心位置
 */
void Servo_Center(servo_handle_t *handle, servo_channel_t ch);

/**
 * @brief 全部舵机回中
 */
void Servo_CenterAll(servo_handle_t *handle);

/**
 * @brief 获取舵机当前角度
 */
float Servo_GetAngle(servo_handle_t *handle, servo_channel_t ch);

#endif /* __SERVO_H */
