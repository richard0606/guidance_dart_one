/**
 * @file    guidance_ctrl.h
 * @brief   制导控制器 - 系统集成模块
 * @details 集成BMI088、Mahony AHRS、PID、舵机、视觉、状态机
 *          定义FreeRTOS任务和共享数据结构
 *
 * 数据流:
 *   BMI088 → Mahony AHRS → PID控制器 → 舵机输出
 *                     ↑
 *                视觉偏差修正
 *
 * @version 2.0
 * @date    2026-05-25
 */

#ifndef __GUIDANCE_CTRL_H
#define __GUIDANCE_CTRL_H

#include "dart_config.h"
#include "bmi088.h"
#include "mahony_ahrs.h"
#include "pid.h"
#include "servo.h"
#include "vision_receiver.h"
#include "state_machine.h"

/**
 * @brief 系统全局数据结构
 * @details 所有模块的共享数据，通过互斥保护
 */
typedef struct {
    /* 传感器数据 */
    bmi088_handle_t     imu;            /* BMI088 IMU句柄 */
    attitude_t          attitude;       /* 姿态数据 */

    /* 控制器 */
    cascade_pid_t       pid_pitch;      /* Pitch轴双环PID */
    cascade_pid_t       pid_yaw;        /* Yaw轴双环PID */

    /* 执行器 */
    servo_handle_t      servo;          /* 舵机句柄 */

    /* 视觉 */
    vision_handle_t     vision;         /* 视觉接收器 */

    /* 状态机 */
    state_machine_t     state_machine;  /* 状态机 */

    /* 目标值 */
    float target_pitch;                 /* 目标pitch角度 (度) */
    float target_yaw;                   /* 目标yaw角度 (度) */

    /* 调试数据 */
    float debug_pitch_target;           /* pitch目标 (调试) */
    float debug_pitch_feedback;         /* pitch反馈 */
    float debug_pitch_output;           /* pitch输出 */
    float debug_yaw_target;             /* yaw目标 */
    float debug_yaw_feedback;           /* yaw反馈 */
    float debug_yaw_output;             /* yaw输出 */
    uint32_t loop_time_us;              /* 控制环耗时 (us) */

    /* 系统标志 */
    uint8_t system_ready;               /* 系统就绪标志 */
} guidance_data_t;

/**
 * @brief 初始化制导系统
 * @param data 全局数据结构指针
 * @details 初始化所有硬件外设和软件模块
 */
void Guidance_Init(guidance_data_t *data);

/**
 * @brief IMU数据采集任务 (1kHz, SPI DMA模式)
 * @param arg FreeRTOS任务参数 (guidance_data_t指针)
 * @details 最高优先级任务，使用SPI DMA非阻塞读取
 *          1. 启动BMI088 DMA读取 (非阻塞，立即返回)
 *          2. 等待DMA完成信号量 (阻塞等待，不消耗CPU)
 *          3. Mahony姿态解算
 *          4. 发送信号量通知控制任务
 *          5. 提前启动下一次DMA读取 (与控制任务并行)
 *
 * 时间线 @1kHz:
 *   t=0us:    BMI088_StartRead() → 启动加速度计DMA
 *   t=30us:   加速度计DMA完成 → 自动启动陀螺仪DMA
 *   t=60us:   陀螺仪DMA完成 → 释放信号量
 *   t=60us:   本任务唤醒 → Mahony解算 (~15us)
 *   t=80us:   通知控制任务 → 启动下一次DMA
 *   t=1000us: 下一个周期
 *
 * DMA传输期间CPU可执行控制任务，实现任务级并行
 */
void Task_IMU(void *arg);

/**
 * @brief 控制任务 (500Hz)
 * @param arg FreeRTOS任务参数
 * @details 等待IMU信号量后执行
 *          1. 读取当前姿态
 *          2. 读取视觉目标修正
 *          3. 双环PID计算
 *          4. 输出舵机控制
 */
void Task_Control(void *arg);

/**
 * @brief 状态机任务 (100Hz)
 * @param arg FreeRTOS任务参数
 * @details 管理系统状态转移
 *          处理解锁/发射/超时等事件
 */
void Task_StateMachine(void *arg);

/**
 * @brief 视觉数据处理任务 (100Hz)
 * @param arg FreeRTOS任务参数
 * @details 处理UART接收到的视觉偏差数据
 */
void Task_Vision(void *arg);

/**
 * @brief 调试输出任务 (50Hz)
 * @param arg FreeRTOS任务参数
 * @details 输出系统状态和关键数据到调试串口
 */
void Task_Monitor(void *arg);

#endif /* __GUIDANCE_CTRL_H */
