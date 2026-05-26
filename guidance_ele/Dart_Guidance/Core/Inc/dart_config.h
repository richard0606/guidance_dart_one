/**
 * @file    dart_config.h
 * @brief   飞镖制导系统全局配置
 * @details 定义系统所有关键参数：任务频率、PID参数、硬件引脚、限幅值等
 *          修改调参只需修改此文件，无需改动业务逻辑
 *
 * @version 2.0
 * @date    2026-05-25
 */

#ifndef __DART_CONFIG_H
#define __DART_CONFIG_H

#include "stm32h7xx_hal.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* ======================== 系统任务频率配置 ======================== */
#define IMU_TASK_FREQ_HZ        1000    /* IMU采样频率 1kHz - 姿态解算基础 */
#define CONTROL_TASK_FREQ_HZ    500     /* 控制环频率 500Hz - 双环PID */
#define STATE_TASK_FREQ_HZ      100     /* 状态机频率 100Hz - 状态切换 */
#define VISION_TASK_FREQ_HZ     100     /* 视觉数据处理频率 100Hz */

#define IMU_TASK_PERIOD_MS      (1000 / IMU_TASK_FREQ_HZ)     /* 1ms */
#define CONTROL_TASK_PERIOD_MS  (1000 / CONTROL_TASK_FREQ_HZ)  /* 2ms */
#define STATE_TASK_PERIOD_MS    (1000 / STATE_TASK_FREQ_HZ)    /* 10ms */

/* ======================== BMI088 SPI DMA配置 ======================== */
#define BMI088_SPI              SPI1
#define BMI088_SPI_TIMEOUT      10      /* SPI超时 ms (仅阻塞模式使用) */

/* CS引脚 - 使用GPIO直接操作BSRR寄存器 (单周期置位/清零) */
#define BMI088_ACCEL_CS_PORT    GPIOA
#define BMI088_ACCEL_CS_PIN     GPIO_PIN_4
#define BMI088_GYRO_CS_PORT     GPIOB
#define BMI088_GYRO_CS_PIN      GPIO_PIN_0

/* DMA配置:
 * SPI1_TX: DMA1_Stream1
 * SPI1_RX: DMA1_Stream0
 * DMA优先级: VERY_HIGH (确保实时性)
 * DMA模式: NORMAL (非循环，每次传输完停止) */

/* BMI088量程配置 */
#define BMI088_ACCEL_RANGE_24G      0x03    /* ±24g - 高动态环境 */
#define BMI088_ACCEL_ODR_1600       0x0C    /* 1600Hz ODR, OSR4 */
#define BMI088_GYRO_RANGE_2000      0x00    /* ±2000°/s */
#define BMI088_GYRO_BW_230          0x01    /* 230Hz带宽 */

/* BMI088校准采样数 */
#define BMI088_CALIB_SAMPLES        512

/* 低通滤波器配置 (一阶IIR)
 * y[n] = α * x[n] + (1-α) * y[n-1]
 * α越大: 滤波越弱，响应越快
 * α越小: 滤波越强，响应越慢
 *
 * 高震动环境推荐:
 *   加速度计: α=0.4 (截止频率~100Hz@1kHz采样)
 *   陀螺仪:  α=0.7 (截止频率~250Hz@1kHz采样) */
#define BMI088_ACCEL_FILTER_ALPHA   0.4f    /* 加速度计滤波系数 */
#define BMI088_GYRO_FILTER_ALPHA    0.7f    /* 陀螺仪滤波系数 */

/* ======================== Mahony AHRS参数 ======================== */
/* Kp: 比例增益 - 加速度计修正陀螺仪漂移的速率
 * 高震动环境：Kp较小，信任陀螺仪更多，减少加速度计干扰
 * 静态：Kp=2.0; 高震动：Kp=0.3~0.8 */
#define MAHONY_KP                   0.5f

/* Ki: 积分增益 - 陀螺仪零偏长期修正
 * 过大会导致超调，过小零偏修正慢
 * 推荐值：0.001~0.01 */
#define MAHONY_KI                   0.002f

/* 采样周期（由IMU任务频率决定） */
#define MAHONY_SAMPLE_DT            (1.0f / IMU_TASK_FREQ_HZ)

/* ======================== PID参数配置 ======================== */
/* --- Pitch轴 角速度环（内环）--- */
#define PITCH_RATE_KP               0.8f    /* 角速度环Kp */
#define PITCH_RATE_KI               0.1f    /* 角速度环Ki */
#define PITCH_RATE_KD               0.01f   /* 角速度环Kd */
#define PITCH_RATE_MAX_OUTPUT       45.0f   /* 输出限幅 (度) - 舵机偏转量 */
#define PITCH_RATE_MAX_IOUT         10.0f   /* 积分限幅 */

/* --- Pitch轴 姿态环（外环）--- */
#define PITCH_ATT_KP                6.0f    /* 姿态环Kp */
#define PITCH_ATT_KI                0.0f    /* 姿态环Ki（一般不用） */
#define PITCH_ATT_KD                0.3f    /* 姿态环Kd */
#define PITCH_ATT_MAX_OUTPUT        300.0f  /* 输出限幅 (°/s) - 角速度目标 */
#define PITCH_ATT_MAX_IOUT          5.0f    /* 积分限幅 */

/* --- Yaw轴 角速度环（内环）--- */
#define YAW_RATE_KP                 0.8f
#define YAW_RATE_KI                 0.1f
#define YAW_RATE_KD                 0.01f
#define YAW_RATE_MAX_OUTPUT         45.0f
#define YAW_RATE_MAX_IOUT           10.0f

/* --- Yaw轴 姿态环（外环）--- */
#define YAW_ATT_KP                  6.0f
#define YAW_ATT_KI                  0.0f
#define YAW_ATT_KD                  0.3f
#define YAW_ATT_MAX_OUTPUT          300.0f
#define YAW_ATT_MAX_IOUT            5.0f

/* PID微分低通滤波系数 (一阶IIR)
 * y[n] = α * x[n] + (1-α) * y[n-1]
 * α越大: 滤波越弱，响应越快 (适合内环)
 * α越小: 滤波越强，响应越慢 (适合外环)
 *
 * 外环(姿态环): α=0.6 (截止频率~150Hz@500Hz, 中等滤波)
 * 内环(角速度环): α=0.8 (截止频率~300Hz@500Hz, 弱滤波保留动态) */
#define PID_OUTER_D_ALPHA           0.6f    /* 外环微分滤波系数 */
#define PID_INNER_D_ALPHA           0.8f    /* 内环微分滤波系数 */

/* ======================== 舵机PWM配置 ======================== */
/* PWM频率: 333Hz（数字舵机标准） */
#define SERVO_PWM_FREQ_HZ           333
#define SERVO_PWM_PERIOD            (1000000 / SERVO_PWM_FREQ_HZ)  /* us */

/* 舵机行程 (us) */
#define SERVO_PITCH_MIN_US          500
#define SERVO_PITCH_MAX_US          2500
#define SERVO_PITCH_CENTER_US       1500

#define SERVO_YAW_MIN_US            500
#define SERVO_YAW_MAX_US            2500
#define SERVO_YAW_CENTER_US         1500

/* 舵机角度范围 (度) */
#define SERVO_PITCH_MIN_DEG         -45.0f
#define SERVO_PITCH_MAX_DEG         45.0f
#define SERVO_YAW_MIN_DEG           -45.0f
#define SERVO_YAW_MAX_DEG           45.0f

/* TIM时钟预分频 - 假设TIM时钟240MHz */
#define SERVO_TIM_PRESCALER         240     /* 1MHz计数频率 */
#define SERVO_TIM_PERIOD            (1000000 / SERVO_PWM_FREQ_HZ)  /* 3003 */

/* 舵机通道定义 */
#define SERVO_PITCH_TIM             TIM3
#define SERVO_PITCH_CHANNEL         TIM_CHANNEL_1
#define SERVO_YAW_TIM               TIM3
#define SERVO_YAW_CHANNEL           TIM_CHANNEL_2

/* ======================== 视觉UART配置 ======================== */
#define VISION_UART                 UART4
#define VISION_UART_BAUD            115200
#define VISION_RX_BUF_SIZE          32

/* 视觉数据帧头帧尾 (与OpenMV端一致) */
#define VISION_FRAME_HEADER         0xA5
#define VISION_FRAME_TAIL           0x5A

/* 视觉偏差限幅 (度) */
#define VISION_PITCH_MAX_DEG        30.0f
#define VISION_YAW_MAX_DEG          30.0f

/* ======================== 飞行器参数 ======================== */
#define DART_FLIGHT_TIME_MS         800     /* 飞行时间 < 1s */
#define DART_LAUNCH_ACCEL_THRESH    15.0f   /* 发射加速度阈值 (g) */
#define DART_PITCH_OFFSET_DEG       0.0f    /* 安装偏置补偿 (度) */
#define DART_YAW_OFFSET_DEG         0.0f

/* ======================== FreeRTOS任务优先级 ======================== */
/* 数字越大优先级越高 */
#define TASK_PRIO_IMU               6       /* 最高 - 实时性要求最高 */
#define TASK_PRIO_CONTROL           5       /* 次高 - 控制环 */
#define TASK_PRIO_STATE             3       /* 中等 - 状态机 */
#define TASK_PRIO_VISION            2       /* 较低 - 视觉非实时 */
#define TASK_PRIO_MONITOR           1       /* 最低 - 监控调试 */

/* FreeRTOS任务栈大小 (word) */
#define TASK_STACK_IMU              512
#define TASK_STACK_CONTROL          512
#define TASK_STACK_STATE            256
#define TASK_STACK_VISION           256
#define TASK_STACK_MONITOR          256

/* ======================== 安全限幅 ======================== */
#define MAX_SERVO_DEG               45.0f   /* 最大舵面偏转角 */
#define MAX_ANGLE_RATE_DPS          1000.0f /* 最大角速度 °/s */

/* ======================== 调试配置 ======================== */
#define DEBUG_ENABLE                1
#define DEBUG_UART                  USART1
#define DEBUG_UART_BAUD             921600

/* 调试数据输出周期 (ms) */
#define DEBUG_OUTPUT_PERIOD_MS      20      /* 50Hz */

#endif /* __DART_CONFIG_H */
