/**
 * @file    mahony_ahrs.h
 * @brief   Mahony AHRS姿态解算算法
 * @details 基于四元数的互补滤波器，融合陀螺仪+加速度计
 *          适合高震动、高动态环境
 *          输出: 四元数、欧拉角(roll/pitch/yaw)、角速度
 *
 * @version 2.0
 * @date    2026-05-25
 */

#ifndef __MAHONY_AHRS_H
#define __MAHONY_AHRS_H

#include "dart_config.h"

/**
 * @brief 姿态数据结构
 * @details 包含所有姿态相关信息
 */
typedef struct {
    /* 四元数 (姿态核心表示) */
    float q0;                   /* w 分量 */
    float q1;                   /* x 分量 */
    float q2;                   /* y 分量 */
    float q3;                   /* z 分量 */

    /* 欧拉角 (从四元数转换, 单位: 度) */
    float roll;                 /* 横滚角 (绕X轴) */
    float pitch;                /* 俯仰角 (绕Y轴) */
    float yaw;                  /* 偏航角 (绕Z轴) */

    /* 角速度 (单位: °/s, 直接来自陀螺仪) */
    float gyro_x;               /* X轴角速度 */
    float gyro_y;               /* Y轴角速度 */
    float gyro_z;               /* Z轴角速度 */

    /* Mahony算法内部积分项 (陀螺仪零偏估计) */
    float ex_int;               /* X轴误差积分 */
    float ey_int;               /* Y轴误差积分 */
    float ez_int;               /* Z轴误差积分 */

    /* 更新计数 */
    uint32_t update_count;
} attitude_t;

/**
 * @brief 初始化姿态结构
 * @param att 姿态结构指针
 * @details 初始化四元数为单位四元数 [1,0,0,0]
 */
void Mahony_Init(attitude_t *att);

/**
 * @brief 更新Mahony姿态解算
 * @param att   姿态结构指针
 * @param gx    陀螺仪X轴 (°/s)
 * @param gy    陀螺仪Y轴 (°/s)
 * @param gz    陀螺仪Z轴 (°/s)
 * @param ax    加速度计X轴 (m/s²)
 * @param ay    加速度计Y轴 (m/s²)
 * @param az    加速度计Z轴 (m/s²)
 * @param dt    采样周期 (s)
 *
 * @details 算法流程:
 *  1. 加速度计归一化
 *  2. 计算重力方向误差 (叉积)
 *  3. PI控制器修正陀螺仪
 *  4. 四元数积分
 *  5. 四元数归一化
 *  6. 转换为欧拉角
 *
 * @note 高震动环境下Kp应适当减小，避免加速度计干扰
 */
void Mahony_Update(attitude_t *att,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt);

/**
 * @brief 快速获取欧拉角
 * @param att 姿态结构指针
 * @details 从四元数直接计算欧拉角，不执行更新
 */
void Mahony_GetEuler(attitude_t *att);

/**
 * @brief 设置Mahony增益
 * @param kp 比例增益
 * @param ki 积分增益
 */
void Mahony_SetGain(float kp, float ki);

#endif /* __MAHONY_AHRS_H */
