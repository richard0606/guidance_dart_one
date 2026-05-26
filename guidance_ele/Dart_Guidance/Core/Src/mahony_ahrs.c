/**
 * @file    mahony_ahrs.c
 * @brief   Mahony AHRS姿态解算实现
 * @details Mahony互补滤波器 - 适合嵌入式高震动环境
 *
 * 算法原理:
 *   使用加速度计测量的重力方向修正陀螺仪漂移
 *   通过PI控制器融合两路信息
 *   四元数积分更新姿态
 *
 * 与Kalman滤波器对比:
 *   - 计算量小 (适合1kHz更新率)
 *   - 无需矩阵运算
 *   - 调参简单 (只有Kp, Ki)
 *   - 在高震动环境表现良好
 *
 * @version 2.0
 * @date    2026-05-25
 */

#include "mahony_ahrs.h"
#include <math.h>

/* ======================== 内部变量 ======================== */
static float two_kp = 2.0f * MAHONY_KP;    /* 2*Kp (算法内部使用2*Kp) */
static float two_ki = 2.0f * MAHONY_KI;    /* 2*Ki */

/* ======================== 内部辅助函数 ======================== */

/**
 * @brief 快速平方根倒数 (Quake III 算法变体)
 * @details 比标准1/sqrtf(x)快2-3倍，精度足够姿态解算使用
 *          误差 < 0.17%
 */
static float inv_sqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

/**
 * @brief 角度归一化到 [-180, 180] 范围
 */
static float normalize_angle(float angle)
{
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

/* ======================== 公开接口实现 ======================== */

/**
 * @brief 初始化姿态结构
 */
void Mahony_Init(attitude_t *att)
{
    /* 初始化为单位四元数 - 代表无旋转状态 */
    att->q0 = 1.0f;
    att->q1 = 0.0f;
    att->q2 = 0.0f;
    att->q3 = 0.0f;

    /* 欧拉角清零 */
    att->roll  = 0.0f;
    att->pitch = 0.0f;
    att->yaw   = 0.0f;

    /* 角速度清零 */
    att->gyro_x = 0.0f;
    att->gyro_y = 0.0f;
    att->gyro_z = 0.0f;

    /* 积分项清零 */
    att->ex_int = 0.0f;
    att->ey_int = 0.0f;
    att->ez_int = 0.0f;

    att->update_count = 0;
}

/**
 * @brief Mahony AHRS核心更新函数
 *
 * @details 完整算法流程:
 *
 *  Step 1: 加速度计归一化
 *    获取重力方向单位向量 [ax, ay, az]
 *
 *  Step 2: 估计重力方向 (从当前四元数)
 *    vx = 2*(q1*q3 - q0*q2)
 *    vy = 2*(q0*q1 + q2*q3)
 *    vz = q0² - q1² - q2² + q3²
 *
 *  Step 3: 计算误差 (叉积)
 *    ex = ay*vz - az*vy
 *    ey = az*vx - ax*vz
 *    ez = ax*vy - ay*vx
 *
 *  Step 4: PI控制器
 *    gx += Kp*ex + Ki*∫ex
 *    gy += Kp*ey + Ki*∫ey
 *    gz += Kp*ez + Ki*∫ez
 *
 *  Step 5: 四元数积分 (一阶龙格-库塔)
 *    q0 += 0.5*(-q1*gx - q2*gy - q3*gz)*dt
 *    q1 += 0.5*( q0*gx + q2*gz - q3*gy)*dt
 *    q2 += 0.5*( q0*gy - q1*gz + q3*gx)*dt
 *    q3 += 0.5*( q0*gz + q1*gy - q2*gx)*dt
 *
 *  Step 6: 四元数归一化
 *
 *  Step 7: 转换为欧拉角
 */
void Mahony_Update(attitude_t *att,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt)
{
    float recip_norm;           /* 归一化系数 */
    float vx, vy, vz;          /* 估计的重力方向 */
    float ex, ey, ez;          /* 误差向量 */
    float qa, qb, qc;          /* 四元数临时变量 */

    /* 保存原始角速度（用于外环PID） */
    att->gyro_x = gx;
    att->gyro_y = gy;
    att->gyro_z = gz;

    /* === Step 1: 加速度计有效性检查和归一化 === */
    /* 只有当加速度计测量到的合力接近1g时才使用
     * 在高加速度机动时（发射瞬间），加速度计不可靠，跳过修正 */
    float accel_magnitude = sqrtf(ax * ax + ay * ay + az * az);

    /* 合力在0.75g~1.25g范围内才使用加速度计修正 */
    if (accel_magnitude > 7.36f && accel_magnitude < 12.27f) {
        /* 归一化加速度计数据 */
        recip_norm = inv_sqrt(ax * ax + ay * ay + az * az);
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        /* === Step 2: 从四元数估计重力方向 === */
        /* 这是当前姿态下，重力在机体坐标系中的投影 */
        vx = 2.0f * (att->q1 * att->q3 - att->q0 * att->q2);
        vy = 2.0f * (att->q0 * att->q1 + att->q2 * att->q3);
        vz = att->q0 * att->q0 - att->q1 * att->q1
           - att->q2 * att->q2 + att->q3 * att->q3;

        /* === Step 3: 叉积计算误差 === */
        /* 误差 = 测量重力 × 估计重力
         * 这个误差代表陀螺仪漂移的方向和大小 */
        ex = (ay * vz - az * vy);
        ey = (az * vx - ax * vz);
        ez = (ax * vy - ay * vx);

        /* === Step 4: PI控制器 === */
        /* 积分项 - 用于消除陀螺仪长期漂移 */
        if (two_ki > 0.0f) {
            att->ex_int += two_ki * ex * dt;
            att->ey_int += two_ki * ey * dt;
            att->ez_int += two_ki * ez * dt;

            /* 积分限幅，防止积分饱和 */
            if (att->ex_int > 0.5f) att->ex_int = 0.5f;
            if (att->ex_int < -0.5f) att->ex_int = -0.5f;
            if (att->ey_int > 0.5f) att->ey_int = 0.5f;
            if (att->ey_int < -0.5f) att->ey_int = -0.5f;
            if (att->ez_int > 0.5f) att->ez_int = 0.5f;
            if (att->ez_int < -0.5f) att->ez_int = -0.5f;
        } else {
            att->ex_int = 0.0f;
            att->ey_int = 0.0f;
            att->ez_int = 0.0f;
        }

        /* 修正陀螺仪数据: 比例项 + 积分项 */
        gx += two_kp * ex + att->ex_int;
        gy += two_kp * ey + att->ey_int;
        gz += two_kp * ez + att->ez_int;
    }
    /* 如果加速度计不可用，仅使用陀螺仪积分（纯惯性） */

    /* === Step 5: 四元数积分 (一阶龙格-库塔法) === */
    /* 将角速度从°/s转换为rad/s */
    gx *= 0.0174533f;   /* * pi/180 */
    gy *= 0.0174533f;
    gz *= 0.0174533f;

    /* 四元数微分方程:
     * dq/dt = 0.5 * q ⊗ ω
     * 其中ω是角速度四元数 [0, gx, gy, gz] */
    qa = att->q0;
    qb = att->q1;
    qc = att->q2;

    att->q0 += 0.5f * (-qb * gx - qc * gy - att->q3 * gz) * dt;
    att->q1 += 0.5f * ( qa * gx + qc * gz - att->q3 * gy) * dt;
    att->q2 += 0.5f * ( qa * gy - qb * gz + att->q3 * gx) * dt;
    att->q3 += 0.5f * ( qa * gz + qb * gy - qc * gx) * dt;

    /* === Step 6: 四元数归一化 === */
    /* 累积的数值误差会导致四元数长度偏离1，必须定期归一化 */
    recip_norm = inv_sqrt(att->q0 * att->q0 + att->q1 * att->q1 +
                          att->q2 * att->q2 + att->q3 * att->q3);
    att->q0 *= recip_norm;
    att->q1 *= recip_norm;
    att->q2 *= recip_norm;
    att->q3 *= recip_norm;

    /* === Step 7: 四元数转欧拉角 === */
    Mahony_GetEuler(att);

    att->update_count++;
}

/**
 * @brief 四元数转欧拉角
 * @details 使用标准ZYX旋转顺序 (yaw-pitch-roll)
 *
 * 转换公式:
 *   roll  = atan2(2(q0q1 + q2q3), 1 - 2(q1² + q2²))
 *   pitch = asin(2(q0q2 - q3q1))
 *   yaw   = atan2(2(q0q3 + q1q2), 1 - 2(q2² + q3²))
 */
void Mahony_GetEuler(attitude_t *att)
{
    /* Roll (横滚角) - 绕X轴 */
    att->roll = atan2f(2.0f * (att->q0 * att->q1 + att->q2 * att->q3),
                       1.0f - 2.0f * (att->q1 * att->q1 + att->q2 * att->q2));

    /* Pitch (俯仰角) - 绕Y轴 */
    /* 使用asin，需限制输入范围防止数值溢出 */
    float sinp = 2.0f * (att->q0 * att->q2 - att->q3 * att->q1);
    if (sinp > 1.0f) sinp = 1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    att->pitch = asinf(sinp);

    /* Yaw (偏航角) - 绕Z轴 */
    att->yaw = atan2f(2.0f * (att->q0 * att->q3 + att->q1 * att->q2),
                      1.0f - 2.0f * (att->q2 * att->q2 + att->q3 * att->q3));

    /* 转换为度 */
    att->roll  *= 57.29578f;    /* * 180/pi */
    att->pitch *= 57.29578f;
    att->yaw   *= 57.29578f;

    /* Yaw归一化到 [0, 360) */
    if (att->yaw < 0.0f) {
        att->yaw += 360.0f;
    }
}

/**
 * @brief 设置Mahony增益
 * @details 允许运行时调整增益，便于在线调参
 */
void Mahony_SetGain(float kp, float ki)
{
    two_kp = 2.0f * kp;
    two_ki = 2.0f * ki;
}
