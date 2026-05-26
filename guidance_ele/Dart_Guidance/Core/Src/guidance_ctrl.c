/**
 * @file    guidance_ctrl.c
 * @brief   制导控制器实现 - 系统集成
 * @details 集成所有模块，定义FreeRTOS任务
 *
 * 任务架构:
 *   Task_IMU          - 优先级6, 1kHz   - IMU读取+姿态解算
 *   Task_Control      - 优先级5, 500Hz   - 双环PID+舵机输出
 *   Task_StateMachine - 优先级3, 100Hz   - 状态机管理
 *   Task_Vision       - 优先级2, 100Hz   - 视觉数据处理
 *   Task_Monitor      - 优先级1, 50Hz    - 调试监控
 *
 * 同步机制:
 *   IMU任务完成后发送二值信号量，Control任务等待该信号量
 *   共享数据通过互斥信号量保护
 *
 * @version 2.0
 * @date    2026-05-25
 */

#include "guidance_ctrl.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* ======================== FreeRTOS对象 ======================== */
static SemaphoreHandle_t xImuReadySem;      /* IMU数据就绪信号量 */
static SemaphoreHandle_t xDataMutex;        /* 共享数据互斥锁 */

/* ======================== 全局数据 ======================== */
static guidance_data_t *g_data;             /* 全局数据指针 */

/* ======================== 辅助函数 ======================== */

/**
 * @brief 获取当前时间戳 (微秒)
 * @details 使用DWT周期计数器，精度1/CPU主频
 */
static uint32_t get_microseconds(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000);
}

/* ======================== 任务实现 ======================== */

/**
 * @brief IMU数据采集任务 (SPI DMA模式)
 * @details 最高优先级任务，1kHz执行
 *
 * 执行流程 (DMA非阻塞):
 *   1. 启动BMI088 DMA读取 (非阻塞，立即返回)
 *   2. 等待DMA完成信号量 (阻塞，不消耗CPU)
 *   3. Mahony姿态解算 (四元数+欧拉角)
 *   4. 发送信号量通知控制任务
 *
 * 时间线:
 *   t=0ms:    BMI088_StartRead() → 启动加速度计DMA
 *   t=0.03ms: 加速度计DMA完成 → 自动启动陀螺仪DMA
 *   t=0.06ms: 陀螺仪DMA完成 → 释放data_ready_sem
 *   t=0.06ms: 本任务被唤醒 → Mahony解算 → 通知控制任务
 *   t=0.08ms: Mahony解算完成
 *   t=1.00ms: 下一个周期
 *
 * 优势: DMA传输期间CPU可以执行其他任务 (控制环等)
 */
void Task_IMU(void *arg)
{
    guidance_data_t *data = (guidance_data_t *)arg;

    /* 启动第一次DMA读取 (后续在循环末尾启动) */
    BMI088_StartRead(&data->imu);

    for (;;) {
        /* --- Step 1: 等待DMA读取完成 (阻塞，不消耗CPU) --- */
        /* BMI088_StartRead在上一次循环末尾已启动
         * 此处等待DMA中断释放信号量 */
        BMI088_WaitDataReady(&data->imu, pdMS_TO_TICKS(2));

        /* --- Step 2: Mahony姿态解算 --- */
        /* 数据已在DMA中断中处理完成 (校准+滤波) */
        Mahony_Update(&data->attitude,
                      data->imu.data.gyro_x,   /* °/s */
                      data->imu.data.gyro_y,
                      data->imu.data.gyro_z,
                      data->imu.data.accel_x,  /* m/s² */
                      data->imu.data.accel_y,
                      data->imu.data.accel_z,
                      MAHONY_SAMPLE_DT);

        /* --- Step 3: 健康报告 + 发射检测 --- */
        /* 报告IMU数据就绪 (健康监控) */
        SM_ReportIMUData(&data->state_machine);

        /* 更新发射检测器 (1kHz, 内部做加速度阈值+持续时间判断) */
        float accel_mag = sqrtf(data->imu.data.accel_x * data->imu.data.accel_x +
                                data->imu.data.accel_y * data->imu.data.accel_y +
                                data->imu.data.accel_z * data->imu.data.accel_z);
        SM_UpdateLaunchDetector(&data->state_machine, accel_mag / 9.80665f);

        /* --- Step 4: 通知控制任务 --- */
        xSemaphoreGive(xImuReadySem);

        /* --- Step 5: 启动下一次DMA读取 (提前启动，与控制任务并行) --- */
        /* DMA传输(~60us)和控制任务(~10us)并行执行
         * 下一次循环等待信号量时，DMA已经在传输中 */
        BMI088_StartRead(&data->imu);
    }
}

/**
 * @brief 控制任务
 * @details 等待IMU数据就绪后执行双环PID控制
 *
 * 执行流程:
 *   1. 等待IMU信号量
 *   2. 获取互斥锁读取共享数据
 *   3. 计算目标角度 (视觉修正 + 安装偏置)
 *   4. Pitch轴双环PID
 *   5. Yaw轴双环PID
 *   6. 输出舵机控制
 *   7. 释放互斥锁
 *
 * 耗时分析:
 *   双环PID计算: ~5us
 *   舵机输出: ~2us
 *   总计: ~10us (含互斥锁开销)
 */
void Task_Control(void *arg)
{
    guidance_data_t *data = (guidance_data_t *)arg;
    uint32_t start_tick;
    float pitch_cmd = 0.0f;
    float yaw_cmd = 0.0f;

    for (;;) {
        /* 等待IMU数据就绪 (阻塞，不消耗CPU) */
        if (xSemaphoreTake(xImuReadySem, portMAX_DELAY) == pdTRUE) {

            start_tick = get_microseconds();

            /* 获取互斥锁 */
            if (xSemaphoreTake(xDataMutex, pdMS_TO_TICKS(2)) == pdTRUE) {

                /* PID使能时执行控制 (GUIDING状态) */
                if (SM_IsPIDEnabled(&data->state_machine)) {

                    /* --- 计算目标角度 --- */
                    float target_pitch = data->target_pitch + data->vision.pitch_cmd_deg;
                    float target_yaw   = data->target_yaw   + data->vision.yaw_cmd_deg;

                    /* 目标限幅 */
                    if (target_pitch > SERVO_PITCH_MAX_DEG) target_pitch = SERVO_PITCH_MAX_DEG;
                    if (target_pitch < SERVO_PITCH_MIN_DEG) target_pitch = SERVO_PITCH_MIN_DEG;
                    if (target_yaw > SERVO_YAW_MAX_DEG)     target_yaw = SERVO_YAW_MAX_DEG;
                    if (target_yaw < SERVO_YAW_MIN_DEG)     target_yaw = SERVO_YAW_MIN_DEG;

                    /* --- Pitch轴双环PID --- */
                    pitch_cmd = CascadePID_Calc(&data->pid_pitch,
                                                target_pitch,
                                                data->attitude.pitch,
                                                data->attitude.gyro_y);

                    /* --- Yaw轴双环PID --- */
                    yaw_cmd = CascadePID_Calc(&data->pid_yaw,
                                              target_yaw,
                                              data->attitude.yaw,
                                              data->attitude.gyro_z);

                    /* --- 安装偏置补偿 --- */
                    pitch_cmd += DART_PITCH_OFFSET_DEG;
                    yaw_cmd   += DART_YAW_OFFSET_DEG;

                    /* --- 输出限幅 --- */
                    if (pitch_cmd > MAX_SERVO_DEG) pitch_cmd = MAX_SERVO_DEG;
                    if (pitch_cmd < -MAX_SERVO_DEG) pitch_cmd = -MAX_SERVO_DEG;
                    if (yaw_cmd > MAX_SERVO_DEG)   yaw_cmd = MAX_SERVO_DEG;
                    if (yaw_cmd < -MAX_SERVO_DEG)  yaw_cmd = -MAX_SERVO_DEG;

                    /* --- 设置舵机 --- */
                    Servo_SetAngle(&data->servo, SERVO_CH_PITCH, pitch_cmd);
                    Servo_SetAngle(&data->servo, SERVO_CH_YAW, yaw_cmd);

                    /* --- 保存调试数据 --- */
                    data->debug_pitch_target   = target_pitch;
                    data->debug_pitch_feedback = data->attitude.pitch;
                    data->debug_pitch_output   = pitch_cmd;
                    data->debug_yaw_target     = target_yaw;
                    data->debug_yaw_feedback   = data->attitude.yaw;
                    data->debug_yaw_output     = yaw_cmd;

                } else if (!SM_IsServoEnabled(&data->state_machine)) {
                    /* 舵机禁用状态 (FINISHED/ERROR): 锁定当前位置 */
                    CascadePID_Reset(&data->pid_pitch);
                    CascadePID_Reset(&data->pid_yaw);
                } else {
                    /* PID禁用但舵机可用 (STANDBY/ARMED/RAIL_EXIT/ATT_STABLE): 回中 */
                    Servo_CenterAll(&data->servo);
                    CascadePID_Reset(&data->pid_pitch);
                    CascadePID_Reset(&data->pid_yaw);
                }

                xSemaphoreGive(xDataMutex);
            }

            /* 计算控制环耗时 */
            data->loop_time_us = get_microseconds() - start_tick;
        }
    }
}

/**
 * @brief 状态机任务
 * @details 100Hz执行，管理状态转移
 */
void Task_StateMachine(void *arg)
{
    guidance_data_t *data = (guidance_data_t *)arg;
    TickType_t xLastWakeTime;
    const TickType_t xPeriod = pdMS_TO_TICKS(STATE_TASK_PERIOD_MS);

    xLastWakeTime = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        /* 视觉超时检查 + 健康报告 */
        Vision_TimeoutCheck(&data->vision);
        SM_ReportVisionStatus(&data->state_machine, Vision_IsValid(&data->vision));

        /* 更新状态机 (100Hz) */
        SM_Update(&data->state_machine);
    }
}

/**
 * @brief 视觉数据处理任务
 * @details 100Hz执行，处理UART接收到的视觉偏差
 */
void Task_Vision(void *arg)
{
    guidance_data_t *data = (guidance_data_t *)arg;
    TickType_t xLastWakeTime;
    const TickType_t xPeriod = pdMS_TO_TICKS(STATE_TASK_PERIOD_MS);  /* 10ms = 100Hz */

    xLastWakeTime = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        /* 视觉数据处理在UART回调中已执行
         * 此任务主要用于超时检查和数据有效性验证 */
        Vision_TimeoutCheck(&data->vision);
    }
}

/**
 * @brief 调试监控任务
 * @details 50Hz执行，输出系统状态到调试串口
 *
 * 输出格式 (CSV):
 *   timestamp, state, pitch, yaw, pitch_cmd, yaw_cmd, gyro_y, gyro_z, loop_us
 */
void Task_Monitor(void *arg)
{
    guidance_data_t *data = (guidance_data_t *)arg;
    TickType_t xLastWakeTime;
    const TickType_t xPeriod = pdMS_TO_TICKS(DEBUG_OUTPUT_PERIOD_MS);
    char buf[128];
    int len;

    xLastWakeTime = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        if (!DEBUG_ENABLE) continue;

        /* 格式化调试输出 */
        len = snprintf(buf, sizeof(buf),
                       "%lu,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%lu\r\n",
                       HAL_GetTick(),
                       SM_GetStateName(data->state_machine.current_state),
                       data->attitude.pitch,
                       data->attitude.yaw,
                       data->debug_pitch_output,
                       data->debug_yaw_output,
                       data->attitude.gyro_y,
                       data->attitude.gyro_z,
                       data->loop_time_us);

        /* 发送到调试串口 */
        HAL_UART_Transmit(&DEBUG_UART, (uint8_t *)buf, len, 10);
    }
}

/* ======================== 系统初始化 ======================== */

/**
 * @brief 初始化制导系统
 * @details 初始化顺序:
 *   1. 创建FreeRTOS对象 (信号量、互斥锁)
 *   2. 初始化BMI088
 *   3. 初始化Mahony AHRS
 *   4. 初始化PID控制器
 *   5. 初始化舵机
 *   6. 初始化视觉接收器
 *   7. 初始化状态机
 *   8. 校准IMU
 *   9. 创建FreeRTOS任务
 */
void Guidance_Init(guidance_data_t *data)
{
    g_data = data;
    memset(data, 0, sizeof(guidance_data_t));

    /* --- 创建FreeRTOS同步对象 --- */
    xImuReadySem = xSemaphoreCreateBinary();
    xDataMutex = xSemaphoreCreateMutex();

    configASSERT(xImuReadySem != NULL);
    configASSERT(xDataMutex != NULL);

    /* --- 使能DWT周期计数器 (用于BMI088微秒时间戳) --- */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* --- 初始化BMI088 (SPI DMA模式) --- */
    BMI088_Init(&data->imu, &hspi1);

    /* --- 初始化Mahony AHRS --- */
    Mahony_Init(&data->attitude);
    Mahony_SetGain(MAHONY_KP, MAHONY_KI);

    /* --- 初始化PID控制器 --- */
    /* 控制周期dt = 1/500 = 0.002s */
    float ctrl_dt = 1.0f / CONTROL_TASK_FREQ_HZ;

    /* Pitch轴: 外环(姿态) + 内环(角速度) */
    CascadePID_Init(&data->pid_pitch,
                    PITCH_ATT_KP, PITCH_ATT_KI, PITCH_ATT_KD,
                    PITCH_RATE_KP, PITCH_RATE_KI, PITCH_RATE_KD,
                    PITCH_ATT_MAX_OUTPUT, PITCH_RATE_MAX_OUTPUT,
                    ctrl_dt, PID_OUTER_D_ALPHA, PID_INNER_D_ALPHA);

    /* Yaw轴: 外环(姿态) + 内环(角速度) */
    CascadePID_Init(&data->pid_yaw,
                    YAW_ATT_KP, YAW_ATT_KI, YAW_ATT_KD,
                    YAW_RATE_KP, YAW_RATE_KI, YAW_RATE_KD,
                    YAW_ATT_MAX_OUTPUT, YAW_RATE_MAX_OUTPUT,
                    ctrl_dt, PID_OUTER_D_ALPHA, PID_INNER_D_ALPHA);

    /* Yaw轴启用角度wrap (处理360°→0°不连续) */
    CascadePID_SetYawWrap(&data->pid_yaw, 1);

    /* --- 初始化舵机 --- */
    Servo_Init(&data->servo, &htim3);

    /* --- 初始化视觉接收器 --- */
    Vision_Init(&data->vision, &huart4);

    /* --- 初始化状态机 --- */
    SM_Init(&data->state_machine);

    /* --- IMU校准 (必须静止!) --- */
    BMI088_Calibrate(&data->imu);

    /* --- 标记系统就绪 --- */
    data->system_ready = 1;
    /* SM_Init已将状态机初始化到STATE_STANDBY，无需额外事件 */

    /* --- 创建FreeRTOS任务 --- */
    xTaskCreate(Task_IMU,           "IMU",    TASK_STACK_IMU,      data, TASK_PRIO_IMU,      NULL);
    xTaskCreate(Task_Control,       "CTRL",   TASK_STACK_CONTROL,  data, TASK_PRIO_CONTROL,  NULL);
    xTaskCreate(Task_StateMachine,  "SM",     TASK_STACK_STATE,    data, TASK_PRIO_STATE,    NULL);
    xTaskCreate(Task_Vision,        "VIS",    TASK_STACK_VISION,   data, TASK_PRIO_VISION,   NULL);
    xTaskCreate(Task_Monitor,       "MON",    TASK_STACK_MONITOR,  data, TASK_PRIO_MONITOR,  NULL);
}
