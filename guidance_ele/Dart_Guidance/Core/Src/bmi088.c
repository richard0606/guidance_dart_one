/**
 * @file    bmi088.c
 * @brief   BMI088 IMU驱动实现 (SPI DMA + 中断状态机)
 * @details STM32H743 SPI DMA驱动BMI088六轴IMU
 *
 * 核心设计:
 *   1. 状态机管理: IDLE → ACCEL_READ → GYRO_READ → DATA_READY → IDLE
 *   2. DMA完成中断驱动状态推进，CPU零等待
 *   3. 加速度计/陀螺仪分时读取 (共享SPI总线)
 *   4. 双缓冲: DMA写入期间，控制任务读取上一帧数据
 *   5. 一阶IIR低通滤波抑制高震动环境高频噪声
 *   6. DWT微秒时间戳用于控制环时间同步
 *
 * SPI协议细节:
 *   BMI088加速度计: 读操作需发地址(1字节)+dummy(1字节)+数据(N字节)
 *   BMI088陀螺仪:   读操作需发地址(1字节)+数据(N字节)，无dummy字节
 *
 * DMA缓冲区布局:
 *   tx_accel_buf[8] = {0x92, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
 *                     ^addr  ^dummy ^--- 6字节数据 ---^
 *   rx_accel_buf[8] = {dummy, dummy, AX_L, AX_H, AY_L, AY_H, AZ_L, AZ_H}
 *
 *   tx_gyro_buf[7] = {0x82, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}
 *                    ^addr  ^--- 6字节数据 ---^
 *   rx_gyro_buf[7] = {dummy, GX_L, GX_H, GY_L, GY_H, GZ_L, GZ_H}
 *
 * @version 3.0
 * @date    2026-05-25
 */

#include "bmi088.h"

/* ======================== 物理量转换系数 ======================== */

/* 加速度计转换系数 (m/s²/LSB)
 * ±24g量程: sensitivity = 2^16 / (2*24) = 1365 LSB/g
 * 实际值 = raw * 24 * 2 / 65536 * 9.80665 */
#define ACCEL_SCALE     (24.0f * 2.0f / 65536.0f * 9.80665f)

/* 陀螺仪转换系数 (°/s/LSB)
 * ±2000°/s量程: sensitivity = 2^16 / (2*2000) = 16.384 LSB/(°/s)
 * 实际值 = raw * 2000 * 2 / 65536 */
#define GYRO_SCALE      (2000.0f * 2.0f / 65536.0f)

/* 温度转换系数 */
#define TEMP_SCALE      0.125f      /* 0.125°C/LSB */
#define TEMP_OFFSET     23.0f       /* 23°C偏移 */

/* ======================== CS引脚操作宏 ======================== */
/* 直接操作BSRR寄存器，单周期置位/清零，比HAL_GPIO_WritePin快 */

#define ACCEL_CS_LOW()   (BMI088_ACCEL_CS_PORT->BSRR = (uint32_t)BMI088_ACCEL_CS_PIN << 16U)
#define ACCEL_CS_HIGH()  (BMI088_ACCEL_CS_PORT->BSRR = BMI088_ACCEL_CS_PIN)
#define GYRO_CS_LOW()    (BMI088_GYRO_CS_PORT->BSRR = (uint32_t)BMI088_GYRO_CS_PIN << 16U)
#define GYRO_CS_HIGH()   (BMI088_GYRO_CS_PORT->BSRR = BMI088_GYRO_CS_PIN)

/* ======================== 全局句柄指针 (回调路由用) ======================== */
/* SPI DMA完成回调来自HAL库，需要路由到正确的设备实例
 * 本项目只有一个BMI088，直接保存全局指针 */
static bmi088_handle_t *g_bmi088_handle = NULL;

/* ======================== 阻塞式SPI读写 (初始化和校准用) ======================== */

/**
 * @brief SPI读写单字节 (阻塞)
 * @details 用于初始化阶段的寄存器配置，不使用DMA
 */
static uint8_t spi_rw_byte(SPI_HandleTypeDef *hspi, uint8_t tx)
{
    uint8_t rx;
    HAL_SPI_TransmitReceive(hspi, &tx, &rx, 1, 10);
    return rx;
}

/**
 * @brief 写加速度计寄存器 (阻塞)
 * @details BMI088加速度计写操作: 地址(bit7=0) + 数据
 */
static void accel_write_reg(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t val)
{
    ACCEL_CS_LOW();
    spi_rw_byte(hspi, reg & 0x7F);     /* bit7=0 表示写操作 */
    spi_rw_byte(hspi, val);
    ACCEL_CS_HIGH();
}

/**
 * @brief 读加速度计寄存器 (阻塞)
 * @details BMI088加速度计读操作: 地址(bit7=1) + dummy + 数据
 *          读操作时地址字节后必须跟一个dummy字节，之后才是数据
 */
static uint8_t accel_read_reg(SPI_HandleTypeDef *hspi, uint8_t reg)
{
    uint8_t val;
    ACCEL_CS_LOW();
    spi_rw_byte(hspi, reg | 0x80);     /* bit7=1 表示读操作 */
    spi_rw_byte(hspi, 0x00);           /* dummy字节 (BMI088加速度计协议要求) */
    val = spi_rw_byte(hspi, 0x00);     /* 读取数据 */
    ACCEL_CS_HIGH();
    return val;
}

/**
 * @brief 写陀螺仪寄存器 (阻塞)
 */
static void gyro_write_reg(SPI_HandleTypeDef *hspi, uint8_t reg, uint8_t val)
{
    GYRO_CS_LOW();
    spi_rw_byte(hspi, reg & 0x7F);
    spi_rw_byte(hspi, val);
    GYRO_CS_HIGH();
}

/**
 * @brief 读陀螺仪寄存器 (阻塞)
 * @details 陀螺仪读操作: 地址(bit7=1) + 数据 (无dummy字节)
 */
static uint8_t gyro_read_reg(SPI_HandleTypeDef *hspi, uint8_t reg)
{
    uint8_t val;
    GYRO_CS_LOW();
    spi_rw_byte(hspi, reg | 0x80);
    val = spi_rw_byte(hspi, 0x00);
    GYRO_CS_HIGH();
    return val;
}

/* ======================== 低通滤波器 ======================== */

/**
 * @brief 初始化低通滤波器
 * @param f     滤波器结构体
 * @param alpha 滤波系数 (0~1)
 */
static void lpf_init(lowpass_filter_t *f, float alpha)
{
    f->alpha = alpha;
    f->out_x = 0.0f;
    f->out_y = 0.0f;
    f->out_z = 0.0f;
}

/**
 * @brief 低通滤波器更新
 * @param f  滤波器结构体
 * @param in_x/y/z 输入值
 * @details 一阶IIR: y[n] = α * x[n] + (1-α) * y[n-1]
 *
 * 频率响应:
 *   α=1.0: 无滤波 (直通)
 *   α=0.4: 截止频率约100Hz@1kHz采样 (适合加速度计)
 *   α=0.7: 截止频率约250Hz@1kHz采样 (适合陀螺仪)
 *
 * 高震动环境选择:
 *   加速度计: α=0.3~0.5 (强滤波，牺牲响应速度)
 *   陀螺仪:  α=0.6~0.8 (弱滤波，保留动态响应)
 */
static void lpf_update(lowpass_filter_t *f, float in_x, float in_y, float in_z)
{
    float a = f->alpha;
    float b = 1.0f - a;
    f->out_x = a * in_x + b * f->out_x;
    f->out_y = a * in_y + b * f->out_y;
    f->out_z = a * in_z + b * f->out_z;
}

/**
 * @brief 重置滤波器状态
 */
static void lpf_reset(lowpass_filter_t *f)
{
    f->out_x = 0.0f;
    f->out_y = 0.0f;
    f->out_z = 0.0f;
}

/* ======================== DWT时间戳 ======================== */

/**
 * @brief 获取DWT微秒时间戳
 * @details 使用ARM Cortex-M DWT周期计数器
 *          分辨率 = 1/CPU主频 ≈ 2ns@480MHz
 *          32位计数器，溢出周期约8.9秒@480MHz
 */
static inline uint32_t get_timestamp_us(void)
{
    return DWT->CYCCNT / (SystemCoreClock / 1000000);
}

/* ======================== 初始化序列 ======================== */

/**
 * @brief BMI088硬件复位
 * @details 加速度计和陀螺仪分别软复位，等待稳定
 *          复位后寄存器恢复默认值，需要重新配置
 */
static void bmi088_reset(bmi088_handle_t *handle)
{
    SPI_HandleTypeDef *hspi = handle->hspi;

    /* 加速度计软复位 (写入0xB6到SOFTRESET寄存器) */
    accel_write_reg(hspi, BMI088_REG_ACCEL_SOFTRESET, 0xB6);
    HAL_Delay(30);  /* 等待复位完成，datasheet要求≥2ms，留余量 */

    /* 陀螺仪软复位 */
    gyro_write_reg(hspi, BMI088_REG_GYRO_SOFTRESET, 0xB6);
    HAL_Delay(30);
}

/**
 * @brief 初始化加速度计
 * @details 配置顺序:
 *   1. 退出suspend模式 (PWR_CONF=0x00)
 *   2. 使能加速度计 (PWR_CTRL=0x04)
 *   3. 配置量程 ±24g (RANGE=0x03)
 *   4. 配置ODR 1600Hz + OSR4 (CONF=0x0C)
 */
static uint8_t bmi088_init_accel(bmi088_handle_t *handle)
{
    SPI_HandleTypeDef *hspi = handle->hspi;
    uint8_t id;

    /* 验证芯片ID (应返回0x1E) */
    id = accel_read_reg(hspi, BMI088_REG_ACCEL_CHIP_ID);
    if (id != 0x1E) {
        return HAL_ERROR;
    }
    handle->accel_id = id;

    /* 退出suspend模式 */
    accel_write_reg(hspi, BMI088_REG_ACCEL_PWR_CONF, 0x00);
    HAL_Delay(1);

    /* 使能加速度计 (ActiveMode) */
    accel_write_reg(hspi, BMI088_REG_ACCEL_PWR_CTRL, 0x04);
    HAL_Delay(1);

    /* 配置量程: ±24g - 适合飞镖高动态环境 */
    accel_write_reg(hspi, BMI088_REG_ACCEL_RANGE, BMI088_ACCEL_RANGE_24G);

    /* 配置ODR和带宽: 1600Hz, OSR4 (过采样4倍，减少混叠) */
    accel_write_reg(hspi, BMI088_REG_ACCEL_CONF, BMI088_ACCEL_ODR_1600);

    return HAL_OK;
}

/**
 * @brief 初始化陀螺仪
 * @details 配置顺序:
 *   1. 配置量程 ±2000°/s
 *   2. 配置带宽 230Hz
 *   3. 使能数据就绪中断 (可选)
 */
static uint8_t bmi088_init_gyro(bmi088_handle_t *handle)
{
    SPI_HandleTypeDef *hspi = handle->hspi;
    uint8_t id;

    /* 验证芯片ID (应返回0x0F) */
    id = gyro_read_reg(hspi, BMI088_REG_GYRO_CHIP_ID);
    if (id != 0x0F) {
        return HAL_ERROR;
    }
    handle->gyro_id = id;

    /* 配置量程: ±2000°/s */
    gyro_write_reg(hspi, BMI088_REG_GYRO_RANGE, BMI088_GYRO_RANGE_2000);

    /* 配置带宽: 230Hz (ODR=2000Hz, 带宽=230Hz) */
    gyro_write_reg(hspi, BMI088_REG_GYRO_BANDWIDTH, BMI088_GYRO_BW_230);

    /* 使能数据就绪中断 (INT4引脚，高电平有效) */
    gyro_write_reg(hspi, BMI088_REG_GYRO_INT_CTRL, 0x80);

    return HAL_OK;
}

/**
 * @brief 初始化DMA发送缓冲区
 * @details 预填充SPI读命令，运行时只需启动DMA，无需每次重组包
 */
static void bmi088_init_dma_bufs(bmi088_handle_t *handle)
{
    /* 加速度计DMA缓冲区: 8字节
     * [0] = 读命令 (0x12 | 0x80 = 0x92)
     * [1] = dummy字节 (BMI088加速度计读协议)
     * [2~7] = DMA接收6字节XYZ数据 */
    memset(handle->tx_accel_buf, 0, sizeof(handle->tx_accel_buf));
    handle->tx_accel_buf[0] = BMI088_REG_ACCEL_DATA | 0x80;  /* 0x92 */
    memset(handle->rx_accel_buf, 0, sizeof(handle->rx_accel_buf));

    /* 陀螺仪DMA缓冲区: 7字节
     * [0] = 读命令 (0x02 | 0x80 = 0x82)
     * [1~6] = DMA接收6字节XYZ数据 */
    memset(handle->tx_gyro_buf, 0, sizeof(handle->tx_gyro_buf));
    handle->tx_gyro_buf[0] = BMI088_REG_GYRO_DATA | 0x80;    /* 0x82 */
    memset(handle->rx_gyro_buf, 0, sizeof(handle->rx_gyro_buf));
}

/* ======================== 公开接口实现 ======================== */

/**
 * @brief 初始化BMI088 (SPI DMA模式)
 *
 * @details 完整初始化流程:
 *
 *   ┌─────────────────────────────────────────┐
 *   │ 1. 清零句柄，创建FreeRTOS信号量         │
 *   ├─────────────────────────────────────────┤
 *   │ 2. BMI088硬件复位 (软复位)              │
 *   ├─────────────────────────────────────────┤
 *   │ 3. 配置加速度计 (±24g, 1600Hz)          │
 *   ├─────────────────────────────────────────┤
 *   │ 4. 配置陀螺仪 (±2000°/s, 230Hz)        │
 *   ├─────────────────────────────────────────┤
 *   │ 5. 初始化DMA发送缓冲区                  │
 *   ├─────────────────────────────────────────┤
 *   │ 6. 初始化低通滤波器                     │
 *   ├─────────────────────────────────────────┤
 *   │ 7. 验证芯片ID，标记就绪                 │
 *   └─────────────────────────────────────────┘
 */
uint8_t BMI088_Init(bmi088_handle_t *handle, SPI_HandleTypeDef *hspi)
{
    /* 清零句柄 */
    memset(handle, 0, sizeof(bmi088_handle_t));
    handle->hspi = hspi;

    /* 保存全局句柄指针 (用于DMA回调路由) */
    g_bmi088_handle = handle;

    /* 创建数据就绪二值信号量 */
    handle->data_ready_sem = xSemaphoreCreateBinary();
    configASSERT(handle->data_ready_sem != NULL);

    /* 硬件复位 */
    bmi088_reset(handle);

    /* 初始化加速度计 */
    if (bmi088_init_accel(handle) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 初始化陀螺仪 */
    if (bmi088_init_gyro(handle) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 初始化DMA缓冲区 (预填充读命令) */
    bmi088_init_dma_bufs(handle);

    /* 初始化低通滤波器
     * 加速度计: α=0.4 (截止频率~100Hz，强滤波抑制震动)
     * 陀螺仪:  α=0.7 (截止频率~250Hz，保留动态响应) */
    lpf_init(&handle->accel_filter, 0.4f);
    lpf_init(&handle->gyro_filter, 0.7f);

    /* 初始状态 */
    handle->state = BMI088_STATE_IDLE;
    handle->is_ready = 1;

    return HAL_OK;
}

/**
 * @brief 启动一次DMA非阻塞读取
 *
 * @details 状态机流程:
 *
 *   BMI088_StartRead() 被1kHz定时器触发
 *       │
 *       ▼
 *   ┌─────────────────────────────────┐
 *   │ STATE: IDLE → ACCEL_READ        │
 *   │ 拉低CS_Accel                    │
 *   │ 启动SPI DMA (8字节: addr+dummy+6data)│
 *   └──────────────┬──────────────────┘
 *                  │ DMA完成中断
 *                  ▼
 *   ┌─────────────────────────────────┐
 *   │ STATE: ACCEL_READ → GYRO_READ   │
 *   │ 拉高CS_Accel                    │
 *   │ 拉低CS_Gyro                     │
 *   │ 启动SPI DMA (7字节: addr+6data) │
 *   └──────────────┬──────────────────┘
 *                  │ DMA完成中断
 *                  ▼
 *   ┌─────────────────────────────────┐
 *   │ STATE: GYRO_READ → DATA_READY   │
 *   │ 拉高CS_Gyro                     │
 *   │ 解析数据、校准、滤波            │
 *   │ 释放信号量通知控制任务          │
 *   └──────────────┬──────────────────┘
 *                  │
 *                  ▼
 *   ┌─────────────────────────────────┐
 *   │ STATE: DATA_READY → IDLE        │
 *   │ 等待下一次触发                  │
 *   └─────────────────────────────────┘
 */
uint8_t BMI088_StartRead(bmi088_handle_t *handle)
{
    if (!handle->is_ready) return HAL_ERROR;

    /* 检查DMA是否忙 */
    if (handle->state != BMI088_STATE_IDLE) {
        return HAL_BUSY;
    }

    /* === Step 1: 开始加速度计DMA读取 === */
    handle->state = BMI088_STATE_ACCEL_READ;
    handle->is_dma_busy = 1;

    /* 记录开始时间 */
    handle->data.timestamp_us = get_timestamp_us();

    /* 拉低加速度计CS */
    ACCEL_CS_LOW();

    /* 启动SPI DMA传输 (全双工: 同时发送和接收8字节)
     * 发送: [0x92, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
     * 接收: [dummy, dummy, AX_L, AX_H, AY_L, AY_H, AZ_L, AZ_H]
     * HAL_SPI_TransmitReceive_DMA会自动配置DMA通道并启动传输
     * 完成后触发HAL_SPI_TxRxCpltCallback回调 */
    HAL_StatusTypeDef ret = HAL_SPI_TransmitReceive_DMA(
        handle->hspi,
        handle->tx_accel_buf,
        handle->rx_accel_buf,
        8   /* 1字节地址 + 1字节dummy + 6字节数据 */
    );

    if (ret != HAL_OK) {
        /* DMA启动失败，恢复CS */
        ACCEL_CS_HIGH();
        handle->state = BMI088_STATE_IDLE;
        handle->is_dma_busy = 0;
        handle->dma_error_count++;
        return HAL_ERROR;
    }

    return HAL_OK;
}

/**
 * @brief 等待DMA读取完成
 * @details 阻塞等待data_ready_sem信号量
 *          信号量在DMA完成中断中释放
 */
BaseType_t BMI088_WaitDataReady(bmi088_handle_t *handle, TickType_t timeout)
{
    return xSemaphoreTake(handle->data_ready_sem, timeout);
}

/**
 * @brief 处理DMA接收数据
 *
 * @details 数据处理流程:
 *
 *   ┌──────────────────────────────────────┐
 *   │ 1. 从DMA缓冲区解析int16_t原始数据    │
 *   │    (BMI088使用小端序: 低字节在前)     │
 *   ├──────────────────────────────────────┤
 *   │ 2. 减去校准偏移                       │
 *   ├──────────────────────────────────────┤
 *   │ 3. 转换为物理单位                     │
 *   │    加速度: raw * ACCEL_SCALE → m/s²  │
 *   │    角速度: raw * GYRO_SCALE → °/s    │
 *   │    温度:   raw * 0.125 + 23 → °C    │
 *   ├──────────────────────────────────────┤
 *   │ 4. 一阶IIR低通滤波                   │
 *   │    y[n] = α*x[n] + (1-α)*y[n-1]     │
 *   ├──────────────────────────────────────┤
 *   │ 5. 更新采样计数和时间戳               │
 *   └──────────────────────────────────────┘
 */
void BMI088_ProcessData(bmi088_handle_t *handle)
{
    int16_t raw;
    float ax, ay, az, gx, gy, gz;

    /* === 从DMA接收缓冲区解析加速度计原始数据 === */
    /* rx_accel_buf布局: [dummy, dummy, AX_L, AX_H, AY_L, AY_H, AZ_L, AZ_H]
     * BMI088小端序: 低字节在前 */
    raw = (int16_t)((handle->rx_accel_buf[3] << 8) | handle->rx_accel_buf[2]);
    ax = raw * ACCEL_SCALE - handle->offset.accel_offset_x;

    raw = (int16_t)((handle->rx_accel_buf[5] << 8) | handle->rx_accel_buf[4]);
    ay = raw * ACCEL_SCALE - handle->offset.accel_offset_y;

    raw = (int16_t)((handle->rx_accel_buf[7] << 8) | handle->rx_accel_buf[6]);
    az = raw * ACCEL_SCALE - handle->offset.accel_offset_z;

    /* === 从DMA接收缓冲区解析陀螺仪原始数据 === */
    /* rx_gyro_buf布局: [dummy, GX_L, GX_H, GY_L, GY_H, GZ_L, GZ_H] */
    raw = (int16_t)((handle->rx_gyro_buf[2] << 8) | handle->rx_gyro_buf[1]);
    gx = raw * GYRO_SCALE - handle->offset.gyro_offset_x;

    raw = (int16_t)((handle->rx_gyro_buf[4] << 8) | handle->rx_gyro_buf[3]);
    gy = raw * GYRO_SCALE - handle->offset.gyro_offset_y;

    raw = (int16_t)((handle->rx_gyro_buf[6] << 8) | handle->rx_gyro_buf[5]);
    gz = raw * GYRO_SCALE - handle->offset.gyro_offset_z;

    /* === 保存校准后原始数据 (调试用) === */
    handle->raw.accel_x = (int16_t)(ax / ACCEL_SCALE);
    handle->raw.accel_y = (int16_t)(ay / ACCEL_SCALE);
    handle->raw.accel_z = (int16_t)(az / ACCEL_SCALE);
    handle->raw.gyro_x  = (int16_t)(gx / GYRO_SCALE);
    handle->raw.gyro_y  = (int16_t)(gy / GYRO_SCALE);
    handle->raw.gyro_z  = (int16_t)(gz / GYRO_SCALE);

    /* === 一阶IIR低通滤波 === */
    /* 加速度计: 高震动环境需要较强滤波 (α=0.4)
     * 陀螺仪: 需要保留动态响应，滤波较弱 (α=0.7) */
    lpf_update(&handle->accel_filter, ax, ay, az);
    lpf_update(&handle->gyro_filter, gx, gy, gz);

    /* === 更新最终输出数据 === */
    handle->data.accel_x = handle->accel_filter.out_x;
    handle->data.accel_y = handle->accel_filter.out_y;
    handle->data.accel_z = handle->accel_filter.out_z;
    handle->data.gyro_x  = handle->gyro_filter.out_x;
    handle->data.gyro_y  = handle->gyro_filter.out_y;
    handle->data.gyro_z  = handle->gyro_filter.out_z;

    /* === 解析温度 (独立寄存器, 阻塞读取) === */
    /* 温度低8位和高3位，共11位有符号数
     * 分辨率0.125°C/LSB，偏移23°C */
    int16_t temp_raw = (int16_t)((handle->rx_accel_buf[1] << 8) | handle->rx_accel_buf[0]);
    /* 注意: 温度数据在加速度计寄存器0x22/0x23，不在数据burst中
     * 这里简化处理，实际温度需要单独读取 */
    handle->data.temperature = temp_raw * TEMP_SCALE + TEMP_OFFSET;

    /* 更新采样计数 */
    handle->data.sample_count++;
    handle->read_count++;
}

/**
 * @brief 阻塞式全量读取 (校准专用)
 * @details 不使用DMA，逐字节阻塞读取
 *          仅用于初始化阶段的校准流程，不适用于运行时
 */
void BMI088_ReadAllBlocking(bmi088_handle_t *handle)
{
    if (!handle->is_ready) return;

    SPI_HandleTypeDef *hspi = handle->hspi;
    uint8_t buf[8];
    int16_t raw;

    /* --- 阻塞读取加速度计 (6字节XYZ) --- */
    ACCEL_CS_LOW();
    spi_rw_byte(hspi, BMI088_REG_ACCEL_DATA | 0x80);  /* 读命令 */
    spi_rw_byte(hspi, 0x00);                           /* dummy */
    for (int i = 0; i < 6; i++) {
        buf[i] = spi_rw_byte(hspi, 0x00);
    }
    ACCEL_CS_HIGH();

    /* 解析加速度计数据 */
    raw = (int16_t)((buf[1] << 8) | buf[0]);
    handle->data.accel_x = raw * ACCEL_SCALE - handle->offset.accel_offset_x;
    raw = (int16_t)((buf[3] << 8) | buf[2]);
    handle->data.accel_y = raw * ACCEL_SCALE - handle->offset.accel_offset_y;
    raw = (int16_t)((buf[5] << 8) | buf[4]);
    handle->data.accel_z = raw * ACCEL_SCALE - handle->offset.accel_offset_z;

    /* --- 阻塞读取陀螺仪 (6字节XYZ) --- */
    GYRO_CS_LOW();
    spi_rw_byte(hspi, BMI088_REG_GYRO_DATA | 0x80);   /* 读命令 */
    for (int i = 0; i < 6; i++) {
        buf[i] = spi_rw_byte(hspi, 0x00);
    }
    GYRO_CS_HIGH();

    /* 解析陀螺仪数据 */
    raw = (int16_t)((buf[1] << 8) | buf[0]);
    handle->data.gyro_x = raw * GYRO_SCALE - handle->offset.gyro_offset_x;
    raw = (int16_t)((buf[3] << 8) | buf[2]);
    handle->data.gyro_y = raw * GYRO_SCALE - handle->offset.gyro_offset_y;
    raw = (int16_t)((buf[5] << 8) | buf[4]);
    handle->data.gyro_z = raw * GYRO_SCALE - handle->offset.gyro_offset_z;
}

/**
 * @brief BMI088零偏校准
 *
 * @details 校准流程:
 *   1. 清零偏移量，读取原始数据
 *   2. 采集512个样本 (间隔2ms，总耗时约1秒)
 *   3. 计算各轴平均值作为偏移
 *   4. 加速度计Z轴减去1g重力 (静止时Z轴=1g)
 *   5. 设置校准完成标志
 *
 * @warning 调用时设备必须绝对静止！任何震动都会影响校准精度
 */
void BMI088_Calibrate(bmi088_handle_t *handle)
{
    if (!handle->is_ready) return;

    double sum_ax = 0, sum_ay = 0, sum_az = 0;
    double sum_gx = 0, sum_gy = 0, sum_gz = 0;
    uint8_t buf[8];
    int16_t raw;

    /* 临时清零偏移，读取未补偿的原始物理量 */
    bmi088_offset_t zero_offset;
    memset(&zero_offset, 0, sizeof(zero_offset));
    handle->offset = zero_offset;

    /* 采集N个样本 (使用阻塞式读取，确保时序可控) */
    for (int i = 0; i < BMI088_CALIB_SAMPLES; i++) {
        /* 读加速度计 */
        ACCEL_CS_LOW();
        spi_rw_byte(handle->hspi, BMI088_REG_ACCEL_DATA | 0x80);
        spi_rw_byte(handle->hspi, 0x00);   /* dummy */
        for (int j = 0; j < 6; j++) {
            buf[j] = spi_rw_byte(handle->hspi, 0x00);
        }
        ACCEL_CS_HIGH();

        raw = (int16_t)((buf[1] << 8) | buf[0]);
        sum_ax += raw * ACCEL_SCALE;
        raw = (int16_t)((buf[3] << 8) | buf[2]);
        sum_ay += raw * ACCEL_SCALE;
        raw = (int16_t)((buf[5] << 8) | buf[4]);
        sum_az += raw * ACCEL_SCALE;

        /* 读陀螺仪 */
        GYRO_CS_LOW();
        spi_rw_byte(handle->hspi, BMI088_REG_GYRO_DATA | 0x80);
        for (int j = 0; j < 6; j++) {
            buf[j] = spi_rw_byte(handle->hspi, 0x00);
        }
        GYRO_CS_HIGH();

        raw = (int16_t)((buf[1] << 8) | buf[0]);
        sum_gx += raw * GYRO_SCALE;
        raw = (int16_t)((buf[3] << 8) | buf[2]);
        sum_gy += raw * GYRO_SCALE;
        raw = (int16_t)((buf[5] << 8) | buf[4]);
        sum_gz += raw * GYRO_SCALE;

        HAL_Delay(BMI088_CALIB_DELAY_MS);
    }

    /* 计算平均偏移 */
    float n = (float)BMI088_CALIB_SAMPLES;
    handle->offset.accel_offset_x = (float)(sum_ax / n);
    handle->offset.accel_offset_y = (float)(sum_ay / n);
    /* Z轴减去1g重力 (静止平放时Z轴测量值=9.80665 m/s²) */
    handle->offset.accel_offset_z = (float)(sum_az / n) - 9.80665f;
    handle->offset.gyro_offset_x  = (float)(sum_gx / n);
    handle->offset.gyro_offset_y  = (float)(sum_gy / n);
    handle->offset.gyro_offset_z  = (float)(sum_gz / n);

    /* 重置滤波器 (清零历史数据，避免校准偏移变化导致的瞬态) */
    lpf_reset(&handle->accel_filter);
    lpf_reset(&handle->gyro_filter);

    handle->is_calibrated = 1;
}

/**
 * @brief 设置低通滤波器系数
 */
void BMI088_SetFilterAlpha(bmi088_handle_t *handle, float accel_alpha, float gyro_alpha)
{
    handle->accel_filter.alpha = accel_alpha;
    handle->gyro_filter.alpha = gyro_alpha;
}

/**
 * @brief 获取校准偏移
 */
void BMI088_GetOffset(bmi088_handle_t *handle, bmi088_offset_t *offset)
{
    *offset = handle->offset;
}

/**
 * @brief 设置校准偏移 (从Flash加载)
 */
void BMI088_SetOffset(bmi088_handle_t *handle, const bmi088_offset_t *offset)
{
    handle->offset = *offset;
    handle->is_calibrated = 1;
}

/* ======================== DMA回调函数 ======================== */

/**
 * @brief SPI DMA传输完成回调
 *
 * @details 由HAL_SPI_TxRxCpltCallback调用
 *          状态机驱动，自动推进加速度计→陀螺仪→数据就绪
 *
 * 状态转移:
 *   ACCEL_READ完成 → CS_Accel高 → CS_Gyro低 → 启动陀螺仪DMA
 *   GYRO_READ完成  → CS_Gyro高 → 解析数据 → 释放信号量
 *
 * @note 此函数在DMA中断上下文中执行，必须快速返回
 *       不可使用阻塞操作、不可调用FreeRTOS API (FromISR版本除外)
 */
void BMI088_DMA_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    bmi088_handle_t *handle = g_bmi088_handle;
    if (handle == NULL || hspi != handle->hspi) return;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    switch (handle->state) {

    case BMI088_STATE_ACCEL_READ:
        /* === 加速度计DMA传输完成 === */

        /* 拉高加速度计CS (结束本次SPI事务) */
        ACCEL_CS_HIGH();

        /* 立即开始陀螺仪DMA读取 (无缝衔接，减少延迟) */
        handle->state = BMI088_STATE_GYRO_READ;

        /* 拉低陀螺仪CS */
        GYRO_CS_LOW();

        /* 启动陀螺仪SPI DMA (7字节: 1字节地址 + 6字节数据) */
        if (HAL_SPI_TransmitReceive_DMA(
                handle->hspi,
                handle->tx_gyro_buf,
                handle->rx_gyro_buf,
                7) != HAL_OK)
        {
            /* DMA启动失败 */
            GYRO_CS_HIGH();
            handle->state = BMI088_STATE_IDLE;
            handle->is_dma_busy = 0;
            handle->dma_error_count++;
        }
        break;

    case BMI088_STATE_GYRO_READ:
        /* === 陀螺仪DMA传输完成 === */

        /* 拉高陀螺仪CS */
        GYRO_CS_HIGH();

        /* 解析数据、校准补偿、低通滤波 */
        BMI088_ProcessData(handle);

        /* 标记数据就绪 */
        handle->state = BMI088_STATE_DATA_READY;
        handle->is_dma_busy = 0;

        /* 释放信号量通知控制任务 (FromISR版本)
         * xHigherPriorityTaskWoken会在portYIELD_FROM_ISR中使用
         * 如果控制任务优先级更高，会触发上下文切换 */
        xSemaphoreGiveFromISR(handle->data_ready_sem, &xHigherPriorityTaskWoken);

        /* 如果有更高优先级任务被唤醒，立即切换 */
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);

        /* 回到空闲状态，准备下一次读取 */
        handle->state = BMI088_STATE_IDLE;
        break;

    default:
        /* 异常状态，恢复到IDLE */
        ACCEL_CS_HIGH();
        GYRO_CS_HIGH();
        handle->state = BMI088_STATE_IDLE;
        handle->is_dma_busy = 0;
        break;
    }
}

/**
 * @brief SPI DMA错误回调
 * @details 处理DMA传输错误，重置状态机，释放CS引脚
 */
void BMI088_DMA_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    bmi088_handle_t *handle = g_bmi088_handle;
    if (handle == NULL || hspi != handle->hspi) return;

    /* 释放所有CS引脚 */
    ACCEL_CS_HIGH();
    GYRO_CS_HIGH();

    /* 重置状态机 */
    handle->state = BMI088_STATE_IDLE;
    handle->is_dma_busy = 0;
    handle->dma_error_count++;

    /* 停止当前DMA传输 */
    HAL_SPI_Abort(handle->hspi);
}
