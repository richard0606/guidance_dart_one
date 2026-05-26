/**
 * @file    bmi088.h
 * @brief   BMI088 六轴IMU驱动 (SPI DMA + 中断)
 * @details 基于STM32H743 SPI DMA的高性能BMI088驱动
 *
 * 架构特点:
 *   - SPI DMA非阻塞传输，CPU零等待
 *   - 状态机管理加速度计/陀螺仪分时读取
 *   - 双缓冲防止数据撕裂
 *   - 一阶IIR低通滤波抑制高频震动
 *   - DWT微秒级时间戳同步
 *   - 二值信号量通知控制任务
 *
 * 读取流程:
 *   1. 1kHz定时器触发 → BMI088_StartRead()
 *   2. CS_Accel低 → SPI DMA发送地址+接收8字节
 *   3. DMA完成中断 → CS_Accel高 → CS_Gyro低 → SPI DMA发送地址+接收7字节
 *   4. DMA完成中断 → CS_Gyro高 → 解析数据 → 通知控制任务
 *
 * @version 3.0
 * @date    2026-05-25
 */

#ifndef __BMI088_H
#define __BMI088_H

#include "dart_config.h"
#include "FreeRTOS.h"
#include "semphr.h"

/* ======================== 寄存器地址定义 ======================== */

/* 加速度计寄存器 */
#define BMI088_REG_ACCEL_CHIP_ID        0x00    /* 芯片ID (应返回0x1E) */
#define BMI088_REG_ACCEL_DATA           0x12    /* 6字节XYZ数据起始地址 */
#define BMI088_REG_ACCEL_TEMP_L         0x22    /* 温度低字节 */
#define BMI088_REG_ACCEL_TEMP_H         0x23    /* 温度高字节 */
#define BMI088_REG_ACCEL_CONF           0x40    /* ODR和带宽配置 */
#define BMI088_REG_ACCEL_RANGE          0x41    /* 量程配置 */
#define BMI088_REG_ACCEL_INT1_IO_CONF   0x53    /* INT1引脚配置 */
#define BMI088_REG_ACCEL_INT1_INT2_MAP  0x56    /* 中断映射 */
#define BMI088_REG_ACCEL_PWR_CONF       0x7C    /* 电源模式 */
#define BMI088_REG_ACCEL_PWR_CTRL       0x7D    /* 使能控制 */
#define BMI088_REG_ACCEL_SOFTRESET      0x7E    /* 软复位 */

/* 陀螺仪寄存器 */
#define BMI088_REG_GYRO_CHIP_ID         0x00    /* 芯片ID (应返回0x0F) */
#define BMI088_REG_GYRO_DATA            0x02    /* 6字节XYZ数据起始地址 */
#define BMI088_REG_GYRO_RANGE           0x0F    /* 量程配置 */
#define BMI088_REG_GYRO_BANDWIDTH       0x10    /* 带宽配置 */
#define BMI088_REG_GYRO_INT_CTRL        0x15    /* 中断控制 */
#define BMI088_REG_GYRO_INT3_INT4_IO    0x16    /* INT引脚配置 */
#define BMI088_REG_GYRO_INT3_INT4_MAP   0x18    /* 中断映射 */
#define BMI088_REG_GYRO_SOFTRESET       0x14    /* 软复位 */

/* ======================== 量程配置值 ======================== */
#define BMI088_ACCEL_RANGE_3G           0x00    /* ±3g */
#define BMI088_ACCEL_RANGE_6G           0x01    /* ±6g */
#define BMI088_ACCEL_RANGE_12G          0x02    /* ±12g */
#define BMI088_ACCEL_RANGE_24G          0x03    /* ±24g (高动态环境) */

#define BMI088_ACCEL_ODR_12_5           0x05    /* 12.5Hz */
#define BMI088_ACCEL_ODR_25             0x06    /* 25Hz */
#define BMI088_ACCEL_ODR_50             0x07    /* 50Hz */
#define BMI088_ACCEL_ODR_100            0x08    /* 100Hz */
#define BMI088_ACCEL_ODR_200            0x09    /* 200Hz */
#define BMI088_ACCEL_ODR_400            0x0A    /* 400Hz */
#define BMI088_ACCEL_ODR_800            0x0B    /* 800Hz */
#define BMI088_ACCEL_ODR_1600           0x0C    /* 1600Hz (最高) */

#define BMI088_GYRO_RANGE_2000          0x00    /* ±2000°/s */
#define BMI088_GYRO_RANGE_1000          0x01    /* ±1000°/s */
#define BMI088_GYRO_RANGE_500           0x02    /* ±500°/s */
#define BMI088_GYRO_RANGE_250           0x03    /* ±250°/s */
#define BMI088_GYRO_RANGE_125           0x04    /* ±125°/s */

#define BMI088_GYRO_BW_532              0x00    /* 532Hz (无滤波) */
#define BMI088_GYRO_BW_230              0x01    /* 230Hz */
#define BMI088_GYRO_BW_116              0x02    /* 116Hz */
#define BMI088_GYRO_BW_47               0x03    /* 47Hz */
#define BMI088_GYRO_BW_23               0x04    /* 23Hz */
#define BMI088_GYRO_BW_12               0x05    /* 12Hz */
#define BMI088_GYRO_BW_64               0x06    /* 64Hz */
#define BMI088_GYRO_BW_32               0x07    /* 32Hz */

/* ======================== 校准配置 ======================== */
#define BMI088_CALIB_SAMPLES            512     /* 校准采样数 */
#define BMI088_CALIB_DELAY_MS           2       /* 采样间隔 ms */

/* ======================== DMA状态机枚举 ======================== */

/**
 * @brief BMI088 DMA传输状态
 * @details 管理SPI DMA多步传输的状态机
 *
 * 状态转移:
 *   IDLE → ACCEL_READ → GYRO_READ → DATA_READY → IDLE
 */
typedef enum {
    BMI088_STATE_IDLE = 0,      /* 空闲，等待触发 */
    BMI088_STATE_ACCEL_READ,    /* 加速度计DMA传输中 */
    BMI088_STATE_GYRO_READ,     /* 陀螺仪DMA传输中 */
    BMI088_STATE_DATA_READY     /* 数据就绪，等待处理 */
} bmi088_state_t;

/* ======================== 数据结构 ======================== */

/**
 * @brief BMI088原始数据 (int16_t)
 * @details 从SPI DMA缓冲区直接解析的16位有符号整数
 */
typedef struct {
    int16_t accel_x;            /* 加速度计X轴原始值 */
    int16_t accel_y;            /* 加速度计Y轴原始值 */
    int16_t accel_z;            /* 加速度计Z轴原始值 */
    int16_t gyro_x;             /* 陀螺仪X轴原始值 */
    int16_t gyro_y;             /* 陀螺仪Y轴原始值 */
    int16_t gyro_z;             /* 陀螺仪Z轴原始值 */
    int16_t temperature;        /* 温度原始值 */
} bmi088_raw_data_t;

/**
 * @brief BMI088校准偏移量
 * @details 存储零偏校准值，读取数据时自动减去
 *          加速度计Z轴偏移包含1g重力补偿
 */
typedef struct {
    float accel_offset_x;       /* 加速度计X轴零偏 (m/s²) */
    float accel_offset_y;       /* 加速度计Y轴零偏 (m/s²) */
    float accel_offset_z;       /* 加速度计Z轴零偏 (含1g重力) (m/s²) */
    float gyro_offset_x;        /* 陀螺仪X轴零偏 (°/s) */
    float gyro_offset_y;        /* 陀螺仪Y轴零偏 (°/s) */
    float gyro_offset_z;        /* 陀螺仪Z轴零偏 (°/s) */
} bmi088_offset_t;

/**
 * @brief 一阶IIR低通滤波器
 * @details y[n] = α * x[n] + (1-α) * y[n-1]
 *          α越小滤波越强，响应越慢
 *          推荐值: 0.3~0.6 (高震动环境)
 */
typedef struct {
    float alpha;                /* 滤波系数 (0~1) */
    float out_x;                /* X轴滤波输出 */
    float out_y;                /* Y轴滤波输出 */
    float out_z;                /* Z轴滤波输出 */
} lowpass_filter_t;

/**
 * @brief BMI088物理量数据 (float)
 * @details 经过校准补偿和低通滤波后的最终数据
 *          加速度: m/s²  角速度: °/s  温度: °C
 */
typedef struct {
    float accel_x;              /* X轴加速度 (m/s²) */
    float accel_y;              /* Y轴加速度 (m/s²) */
    float accel_z;              /* Z轴加速度 (m/s²) */
    float gyro_x;               /* X轴角速度 (°/s) */
    float gyro_y;               /* Y轴角速度 (°/s) */
    float gyro_z;               /* Z轴角速度 (°/s) */
    float temperature;          /* 温度 (°C) */
    uint32_t timestamp_us;      /* 数据采集时间戳 (DWT微秒) */
    uint32_t sample_count;      /* 采样计数 */
} bmi088_data_t;

/**
 * @brief BMI088设备句柄
 * @details 包含DMA缓冲区、状态机、滤波器、同步对象
 *
 * DMA缓冲区说明:
 *   tx_accel_buf: 发送给加速度计的SPI数据 [读命令, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
 *   rx_accel_buf: 从加速度计接收的SPI数据 [dummy, dummy, X_L, X_H, Y_L, Y_H, Z_L, Z_H]
 *   tx_gyro_buf:  发送给陀螺仪的SPI数据   [读命令, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
 *   rx_gyro_buf:  从陀螺仪接收的SPI数据   [dummy, X_L, X_H, Y_L, Y_H, Z_L, Z_H]
 *
 * 加速度计SPI协议: 发送地址(1字节) + dummy(1字节) + 数据(6字节) = 8字节
 * 陀螺仪SPI协议:   发送地址(1字节) + 数据(6字节) = 7字节
 */
typedef struct {
    /* --- SPI句柄 --- */
    SPI_HandleTypeDef  *hspi;               /* SPI外设句柄 */

    /* --- DMA传输缓冲区 (必须4字节对齐，DMA要求) --- */
    __attribute__((aligned(4))) uint8_t tx_accel_buf[8];  /* 加速度计DMA发送缓冲区 */
    __attribute__((aligned(4))) uint8_t rx_accel_buf[8];  /* 加速度计DMA接收缓冲区 */
    __attribute__((aligned(4))) uint8_t tx_gyro_buf[7];   /* 陀螺仪DMA发送缓冲区 */
    __attribute__((aligned(4))) uint8_t rx_gyro_buf[7];   /* 陀螺仪DMA接收缓冲区 */

    /* --- 状态机 --- */
    bmi088_state_t      state;              /* 当前DMA传输状态 */

    /* --- 数据输出 --- */
    bmi088_data_t       data;               /* 最终物理量数据 (已滤波+校准) */
    bmi088_raw_data_t   raw;                /* 原始数据 (校准后、滤波前) */

    /* --- 校准和滤波 --- */
    bmi088_offset_t     offset;             /* 校准偏移 */
    lowpass_filter_t    accel_filter;       /* 加速度计低通滤波器 */
    lowpass_filter_t    gyro_filter;        /* 陀螺仪低通滤波器 */

    /* --- FreeRTOS同步 --- */
    SemaphoreHandle_t   data_ready_sem;     /* 数据就绪二值信号量 */

    /* --- 状态标志 --- */
    uint8_t             accel_id;           /* 加速度计芯片ID */
    uint8_t             gyro_id;            /* 陀螺仪芯片ID */
    uint8_t             is_ready;           /* 初始化完成标志 */
    uint8_t             is_calibrated;      /* 校准完成标志 */
    uint8_t             is_dma_busy;        /* DMA传输忙标志 */

    /* --- 统计 --- */
    uint32_t            dma_error_count;    /* DMA错误计数 */
    uint32_t            read_count;         /* 总读取次数 */
} bmi088_handle_t;

/* ======================== 函数接口 ======================== */

/**
 * @brief 初始化BMI088 (SPI DMA模式)
 * @param handle 设备句柄
 * @param hspi   SPI外设句柄 (已由CubeMX初始化)
 * @retval HAL_OK 成功
 * @retval HAL_ERROR 芯片ID验证失败
 *
 * @details 初始化流程:
 *   1. 清零句柄，创建FreeRTOS信号量
 *   2. 硬件复位 (加速度计+陀螺仪软复位)
 *   3. 配置加速度计 (±24g, 1600Hz ODR)
 *   4. 配置陀螺仪 (±2000°/s, 230Hz带宽)
 *   5. 初始化低通滤波器
 *   6. 验证芯片ID
 *
 * @note 必须在CubeMX初始化SPI和DMA之后调用
 */
uint8_t BMI088_Init(bmi088_handle_t *handle, SPI_HandleTypeDef *hspi);

/**
 * @brief 启动一次DMA非阻塞读取
 * @param handle 设备句柄
 * @retval HAL_OK 启动成功
 * @retval HAL_BUSY 上一次读取未完成
 *
 * @details 触发DMA读取流程:
 *   1. 拉低加速度计CS
 *   2. 启动SPI DMA传输 (8字节)
 *   3. DMA完成中断自动推进状态机
 *   4. 全部完成后释放data_ready_sem信号量
 *
 * @note 在1kHz定时器中断或任务中调用
 * @note 调用后立即返回，数据在DMA完成中断中更新
 */
uint8_t BMI088_StartRead(bmi088_handle_t *handle);

/**
 * @brief 等待DMA读取完成
 * @param handle   设备句柄
 * @param timeout  超时时间 (FreeRTOS ticks)
 * @retval pdTRUE  数据就绪
 * @retval pdFALSE 超时
 *
 * @details 阻塞等待DMA传输完成信号量
 *          拿到信号量后调用BMI088_ProcessData()处理数据
 */
BaseType_t BMI088_WaitDataReady(bmi088_handle_t *handle, TickType_t timeout);

/**
 * @brief 处理DMA接收数据
 * @param handle 设备句柄
 * @details 在DMA完成、数据就绪后调用:
 *   1. 从DMA缓冲区解析原始int16_t数据
 *   2. 减去校准偏移
 *   3. 转换为物理单位 (m/s², °/s, °C)
 *   4. 一阶IIR低通滤波
 *   5. 更新时间戳
 */
void BMI088_ProcessData(bmi088_handle_t *handle);

/**
 * @brief 阻塞式同步读取 (用于校准等非实时场景)
 * @param handle 设备句柄
 * @details 使用HAL阻塞式SPI读取，不依赖DMA和中断
 *          仅用于初始化阶段的校准流程
 */
void BMI088_ReadAllBlocking(bmi088_handle_t *handle);

/**
 * @brief BMI088零偏校准
 * @param handle 设备句柄
 * @details 调用时设备必须保持静止！
 *   - 采集512个样本取平均
 *   - 加速度计Z轴补偿1g重力
 *   - 校准完成后自动设置is_calibrated标志
 *   - 使用阻塞式SPI读取，耗时约1秒
 */
void BMI088_Calibrate(bmi088_handle_t *handle);

/**
 * @brief 设置低通滤波器系数
 * @param handle   设备句柄
 * @param accel_alpha 加速度计滤波系数 (0.3~0.6推荐)
 * @param gyro_alpha  陀螺仪滤波系数 (0.5~0.8推荐)
 * @details alpha越大滤波越弱、响应越快
 *          高震动环境建议加速度计alpha=0.4，陀螺仪alpha=0.7
 */
void BMI088_SetFilterAlpha(bmi088_handle_t *handle, float accel_alpha, float gyro_alpha);

/**
 * @brief 获取校准偏移
 * @param handle 设备句柄
 * @param offset 输出偏移结构体
 */
void BMI088_GetOffset(bmi088_handle_t *handle, bmi088_offset_t *offset);

/**
 * @brief 设置校准偏移 (从Flash加载)
 * @param handle 设备句柄
 * @param offset 偏移结构体
 */
void BMI088_SetOffset(bmi088_handle_t *handle, const bmi088_offset_t *offset);

/**
 * @brief SPI DMA完成回调 (HAL层调用)
 * @param hspi SPI句柄
 * @details 由HAL_SPI_TxCpltCallback或HAL_SPI_TxRxCpltCallback调用
 *          驱动内部状态机自动推进
 *          必须在main.c中调用此函数
 */
void BMI088_DMA_TxRxCpltCallback(SPI_HandleTypeDef *hspi);

/**
 * @brief SPI DMA错误回调 (HAL层调用)
 * @param hspi SPI句柄
 * @details 处理DMA传输错误，重置状态机
 *          必须在main.c中调用此函数
 */
void BMI088_DMA_ErrorCallback(SPI_HandleTypeDef *hspi);

#endif /* __BMI088_H */
