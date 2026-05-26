/**
 * @file vision_protocol.h
 * @brief 视觉通信协议头文件
 *
 * 定义OpenMV与STM32H743之间的通信协议
 * 协议格式: 帧头(0xA5) + 数据长度(0x06) + target_x(2) + target_y(2) + found(1) + CRC8(1) + 帧尾(0x5A)
 *
 * @author Guidance Vision Team
 * @version 2.0.0
 */

#ifndef __VISION_PROTOCOL_H
#define __VISION_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ==================== 协议常量定义 ==================== */

#define VISION_FRAME_HEADER     0xA5    /* 帧头标识 */
#define VISION_FRAME_TAIL       0x5A    /* 帧尾标识 */
#define VISION_PACKET_LENGTH    9       /* 数据包长度 */
#define VISION_DATA_LENGTH      6       /* 数据部分长度 */

/* ==================== 数据结构定义 ==================== */

/**
 * @brief 目标数据结构
 */
typedef struct {
    int16_t target_x;       /* 目标X坐标偏移 */
    int16_t target_y;       /* 目标Y坐标偏移 */
    bool found;             /* 是否找到目标 */
    uint32_t timestamp;     /* 时间戳 */
} VisionTarget_t;

/**
 * @brief 接收状态机状态
 */
typedef enum {
    RX_STATE_IDLE,          /* 空闲状态 */
    RX_STATE_HEADER,        /* 等待帧头 */
    RX_STATE_LENGTH,        /* 等待数据长度 */
    RX_STATE_DATA,          /* 接收数据 */
    RX_STATE_CRC,           /* 等待CRC */
    RX_STATE_TAIL           /* 等待帧尾 */
} RxState_t;

/**
 * @brief 通信统计信息
 */
typedef struct {
    uint32_t rx_count;      /* 接收计数 */
    uint32_t error_count;   /* 错误计数 */
    uint32_t last_time;     /* 最后接收时间 */
} VisionStats_t;

/* ==================== 环形缓冲区 ==================== */

#define RING_BUFFER_SIZE    256     /* 缓冲区大小 */

/**
 * @brief 环形缓冲区结构
 */
typedef struct {
    uint8_t buffer[RING_BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint16_t count;
} RingBuffer_t;

/* ==================== 函数声明 ==================== */

/**
 * @brief 初始化视觉通信模块
 * @param baudrate 波特率
 */
void Vision_Init(uint32_t baudrate);

/**
 * @brief 处理接收到的数据
 * 该函数应在主循环中调用
 */
void Vision_Process(void);

/**
 * @brief 获取最新的目标数据
 * @param target 目标数据指针
 * @return 是否有新数据
 */
bool Vision_GetTarget(VisionTarget_t *target);

/**
 * @brief 获取通信统计信息
 * @param stats 统计信息指针
 */
void Vision_GetStats(VisionStats_t *stats);

/**
 * @brief 重置通信统计
 */
void Vision_ResetStats(void);

/**
 * @brief 计算CRC8校验值
 * @param data 数据指针
 * @param len 数据长度
 * @return CRC8值
 */
uint8_t Vision_CalcCRC8(const uint8_t *data, uint8_t len);

/* ==================== 环形缓冲区函数 ==================== */

/**
 * @brief 初始化环形缓冲区
 * @param rb 缓冲区指针
 */
void RingBuffer_Init(RingBuffer_t *rb);

/**
 * @brief 向缓冲区写入数据
 * @param rb 缓冲区指针
 * @param data 数据指针
 * @param len 数据长度
 * @return 实际写入的字节数
 */
uint16_t RingBuffer_Put(RingBuffer_t *rb, const uint8_t *data, uint16_t len);

/**
 * @brief 从缓冲区读取数据
 * @param rb 缓冲区指针
 * @param data 数据指针
 * @param len 要读取的长度
 * @return 实际读取的字节数
 */
uint16_t RingBuffer_Get(RingBuffer_t *rb, uint8_t *data, uint16_t len);

/**
 * @brief 获取缓冲区可读字节数
 * @param rb 缓冲区指针
 * @return 可读字节数
 */
uint16_t RingBuffer_Available(RingBuffer_t *rb);

/**
 * @brief 清空缓冲区
 * @param rb 缓冲区指针
 */
void RingBuffer_Clear(RingBuffer_t *rb);

#ifdef __cplusplus
}
#endif

#endif /* __VISION_PROTOCOL_H */
