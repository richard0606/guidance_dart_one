/**
 * @file    vision_receiver.h
 * @brief   视觉数据接收模块 (UART DMA)
 * @details 接收视觉系统发送的目标偏差数据
 *          协议: 帧头(0xA5) + 数据长度(1) + target_x(2) + target_y(2) + found(1) + CRC(1) + 帧尾(0x5A)
 *          总长度: 9字节
 *
 * @version 3.0
 * @date    2026-05-26
 */

#ifndef __VISION_RECEIVER_H
#define __VISION_RECEIVER_H

#include "dart_config.h"

/* 协议常量 */
#define VISION_PACKET_SIZE      9       /* 数据包总长度 */
#define VISION_DATA_LEN         6       /* 数据部分长度 */

/**
 * @brief 视觉数据帧结构 (与OpenMV通信协议一致)
 * @details 视觉系统发送的目标偏差
 *          target_x: 目标X坐标偏移 (像素)
 *          target_y: 目标Y坐标偏移 (像素)
 *          found: 是否找到目标
 */
typedef struct __attribute__((packed)) {
    uint8_t  header;            /* 帧头: 0xA5 */
    uint8_t  data_len;          /* 数据长度: 0x06 */
    int16_t  target_x;          /* 目标X偏移 (像素) */
    int16_t  target_y;          /* 目标Y偏移 (像素) */
    uint8_t  found;             /* 是否找到目标 (0/1) */
    uint8_t  crc;               /* CRC8校验 */
    uint8_t  tail;              /* 帧尾: 0x5A */
} vision_frame_t;

/**
 * @brief 视觉接收器状态
 */
typedef enum {
    VISION_STATE_IDLE = 0,      /* 空闲 */
    VISION_STATE_VALID,         /* 数据有效 */
    VISION_STATE_TIMEOUT,       /* 超时 */
    VISION_STATE_ERROR          /* 帧错误 */
} vision_state_t;

/**
 * @brief 视觉接收器句柄
 */
typedef struct {
    UART_HandleTypeDef *huart;          /* UART句柄 */
    uint8_t rx_buf[VISION_RX_BUF_SIZE]; /* DMA接收缓冲区 */
    vision_frame_t frame;               /* 解析后的帧数据 */
    float pitch_cmd_deg;                /* pitch偏差 (度) */
    float yaw_cmd_deg;                  /* yaw偏差 (度) */
    vision_state_t state;               /* 接收状态 */
    uint32_t last_rx_tick;              /* 最后接收时间戳 */
    uint32_t valid_count;               /* 有效帧计数 */
    uint32_t error_count;               /* 错误帧计数 */
    uint8_t is_ready;                   /* 初始化完成标志 */
} vision_handle_t;

/**
 * @brief 初始化视觉接收器
 * @param handle 句柄
 * @param huart  UART句柄
 * @details 开启UART DMA接收 (空闲中断模式)
 */
void Vision_Init(vision_handle_t *handle, UART_HandleTypeDef *huart);

/**
 * @brief 处理接收到的数据
 * @param handle 句柄
 * @param len    接收到的数据长度
 * @details 在UART空闲中断回调中调用
 *          解析帧数据，校验，更新偏差值
 */
void Vision_ProcessData(vision_handle_t *handle, uint16_t len);

/**
 * @brief 获取视觉偏差数据
 * @param handle    句柄
 * @param pitch_deg pitch偏差输出 (度)
 * @param yaw_deg   yaw偏差输出 (度)
 * @retval 1 数据有效
 * @retval 0 数据无效(超时或未收到)
 */
uint8_t Vision_GetCommand(vision_handle_t *handle, float *pitch_deg, float *yaw_deg);

/**
 * @brief 检查视觉数据是否有效
 * @details 超过200ms未收到新数据则判定为超时
 */
uint8_t Vision_IsValid(vision_handle_t *handle);

/**
 * @brief 视觉数据超时检查
 * @details 周期性调用，检测通信超时
 */
void Vision_TimeoutCheck(vision_handle_t *handle);

#endif /* __VISION_RECEIVER_H */
