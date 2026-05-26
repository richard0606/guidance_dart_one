/**
 * @file    vision_receiver.c
 * @brief   视觉数据接收实现 (UART DMA + 空闲中断)
 * @details 接收视觉系统的目标偏差数据
 *
 * 通信协议 (与OpenMV端一致):
 *   帧头:   0xA5 (1字节)
 *   数据长度: 0x06 (1字节)
 *   target_x: int16_t, 小端序 (2字节)
 *   target_y: int16_t, 小端序 (2字节)
 *   found:    0x00/0x01 (1字节)
 *   CRC8:     CRC-8/MAXIM (1字节)
 *   帧尾:   0x5A (1字节)
 *   总长度: 9字节
 *
 * 接收方式:
 *   使用UART DMA + 空闲中断(IDLE Interrupt)
 *   空闲中断在一帧数据接收完毕后触发
 *   比逐字节中断效率高，CPU占用低
 *
 * @version 3.0
 * @date    2026-05-26
 */

#include "vision_receiver.h"

/* 超时时间 (ms) */
#define VISION_TIMEOUT_MS   200

/* ======================== 内部函数 ======================== */

/**
 * @brief 计算CRC8校验值 (CRC-8/MAXIM)
 * @details 与OpenMV端使用相同的CRC算法
 */
static uint8_t calc_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x31;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

/**
 * @brief 解析视觉帧
 * @param buf 数据缓冲区
 * @param len 数据长度
 * @param frame 输出帧结构
 * @retval 1 解析成功
 * @retval 0 帧错误
 */
static uint8_t parse_frame(const uint8_t *buf, uint16_t len, vision_frame_t *frame)
{
    /* 帧长度检查 (固定9字节) */
    if (len < VISION_PACKET_SIZE) {
        return 0;
    }

    /* 查找帧头 */
    uint16_t start = 0;
    while (start < len && buf[start] != VISION_FRAME_HEADER) {
        start++;
    }

    /* 检查是否有足够数据 */
    if (start + VISION_PACKET_SIZE > len) {
        return 0;
    }

    /* 检查帧头 */
    if (buf[start] != VISION_FRAME_HEADER) {
        return 0;
    }

    /* 检查数据长度 */
    if (buf[start + 1] != VISION_DATA_LEN) {
        return 0;
    }

    /* 检查帧尾 */
    if (buf[start + 8] != VISION_FRAME_TAIL) {
        return 0;
    }

    /* CRC校验 (对数据部分: target_x(2) + target_y(2) + found(1)) */
    uint8_t received_crc = buf[start + 7];
    uint8_t calculated_crc = calc_crc8(&buf[start + 2], VISION_DATA_LEN);
    if (received_crc != calculated_crc) {
        return 0;
    }

    /* 解析数据 (小端序) */
    frame->header = buf[start];
    frame->data_len = buf[start + 1];
    frame->target_x = (int16_t)((buf[start + 3] << 8) | buf[start + 2]);
    frame->target_y = (int16_t)((buf[start + 5] << 8) | buf[start + 4]);
    frame->found = buf[start + 6];
    frame->crc = received_crc;
    frame->tail = buf[start + 8];

    return 1;
}

/* ======================== 公开接口实现 ======================== */

/**
 * @brief 初始化视觉接收器
 */
void Vision_Init(vision_handle_t *handle, UART_HandleTypeDef *huart)
{
    memset(handle, 0, sizeof(vision_handle_t));
    handle->huart = huart;
    handle->state = VISION_STATE_IDLE;

    /* 开启UART DMA接收 (空闲中断模式)
     * 使用HAL_UARTEx_ReceiveToIdle_DMA:
     *   - DMA持续接收数据到缓冲区
     *   - 当总线空闲时触发中断
     *   - 适合不定长数据帧 */
    HAL_UARTEx_ReceiveToIdle_DMA(huart, handle->rx_buf, VISION_RX_BUF_SIZE);

    /* 关闭DMA半传输中断 (只在全传输/空闲时处理) */
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);

    handle->is_ready = 1;
}

/**
 * @brief 处理接收到的数据
 * @details 在UART空闲中断回调中调用
 *          将像素偏移转换为角度偏差
 */
void Vision_ProcessData(vision_handle_t *handle, uint16_t len)
{
    if (!handle->is_ready) return;

    vision_frame_t temp_frame;

    /* 解析帧 */
    if (parse_frame(handle->rx_buf, len, &temp_frame)) {
        /* 解析成功 */
        handle->frame = temp_frame;

        /* 像素偏移转换为角度偏差
         * 假设: 160x120分辨率，视角60°
         * 每像素约 60/160 = 0.375°
         * target_x: 正值=目标在右，负值=目标在左
         * target_y: 正值=目标在下，负值=目标在上 */
        float pixel_to_deg_x = 60.0f / 160.0f;  /* 水平视角/水平分辨率 */
        float pixel_to_deg_y = 45.0f / 120.0f;  /* 垂直视角/垂直分辨率 */

        handle->pitch_cmd_deg = -temp_frame.target_y * pixel_to_deg_y;  /* Y轴取反 (图像坐标系Y向下) */
        handle->yaw_cmd_deg   = temp_frame.target_x * pixel_to_deg_x;

        /* 偏差限幅 */
        if (handle->pitch_cmd_deg > VISION_PITCH_MAX_DEG)
            handle->pitch_cmd_deg = VISION_PITCH_MAX_DEG;
        if (handle->pitch_cmd_deg < -VISION_PITCH_MAX_DEG)
            handle->pitch_cmd_deg = -VISION_PITCH_MAX_DEG;
        if (handle->yaw_cmd_deg > VISION_YAW_MAX_DEG)
            handle->yaw_cmd_deg = VISION_YAW_MAX_DEG;
        if (handle->yaw_cmd_deg < -VISION_YAW_MAX_DEG)
            handle->yaw_cmd_deg = -VISION_YAW_MAX_DEG;

        handle->state = VISION_STATE_VALID;
        handle->last_rx_tick = HAL_GetTick();
        handle->valid_count++;
    } else {
        /* 解析失败 */
        handle->state = VISION_STATE_ERROR;
        handle->error_count++;
    }

    /* 重新开启DMA接收 */
    HAL_UARTEx_ReceiveToIdle_DMA(handle->huart, handle->rx_buf, VISION_RX_BUF_SIZE);
    __HAL_DMA_DISABLE_IT(handle->huart->hdmarx, DMA_IT_HT);
}

/**
 * @brief 获取视觉偏差数据
 */
uint8_t Vision_GetCommand(vision_handle_t *handle, float *pitch_deg, float *yaw_deg)
{
    if (Vision_IsValid(handle)) {
        *pitch_deg = handle->pitch_cmd_deg;
        *yaw_deg = handle->yaw_cmd_deg;
        return 1;
    }
    return 0;
}

/**
 * @brief 检查视觉数据是否有效
 */
uint8_t Vision_IsValid(vision_handle_t *handle)
{
    if (handle->state != VISION_STATE_VALID) return 0;

    /* 检查是否超时 */
    uint32_t elapsed = HAL_GetTick() - handle->last_rx_tick;
    if (elapsed > VISION_TIMEOUT_MS) {
        handle->state = VISION_STATE_TIMEOUT;
        return 0;
    }
    return 1;
}

/**
 * @brief 视觉数据超时检查
 */
void Vision_TimeoutCheck(vision_handle_t *handle)
{
    if (handle->state == VISION_STATE_VALID) {
        uint32_t elapsed = HAL_GetTick() - handle->last_rx_tick;
        if (elapsed > VISION_TIMEOUT_MS) {
            handle->state = VISION_STATE_TIMEOUT;
        }
    }
}
