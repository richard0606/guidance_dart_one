/**
 * @file vision_protocol.c
 * @brief 视觉通信协议实现
 *
 * 实现OpenMV与STM32H743之间的UART通信
 * 支持DMA接收和环形缓冲区
 * 协议: 帧头(0xA5) + 数据长度(0x06) + target_x(2) + target_y(2) + found(1) + CRC8(1) + 帧尾(0x5A)
 *
 * @author Guidance Vision Team
 * @version 2.0.0
 */

#include "vision_protocol.h"
#include "stm32h7xx_hal.h"
#include <string.h>

/* ==================== 私有变量 ==================== */

static UART_HandleTypeDef huart_vision;     /* UART句柄 */
static DMA_HandleTypeDef hdma_uart_rx;      /* DMA接收句柄 */

static RingBuffer_t rx_buffer;              /* 接收环形缓冲区 */
static uint8_t dma_rx_buffer[64];           /* DMA接收缓冲区 */

static VisionTarget_t latest_target;        /* 最新目标数据 */
static volatile bool new_data_flag;         /* 新数据标志 */

static VisionStats_t stats;                 /* 通信统计 */

static RxState_t rx_state;                  /* 接收状态机状态 */
static uint8_t rx_packet[VISION_PACKET_LENGTH]; /* 接收数据包 */
static uint8_t rx_index;                    /* 接收索引 */

/* ==================== CRC8计算 ==================== */

/**
 * @brief 计算CRC8校验值
 * 使用CRC-8/MAXIM算法
 */
uint8_t Vision_CalcCRC8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00;
    uint8_t i, j;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x31;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

/* ==================== 环形缓冲区实现 ==================== */

void RingBuffer_Init(RingBuffer_t *rb)
{
    rb->head = 0;
    rb->tail = 0;
    rb->count = 0;
}

uint16_t RingBuffer_Put(RingBuffer_t *rb, const uint8_t *data, uint16_t len)
{
    uint16_t written = 0;
    uint16_t i;

    for (i = 0; i < len; i++) {
        if (rb->count < RING_BUFFER_SIZE) {
            rb->buffer[rb->head] = data[i];
            rb->head = (rb->head + 1) % RING_BUFFER_SIZE;
            rb->count++;
            written++;
        } else {
            break;
        }
    }
    return written;
}

uint16_t RingBuffer_Get(RingBuffer_t *rb, uint8_t *data, uint16_t len)
{
    uint16_t read_count = 0;
    uint16_t i;

    for (i = 0; i < len && rb->count > 0; i++) {
        data[i] = rb->buffer[rb->tail];
        rb->tail = (rb->tail + 1) % RING_BUFFER_SIZE;
        rb->count--;
        read_count++;
    }
    return read_count;
}

uint16_t RingBuffer_Available(RingBuffer_t *rb)
{
    return rb->count;
}

void RingBuffer_Clear(RingBuffer_t *rb)
{
    rb->head = 0;
    rb->tail = 0;
    rb->count = 0;
}

/* ==================== UART初始化 ==================== */

/**
 * @brief 初始化UART外设
 * @param baudrate 波特率
 */
static void Vision_UART_Init(uint32_t baudrate)
{
    /* 使能时钟 */
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* 配置GPIO */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;  /* PD8=TX, PD9=RX */
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* 配置UART */
    huart_vision.Instance = USART3;
    huart_vision.Init.BaudRate = baudrate;
    huart_vision.Init.WordLength = UART_WORDLENGTH_8B;
    huart_vision.Init.StopBits = UART_STOPBITS_1;
    huart_vision.Init.Parity = UART_PARITY_NONE;
    huart_vision.Init.Mode = UART_MODE_TX_RX;
    huart_vision.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart_vision.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart_vision);

    /* 配置DMA接收 */
    hdma_uart_rx.Instance = DMA1_Stream1;
    hdma_uart_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_uart_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_uart_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_uart_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_uart_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_uart_rx.Init.Mode = DMA_CIRCULAR;
    hdma_uart_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_uart_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_uart_rx);

    __HAL_LINKDMA(&huart_vision, hdmarx, hdma_uart_rx);

    /* 配置DMA中断 */
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

    /* 配置UART中断 */
    HAL_NVIC_SetPriority(USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);

    /* 启动DMA接收 */
    HAL_UART_Receive_DMA(&huart_vision, dma_rx_buffer, sizeof(dma_rx_buffer));
}

/* ==================== 中断处理 ==================== */

/**
 * @brief DMA接收完成回调
 */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        /* 将数据放入环形缓冲区 */
        uint16_t half_size = sizeof(dma_rx_buffer) / 2;
        RingBuffer_Put(&rx_buffer, dma_rx_buffer, half_size);
    }
}

/**
 * @brief DMA接收完成回调
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        /* 将数据放入环形缓冲区 */
        uint16_t half_size = sizeof(dma_rx_buffer) / 2;
        RingBuffer_Put(&rx_buffer, &dma_rx_buffer[half_size], half_size);
    }
}

/**
 * @brief DMA1 Stream1中断处理
 */
void DMA1_Stream1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_uart_rx);
}

/**
 * @brief USART3中断处理
 */
void USART3_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart_vision);
}

/* ==================== 数据解析 ==================== */

/**
 * @brief 解析数据包
 * @param packet 数据包
 * @param target 目标数据指针
 * @return 是否解析成功
 */
static bool Vision_ParsePacket(const uint8_t *packet, VisionTarget_t *target)
{
    /* 检查帧头 */
    if (packet[0] != VISION_FRAME_HEADER) {
        return false;
    }

    /* 检查帧尾 */
    if (packet[8] != VISION_FRAME_TAIL) {
        return false;
    }

    /* 检查数据长度 */
    if (packet[1] != VISION_DATA_LENGTH) {
        return false;
    }

    /* 验证CRC校验 */
    uint8_t received_crc = packet[7];
    uint8_t calculated_crc = Vision_CalcCRC8(&packet[2], VISION_DATA_LENGTH);

    if (received_crc != calculated_crc) {
        return false;
    }

    /* 解析数据（小端序） */
    target->target_x = (int16_t)(packet[2] | (packet[3] << 8));
    target->target_y = (int16_t)(packet[4] | (packet[5] << 8));
    target->found = (packet[6] == 0x01);
    target->timestamp = HAL_GetTick();

    return true;
}

/**
 * @brief 状态机处理接收数据
 */
static void Vision_ProcessStateMachine(void)
{
    uint8_t byte;

    while (RingBuffer_Get(&rx_buffer, &byte, 1) == 1) {
        switch (rx_state) {
            case RX_STATE_IDLE:
                if (byte == VISION_FRAME_HEADER) {
                    rx_packet[0] = byte;
                    rx_index = 1;
                    rx_state = RX_STATE_LENGTH;
                }
                break;

            case RX_STATE_LENGTH:
                rx_packet[rx_index++] = byte;
                if (byte == VISION_DATA_LENGTH) {
                    rx_state = RX_STATE_DATA;
                } else {
                    rx_state = RX_STATE_IDLE;
                    rx_index = 0;
                }
                break;

            case RX_STATE_DATA:
                rx_packet[rx_index++] = byte;
                if (rx_index >= 7) {  /* 帧头 + 长度 + 6字节数据 */
                    rx_state = RX_STATE_CRC;
                }
                break;

            case RX_STATE_CRC:
                rx_packet[rx_index++] = byte;
                rx_state = RX_STATE_TAIL;
                break;

            case RX_STATE_TAIL:
                rx_packet[rx_index++] = byte;

                /* 尝试解析数据包 */
                VisionTarget_t target;
                if (Vision_ParsePacket(rx_packet, &target)) {
                    /* 解析成功 */
                    latest_target = target;
                    new_data_flag = true;
                    stats.rx_count++;
                    stats.last_time = HAL_GetTick();
                } else {
                    /* 解析失败 */
                    stats.error_count++;
                }

                /* 重置状态机 */
                rx_state = RX_STATE_IDLE;
                rx_index = 0;
                break;

            default:
                rx_state = RX_STATE_IDLE;
                rx_index = 0;
                break;
        }
    }
}

/* ==================== 公共接口实现 ==================== */

void Vision_Init(uint32_t baudrate)
{
    /* 初始化缓冲区 */
    RingBuffer_Init(&rx_buffer);

    /* 初始化状态机 */
    rx_state = RX_STATE_IDLE;
    rx_index = 0;

    /* 初始化统计数据 */
    stats.rx_count = 0;
    stats.error_count = 0;
    stats.last_time = 0;

    /* 初始化目标数据 */
    latest_target.target_x = 0;
    latest_target.target_y = 0;
    latest_target.found = false;
    latest_target.timestamp = 0;

    /* 初始化标志 */
    new_data_flag = false;

    /* 初始化UART */
    Vision_UART_Init(baudrate);
}

void Vision_Process(void)
{
    Vision_ProcessStateMachine();
}

bool Vision_GetTarget(VisionTarget_t *target)
{
    if (new_data_flag) {
        *target = latest_target;
        new_data_flag = false;
        return true;
    }
    return false;
}

void Vision_GetStats(VisionStats_t *target_stats)
{
    *target_stats = stats;
}

void Vision_ResetStats(void)
{
    stats.rx_count = 0;
    stats.error_count = 0;
    stats.last_time = 0;
}
