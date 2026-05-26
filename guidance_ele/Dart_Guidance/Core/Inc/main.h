/**
 * @file    main.h
 * @brief   主程序头文件
 * @details 声明外设句柄和中断处理函数
 *
 * @version 3.0
 * @date    2026-05-25
 */

#ifndef __MAIN_H
#define __MAIN_H

#include "stm32h7xx_hal.h"

/* ======================== 外设句柄声明 ======================== */
extern SPI_HandleTypeDef  hspi1;        /* BMI088 SPI (DMA模式) */
extern UART_HandleTypeDef huart4;       /* 视觉UART (DMA接收) */
extern UART_HandleTypeDef huart1;       /* 调试UART */
extern TIM_HandleTypeDef  htim3;        /* 舵机PWM */

/* ======================== HAL回调函数 ======================== */
/* 以下回调函数在HAL中断上下文中调用，路由到对应驱动模块 */

/**
 * @brief SPI DMA全双工传输完成回调
 * @details 路由到BMI088驱动状态机
 *          加速度计完成 → 启动陀螺仪DMA
 *          陀螺仪完成 → 解析数据 → 释放信号量
 */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);

/**
 * @brief SPI DMA错误回调
 * @details 路由到BMI088驱动错误处理
 */
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi);

/**
 * @brief UART空闲中断+DMA接收完成回调
 * @details 路由到视觉数据接收模块
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);

/**
 * @brief UART错误回调
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);

/* ======================== 中断处理函数 ======================== */

/**
 * @brief 系统滴答定时器中断
 * @details HAL_Delay和FreeRTOS时基
 */
void SysTick_Handler(void);

/**
 * @brief DMA1 Stream0中断
 * @details SPI1 RX DMA / UART4 RX DMA (根据配置)
 */
void DMA1_Stream0_IRQHandler(void);

/**
 * @brief DMA1 Stream1中断
 * @details SPI1 TX DMA
 */
void DMA1_Stream1_IRQHandler(void);

/**
 * @brief UART4全局中断
 */
void UART4_IRQHandler(void);

#endif /* __MAIN_H */
