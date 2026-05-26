/**
 * @file main_example.c
 * @brief STM32H743视觉制导主程序示例
 *
 * 展示如何使用视觉通信协议接收OpenMV数据
 *
 * @author Guidance Vision Team
 * @version 1.0.0
 */

#include "vision_protocol.h"
#include "stm32h7xx_hal.h"
#include <stdio.h>

/* ==================== 私有函数声明 ==================== */

static void SystemClock_Config(void);
static void Error_Handler(void);

/* ==================== 主程序 ==================== */

/**
 * @brief 主函数
 */
int main(void)
{
    /* 初始化HAL库 */
    HAL_Init();

    /* 配置系统时钟 */
    SystemClock_Config();

    /* 初始化视觉通信模块，波特率115200 */
    Vision_Init(115200);

    /* 主循环 */
    while (1) {
        /* 处理接收到的视觉数据 */
        Vision_Process();

        /* 检查是否有新目标数据 */
        VisionTarget_t target;
        if (Vision_GetTarget(&target)) {
            /* 找到目标 */
            if (target.found) {
                /* 在这里处理目标数据 */
                /* 例如：控制舵机转向目标 */
                /* Servo_SetAngle(target.target_x, target.target_y); */

                printf("Target: X=%d, Y=%d\r\n",
                       target.target_x, target.target_y);
            } else {
                /* 未找到目标 */
                printf("No target\r\n");
            }
        }

        /* 可选：打印统计信息 */
        static uint32_t last_print_time = 0;
        if (HAL_GetTick() - last_print_time >= 1000) {
            VisionStats_t stats;
            Vision_GetStats(&stats);
            printf("Stats: RX=%lu, ERR=%lu\r\n",
                   stats.rx_count, stats.error_count);
            last_print_time = HAL_GetTick();
        }

        /* 适当延时，避免过度占用CPU */
        HAL_Delay(1);
    }
}

/* ==================== 系统配置 ==================== */

/**
 * @brief 系统时钟配置
 * 配置H743的时钟树
 */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* 配置电源 */
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

    /* 配置电压调节器 */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

    /* 配置HSE和PLL */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 5;
    RCC_OscInitStruct.PLL.PLLN = 192;
    RCC_OscInitStruct.PLL.PLLP = 2;
    RCC_OscInitStruct.PLL.PLLQ = 2;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /* 配置总线时钟 */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                                | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * @brief 错误处理函数
 */
static void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        /* 错误状态，LED闪烁提示 */
    }
}

/**
 * @brief 重定向printf到UART
 */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart_vision, (uint8_t *)&ch, 1, 10);
    return ch;
}
