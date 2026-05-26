"""
RM飞镖末段视觉制导系统 - OpenMV主程序

功能：
1. 圆形绿灯识别 (使用armor_detector模块)
2. UART数据传输 (使用communication模块)
3. 性能监控

适用场景：
- 10米左右检测距离
- 高帧率低延迟 (60fps+)
- 波特率115200

使用方法：
1. 将此文件和armor_detector.py、communication.py上传到OpenMV
2. 根据实际环境调整HSV阈值和曝光参数
3. 运行程序

作者：Guidance Vision Team
版本：2.0.0
"""

import sensor
import time
from pyb import LED
from armor_detector import init_sensor, detect_green_light, FPSCounter, draw_debug_info
from communication import UARTManager

# ==================== 主程序 ====================

def main():
    """
    主程序入口

    循环执行：
    1. 获取图像
    2. 检测圆形绿灯
    3. 发送目标坐标 (115200波特率)
    4. 统计帧率
    """
    # 初始化传感器
    init_sensor()

    # 初始化UART通信 (115200波特率)
    uart_manager = UARTManager(uart_id=3, baudrate=115200)

    # 创建帧率计数器
    fps_counter = FPSCounter()

    # 创建时钟对象
    clock = time.clock()

    # LED指示灯
    led_red = LED(1)
    led_green = LED(2)

    print("开始检测圆形绿灯...")

    while True:
        clock.tick()

        # 获取图像
        img = sensor.snapshot()

        # 检测圆形绿灯
        target_x, target_y, found, debug_img = detect_green_light(img)

        # 发送数据到STM32
        uart_manager.send_target(target_x, target_y, found)

        # 更新帧率
        fps_counter.update()

        # LED状态指示
        if found:
            led_red.on()
            led_green.off()
        else:
            led_red.off()
            led_green.on()

        # 绘制调试信息（调试时启用）
        # draw_debug_info(debug_img, target_x, target_y, found)


if __name__ == "__main__":
    main()
