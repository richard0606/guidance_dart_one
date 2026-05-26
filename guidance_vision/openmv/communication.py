"""
UART通信协议模块
用于OpenMV与STM32H743之间的数据传输

功能：
- 数据打包与解包
- CRC校验
- 帧头帧尾检测
- 错误处理

作者：Guidance Vision Team
版本：1.0.0
"""

import struct
import pyb

# ==================== 协议配置 ====================

# 帧头标识
FRAME_HEADER = 0xA5

# 帧尾标识
FRAME_TAIL = 0x5A

# 数据包长度（字节）
# 帧头(1) + 数据长度(1) + target_x(2) + target_y(2) + found(1) + crc(1) + 帧尾(1) = 9字节
PACKET_LENGTH = 9

# UART配置
UART_BAUDRATE = 115200  # 波特率
UART_TIMEOUT = 100      # 超时时间(ms)

# ==================== CRC校验 ====================

def calculate_crc8(data):
    """
    计算CRC8校验值

    使用CRC-8/MAXIM算法

    Args:
        data: 字节数组

    Returns:
        CRC8校验值
    """
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = (crc << 1) ^ 0x31
            else:
                crc = crc << 1
            crc &= 0xFF
    return crc


# ==================== 数据打包 ====================

def pack_data(target_x, target_y, found):
    """
    打包目标数据

    数据格式：
    | 字节 | 内容 | 说明 |
    |------|------|------|
    | 0 | 0xA5 | 帧头 |
    | 1 | 0x06 | 数据长度 |
    | 2-3 | target_x | 目标X坐标（有符号16位） |
    | 4-5 | target_y | 目标Y坐标（有符号16位） |
    | 6 | found | 是否找到目标（0/1） |
    | 7 | crc | CRC8校验 |
    | 8 | 0x5A | 帧尾 |

    Args:
        target_x: 目标X坐标偏移
        target_y: 目标Y坐标偏移
        found: 是否找到目标

    Returns:
        打包后的字节数组
    """
    # 限制坐标范围（-32768 ~ 32767）
    target_x = max(-32768, min(32767, target_x))
    target_y = max(-32768, min(32767, target_y))

    # 转换found为字节
    found_byte = 0x01 if found else 0x00

    # 打包数据（小端序）
    # H: 无符号16位, h: 有符号16位, B: 无符号8位
    data = struct.pack('<hhB', target_x, target_y, found_byte)

    # 计算CRC校验（对数据部分）
    crc = calculate_crc8(data)

    # 组装完整数据包
    packet = bytearray(PACKET_LENGTH)
    packet[0] = FRAME_HEADER        # 帧头
    packet[1] = 0x06                # 数据长度
    packet[2:7] = data              # 数据部分
    packet[7] = crc                 # CRC校验
    packet[8] = FRAME_TAIL          # 帧尾

    return bytes(packet)


# ==================== 数据解包 ====================

def unpack_data(packet):
    """
    解包目标数据

    Args:
        packet: 接收到的数据包（9字节）

    Returns:
        (target_x, target_y, found, valid)
        target_x: 目标X坐标
        target_y: 目标Y坐标
        found: 是否找到目标
        valid: 数据是否有效
    """
    # 检查数据包长度
    if len(packet) != PACKET_LENGTH:
        return 0, 0, False, False

    # 检查帧头
    if packet[0] != FRAME_HEADER:
        return 0, 0, False, False

    # 检查帧尾
    if packet[8] != FRAME_TAIL:
        return 0, 0, False, False

    # 检查数据长度
    if packet[1] != 0x06:
        return 0, 0, False, False

    # 提取数据部分
    data = packet[2:7]

    # 验证CRC校验
    received_crc = packet[7]
    calculated_crc = calculate_crc8(data)
    if received_crc != calculated_crc:
        return 0, 0, False, False

    # 解包数据
    target_x, target_y, found_byte = struct.unpack('<hhB', data)
    found = found_byte == 0x01

    return target_x, target_y, found, True


# ==================== UART管理 ====================

class UARTManager:
    """
    UART通信管理类

    负责UART初始化、数据发送和接收
    """

    def __init__(self, uart_id=3, baudrate=UART_BAUDRATE):
        """
        初始化UART

        Args:
            uart_id: UART编号（OpenMV支持1-3）
            baudrate: 波特率
        """
        self.uart_id = uart_id
        self.baudrate = baudrate
        self.uart = None
        self.tx_count = 0
        self.rx_count = 0
        self.error_count = 0

        self._init_uart()

    def _init_uart(self):
        """初始化UART硬件"""
        try:
            if self.uart_id == 1:
                self.uart = pyb.UART(1, self.baudrate, timeout=UART_TIMEOUT)
            elif self.uart_id == 2:
                self.uart = pyb.UART(2, self.baudrate, timeout=UART_TIMEOUT)
            elif self.uart_id == 3:
                self.uart = pyb.UART(3, self.baudrate, timeout=UART_TIMEOUT)
            else:
                raise ValueError("Invalid UART ID: {}".format(self.uart_id))

            print("UART{} 初始化完成，波特率: {}".format(self.uart_id, self.baudrate))

        except Exception as e:
            print("UART初始化失败: {}".format(e))
            self.uart = None

    def send_target(self, target_x, target_y, found):
        """
        发送目标数据

        Args:
            target_x: 目标X坐标
            target_y: 目标Y坐标
            found: 是否找到目标

        Returns:
            是否发送成功
        """
        if self.uart is None:
            return False

        try:
            # 打包数据
            packet = pack_data(target_x, target_y, found)

            # 发送数据
            bytes_written = self.uart.write(packet)

            if bytes_written == PACKET_LENGTH:
                self.tx_count += 1
                return True
            else:
                self.error_count += 1
                return False

        except Exception as e:
            print("发送失败: {}".format(e))
            self.error_count += 1
            return False

    def receive_target(self):
        """
        接收目标数据

        Returns:
            (target_x, target_y, found, valid)
        """
        if self.uart is None:
            return 0, 0, False, False

        try:
            # 检查是否有数据可读
            if self.uart.any() < PACKET_LENGTH:
                return 0, 0, False, False

            # 读取数据包
            packet = self.uart.read(PACKET_LENGTH)

            if packet is None or len(packet) != PACKET_LENGTH:
                return 0, 0, False, False

            # 解包数据
            target_x, target_y, found, valid = unpack_data(packet)

            if valid:
                self.rx_count += 1
            else:
                self.error_count += 1

            return target_x, target_y, found, valid

        except Exception as e:
            print("接收失败: {}".format(e))
            self.error_count += 1
            return 0, 0, False, False

    def get_stats(self):
        """
        获取通信统计信息

        Returns:
            统计信息字典
        """
        return {
            'tx_count': self.tx_count,
            'rx_count': self.rx_count,
            'error_count': self.error_count
        }

    def reset_stats(self):
        """重置统计信息"""
        self.tx_count = 0
        self.rx_count = 0
        self.error_count = 0

    def close(self):
        """关闭UART"""
        if self.uart is not None:
            self.uart.close()
            self.uart = None
            print("UART{} 已关闭".format(self.uart_id))


# ==================== 环形缓冲区 ====================

class RingBuffer:
    """
    环形缓冲区

    用于UART数据接收缓冲
    """

    def __init__(self, size=256):
        """
        初始化环形缓冲区

        Args:
            size: 缓冲区大小（字节）
        """
        self.size = size
        self.buffer = bytearray(size)
        self.head = 0
        self.tail = 0
        self.count = 0

    def put(self, data):
        """
        写入数据到缓冲区

        Args:
            data: 字节数组

        Returns:
            实际写入的字节数
        """
        written = 0
        for byte in data:
            if self.count < self.size:
                self.buffer[self.head] = byte
                self.head = (self.head + 1) % self.size
                self.count += 1
                written += 1
            else:
                break
        return written

    def get(self, length):
        """
        从缓冲区读取数据

        Args:
            length: 要读取的字节数

        Returns:
            读取到的字节数组
        """
        data = bytearray()
        for _ in range(min(length, self.count)):
            data.append(self.buffer[self.tail])
            self.tail = (self.tail + 1) % self.size
            self.count -= 1
        return bytes(data)

    def available(self):
        """
        获取可读取的字节数

        Returns:
            可读取的字节数
        """
        return self.count

    def clear(self):
        """清空缓冲区"""
        self.head = 0
        self.tail = 0
        self.count = 0


# ==================== 测试函数 ====================

def test_pack_unpack():
    """
    测试数据打包和解包

    验证协议的正确性
    """
    print("测试数据打包和解包...")

    # 测试用例
    test_cases = [
        (100, 200, True),
        (-100, -200, False),
        (0, 0, True),
        (32767, -32768, True),
    ]

    for target_x, target_y, found in test_cases:
        # 打包
        packet = pack_data(target_x, target_y, found)

        # 解包
        rx_x, rx_y, rx_found, valid = unpack_data(packet)

        # 验证
        if valid and rx_x == target_x and rx_y == target_y and rx_found == found:
            print("PASS: ({}, {}, {})".format(target_x, target_y, found))
        else:
            print("FAIL: ({}, {}, {}) -> ({}, {}, {})".format(
                target_x, target_y, found, rx_x, rx_y, rx_found))

    print("测试完成")


if __name__ == "__main__":
    test_pack_unpack()
