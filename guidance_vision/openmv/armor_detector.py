"""
圆形绿灯识别模块
用于飞镖末段视觉制导系统

功能：
- HSV颜色提取（绿色）
- 圆形目标检测
- 中心点输出
- 高帧率低延迟优化

适用场景：
- 10米左右检测距离
- 高速运动环境
- 强光抗干扰

作者：Guidance Vision Team
版本：2.0.0
"""

import sensor
import image
import time
import math

# ==================== 配置参数 ====================

# 图像分辨率配置（低分辨率提升帧率）
IMG_WIDTH = 160
IMG_HEIGHT = 120

# HSV阈值配置（绿色灯）
# 绿色HSV阈值 [L_H, L_S, L_V, H_H, H_S, H_V]
# 绿色色相范围: 35-85
GREEN_THRESHOLD = (35, 80, 50, 85, 255, 255)

# 圆形检测参数
MIN_CIRCLE_RADIUS = 2      # 最小半径（像素）
MAX_CIRCLE_RADIUS = 30     # 最大半径（像素）
MIN_CIRCLE_AREA = 10       # 最小面积
MAX_CIRCLE_AREA = 2000     # 最大面积
CIRCULARITY_THRESH = 0.6   # 圆形度阈值 (0-1, 越接近1越圆)

# 目标图像中心坐标
IMG_CENTER_X = IMG_WIDTH // 2
IMG_CENTER_Y = IMG_HEIGHT // 2

# ==================== 初始化传感器 ====================

def init_sensor():
    """
    初始化摄像头传感器

    配置说明（参考海康CS016参数：曝光300，增益0）：
    - 低分辨率(160x120)提升处理速度，目标帧率60fps+
    - 自动白平衡关闭，避免颜色干扰
    - 固定曝光300，与海康CS016一致
    - 增益0，减少噪声
    """
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QQVGA)  # 160x120
    sensor.skip_frames(time=2000)

    # 关闭自动白平衡，避免颜色偏差
    sensor.set_auto_whitebal(False)

    # 关闭自动增益，增益设为0（与海康CS016一致）
    sensor.set_auto_gain(False, gain_db=0)

    # 设置曝光值300（与海康CS016一致）
    sensor.set_auto_exposure(False, exposure_us=300)

    print("传感器初始化完成 (曝光: 300us, 增益: 0dB)")
    return sensor


# ==================== 颜色提取 ====================

def extract_green_blobs(img):
    """
    提取绿色色块

    使用HSV阈值进行颜色分割，返回符合条件的绿色色块列表

    Args:
        img: 输入图像

    Returns:
        绿色色块列表
    """
    blobs = img.find_blobs([GREEN_THRESHOLD],
                           pixels_threshold=MIN_CIRCLE_AREA,
                           area_threshold=MIN_CIRCLE_AREA,
                           merge=True,
                           margin=5)
    return blobs


# ==================== 圆形筛选 ====================

def filter_circular_blobs(blobs):
    """
    筛选圆形色块

    通过圆形度（面积/外接圆面积）筛选圆形目标
    圆形度 = 4π * area / perimeter²
    完美圆形的圆形度 = 1.0

    Args:
        blobs: 原始色块列表

    Returns:
        圆形色块列表
    """
    circular_blobs = []

    for blob in blobs:
        # 面积筛选
        if blob.area() < MIN_CIRCLE_AREA or blob.area() > MAX_CIRCLE_AREA:
            continue

        # 半径筛选（通过面积估算半径）
        estimated_radius = math.sqrt(blob.area() / math.pi)
        if estimated_radius < MIN_CIRCLE_RADIUS or estimated_radius > MAX_CIRCLE_RADIUS:
            continue

        # 长宽比筛选（圆形的长宽比接近1）
        if blob.w() > 0 and blob.h() > 0:
            aspect_ratio = blob.w() / blob.h()
            # 允许20%误差
            if aspect_ratio < 0.8 or aspect_ratio > 1.2:
                continue

        # 圆形度筛选
        # 使用 pixels / (w * h) 作为近似圆形度
        # 完美圆形: pixels / (w * h) ≈ π/4 ≈ 0.785
        if blob.w() > 0 and blob.h() > 0:
            fill_ratio = blob.pixels() / (blob.w() * blob.h())
            # 圆形填充率应该在0.6-0.9之间
            if fill_ratio < 0.5 or fill_ratio > 1.0:
                continue

        circular_blobs.append(blob)

    return circular_blobs


# ==================== 目标选择 ====================

def select_target(blobs):
    """
    选择最佳目标

    选择策略：
    1. 优先选择最接近图像中心的目标
    2. 如果距离相近，选择面积最大的

    Args:
        blobs: 圆形色块列表

    Returns:
        (target_x, target_y, found)
        target_x: 目标中心x坐标（相对于图像中心的偏移）
        target_y: 目标中心y坐标（相对于图像中心的偏移）
        found: 是否找到目标
    """
    if not blobs:
        return 0, 0, False

    best_blob = None
    best_score = float('inf')

    for blob in blobs:
        # 计算到图像中心的距离
        dx = blob.cx() - IMG_CENTER_X
        dy = blob.cy() - IMG_CENTER_Y
        distance = math.sqrt(dx * dx + dy * dy)

        # 综合评分：距离权重0.7 + 面积权重0.3（面积越小越远，可能是目标）
        # 10米处目标应该较小
        area_score = 1.0 / (blob.area() + 1)  # 面积越小分数越高
        score = distance * 0.7 + area_score * 100 * 0.3

        if score < best_score:
            best_score = score
            best_blob = blob

    if best_blob is None:
        return 0, 0, False

    # 计算目标偏移（相对于图像中心）
    target_x = best_blob.cx() - IMG_CENTER_X
    target_y = best_blob.cy() - IMG_CENTER_Y

    return target_x, target_y, True


# ==================== 主检测函数 ====================

def detect_green_light(img):
    """
    检测圆形绿灯

    主检测流程：
   1. 提取绿色色块
    2. 筛选圆形目标
    3. 选择最佳目标
    4. 计算中心偏移

    Args:
        img: 输入图像

    Returns:
        (target_x, target_y, found, debug_img)
        target_x: 目标x坐标偏移
        target_y: 目标y坐标偏移
        found: 是否找到目标
        debug_img: 调试图像
    """
    # 提取绿色色块
    green_blobs = extract_green_blobs(img)

    # 筛选圆形目标
    circular_blobs = filter_circular_blobs(green_blobs)

    # 选择最佳目标
    target_x, target_y, found = select_target(circular_blobs)

    return target_x, target_y, found, img


# 兼容旧接口
def detect_armor(img):
    """兼容旧接口，调用detect_green_light"""
    return detect_green_light(img)


# ==================== 调试绘图 ====================

def draw_debug_info(img, target_x, target_y, found, blobs=None):
    """
    绘制调试信息

    在图像上绘制检测结果，用于调试

    Args:
        img: 输入图像
        target_x: 目标x坐标
        target_y: 目标y坐标
        found: 是否找到目标
        blobs: 色块列表（可选）
    """
    # 绘制图像中心十字
    img.draw_cross(IMG_CENTER_X, IMG_CENTER_Y, color=(255, 255, 255), size=5)

    # 绘制检测到的圆形目标
    if blobs:
        for blob in blobs:
            # 绘制边界框
            img.draw_rectangle(blob.rect(), color=(0, 255, 0))
            # 绘制中心点
            img.draw_cross(blob.cx(), blob.cy(), color=(0, 255, 0), size=3)

    # 绘制目标偏移线
    if found:
        target_abs_x = target_x + IMG_CENTER_X
        target_abs_y = target_y + IMG_CENTER_Y
        img.draw_line(IMG_CENTER_X, IMG_CENTER_Y,
                     target_abs_x, target_abs_y,
                     color=(255, 0, 0), thickness=2)
        # 绘制目标圆圈
        img.draw_circle(target_abs_x, target_abs_y, 5, color=(255, 0, 0))


# ==================== 性能统计 ====================

class FPSCounter:
    """
    帧率统计类

    用于监控处理性能
    """
    def __init__(self):
        self.fps = 0
        self.frame_count = 0
        self.start_time = time.ticks_ms()

    def update(self):
        """更新帧率统计"""
        self.frame_count += 1
        elapsed = time.ticks_diff(time.ticks_ms(), self.start_time)

        # 每秒更新一次帧率
        if elapsed >= 1000:
            self.fps = self.frame_count * 1000 / elapsed
            self.frame_count = 0
            self.start_time = time.ticks_ms()

    def get_fps(self):
        """获取当前帧率"""
        return self.fps


# ==================== 主程序 ====================

def main():
    """
    主程序入口

    循环执行：
    1. 获取图像
    2. 检测圆形绿灯
    3. 输出目标坐标
    4. 统计帧率
    """
    # 初始化传感器
    init_sensor()

    # 创建帧率计数器
    fps_counter = FPSCounter()

    # 创建时钟对象
    clock = time.clock()

    print("开始检测圆形绿灯...")

    while True:
        clock.tick()

        # 获取图像
        img = sensor.snapshot()

        # 检测圆形绿灯
        target_x, target_y, found, debug_img = detect_green_light(img)

        # 绘制调试信息
        # draw_debug_info(debug_img, target_x, target_y, found)

        # 更新帧率
        fps_counter.update()

        # 输出结果
        if found:
            print("Green Light: X={}, Y={}, FPS={:.1f}".format(
                target_x, target_y, fps_counter.get_fps()))
        else:
            print("No target, FPS={:.1f}".format(fps_counter.get_fps()))


if __name__ == "__main__":
    main()
