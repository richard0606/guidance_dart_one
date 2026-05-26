## RM飞镖制导系统完整代码已创建完成。项目结构如下：
Dart_Guidance/
├── Core/
│   ├── Inc/
│   │   ├── dart_config.h           # 全局配置 (频率/PID参数/引脚)
│   │   ├── bmi088.h                # BMI088 IMU驱动接口
│   │   ├── mahony_ahrs.h           # Mahony AHRS姿态解算接口
│   │   ├── pid.h                   # 双环PID控制器接口
│   │   ├── servo.h                 # PWM舵机控制接口
│   │   ├── vision_receiver.h       # 视觉数据接收接口
│   │   ├── state_machine.h         # 状态机接口
│   │   ├── guidance_ctrl.h         # 制导控制器集成接口
│   │   ├── main.h                  # 主程序头文件
│   │   └── FreeRTOSConfig.h        # FreeRTOS配置
│   └── Src/
│       ├── bmi088.c                # BMI088驱动 (SPI通信+校准)
│       ├── mahony_ahrs.c           # Mahony AHRS (四元数+PI修正)
│       ├── pid.c                   # PID (位置式+积分限幅+微分滤波)
│       ├── servo.c                 # 舵机控制 (角度→PWM映射)
│       ├── vision_receiver.c       # 视觉接收 (UART DMA+空闲中断)
│       ├── state_machine.c         # 状态机 (8状态FSM)
│       ├── guidance_ctrl.c         # 制导控制器 (5个FreeRTOS任务)
│       └── main.c                  # 主程序 (CubeMX HAL初始化)
└── Docs/
    └── architecture.md             # 系统架构文档
## 核心架构
任务调度: 5个FreeRTOS任务按优先级调度

Task_IMU (1kHz, 优先级6): SPI读取BMI088 + Mahony姿态解算
Task_Control (500Hz, 优先级5): 双环PID + 舵机输出
Task_StateMachine (100Hz, 优先级3): 状态转移管理
Task_Vision (100Hz, 优先级2): UART视觉数据处理
Task_Monitor (50Hz, 优先级1): 调试输出
数据流: BMI088 → Mahony AHRS → 双环PID → 舵机PWM

控制架构: 双环级联PID

外环(姿态环): 角度误差 → 角速度目标
内环(角速度环): 角速度误差 → 舵面偏转
使用说明
用CubeMX生成STM32H743工程框架
将Core/Inc和Core/Src下的文件复制到工程中
根据实际硬件修改dart_config.h中的引脚和参数
调参优先修改dart_config.h中的PID参数
详细架构说明见architecture.md

## 更新bmi088
BMI088驱动已更新为SPI DMA + 中断架构。以下是变更总结：

修改的文件
文件	变更内容
bmi088.h	重写: DMA状态机枚举、双缓冲结构、低通滤波器、信号量
bmi088.c	重写: DMA状态机驱动、IIR低通滤波、DMA回调处理
guidance_ctrl.c	更新: Task_IMU改用DMA非阻塞API
guidance_ctrl.h	更新: 添加DMA时序说明
main.c	更新: SPI1 DMA配置、HAL回调路由
main.h	更新: DMA中断声明、回调声明
dart_config.h	更新: DMA配置、低通滤波系数
核心架构变化
旧方案 (阻塞式)

Task_IMU (1kHz):
  vTaskDelay(1ms) → BMI088_ReadAll() [阻塞30us] → Mahony → 通知Control
新方案 (SPI DMA + 中断)

Task_IMU (1kHz):
  BMI088_StartRead() → [DMA启动，立即返回]
  控制任务可并行执行...
  BMI088_WaitDataReady() → [DMA完成后中断释放信号量]
  Mahony → 通知Control → BMI088_StartRead() [提前启动下一次DMA]
DMA状态机

IDLE → [CS_Accel低] → ACCEL_READ → [DMA完成中断] → CS_Accel高
     → [CS_Gyro低] → GYRO_READ → [DMA完成中断] → CS_Gyro高
     → 解析数据+校准+滤波 → 释放信号量 → IDLE
低通滤波器

加速度计: α=0.4 (截止频率~100Hz，强滤波抑制震动)
陀螺仪:  α=0.7 (截止频率~250Hz，保留动态响应)
关键设计决策
DMA缓冲区4字节对齐: __attribute__((aligned(4))) 确保DMA传输效率
全局句柄指针: g_bmi088_handle 用于DMA回调路由到正确的设备实例
FromISR版本信号量: DMA回调在中断上下文使用 xSemaphoreGiveFromISR
提前启动DMA: 在通知控制任务后立即启动下一次DMA，实现任务级并行
阻塞式校准: 校准仍用阻塞SPI，确保时序可控，只执行一次

## 修改的文件pid
文件	变更
pid.h	重写: 新增dt参数、微分先行、条件积分、前馈、死区、Slew Rate
pid.c	重写: 完整PID实现 + 级联PID + yaw wrap
dart_config.h	更新: 外环/内环微分滤波系数
guidance_ctrl.c	更新: 适配新PID API，启用yaw wrap
核心改进
1. 显式dt参数 — 参数与频率解耦

// 旧: dt隐含在Ki/Kd中，换频率必须重新调参
PID_Init(&pid, kp, ki, kd, max_out, max_iout, d_coeff, mode);

// 新: dt显式传入，参数单位独立于采样频率
PID_Init(&pid, kp, ki, kd, max_out, max_iout, 0.002f, d_alpha);
2. 微分先行 (D-on-Measurement) — 目标突变无冲击

// 旧: D = Kd * d(error)/dt → 视觉目标突变时产生巨大微分尖峰
d_raw = (error - error_last) / dt;

// 新: D = -Kd * d(feedback)/dt → 只对反馈微分，目标突变不影响
d_raw = -(feedback - feedback_last) / dt;
3. 条件积分 — 比事后限幅更有效

// 旧: 先积分再限幅 → 积分已经饱和了才限幅
integral += error;
if (integral > max) integral = max;

// 新: 输出饱和时直接冻结积分 → 从根本上防饱和
if (!(output > max && error > 0)) {  // 方向会让输出更饱和才冻结
    integral += error * dt;
}
4. Yaw角度wrap — 处理360°→0°不连续

// 从350°转到10°时，误差应该是-20°而不是+340°
CascadePID_SetYawWrap(&pid_yaw, 1);
5. 前馈项 — 减少跟踪延迟

// 视觉偏差可以直接前馈到内环目标
CascadePID_CalcFF(&cascade, target, angle_fb, rate_fb, vision_feedforward);
参数建议 (dart_config.h)

/* Pitch轴 姿态环（外环）*/
PITCH_ATT_KP = 6.0f     // 每1°误差输出6°/s角速度目标
PITCH_ATT_KI = 0.0f     // 姿态环一般不用积分
PITCH_ATT_KD = 0.3f     // 抑制超调

/* Pitch轴 角速度环（内环）*/
PITCH_RATE_KP = 0.8f    // 每1°/s误差输出0.8°舵面偏转
PITCH_RATE_KI = 0.1f    // 消除角速度稳态误差
PITCH_RATE_KD = 0.01f   // 抑制角速度振荡

/* 微分滤波 */
PID_OUTER_D_ALPHA = 0.6f  // 外环: 截止频率~150Hz
PID_INNER_D_ALPHA = 0.8f  // 内环: 截止频率~300Hz
调参流程

1. 先调内环 (角速度环):
   - Kp从0.3开始，逐步增大直到角速度跟踪出现小幅振荡
   - 取振荡值的60%作为最终Kp
   - Ki从0.05开始，增大到消除稳态误差
   - Kd保持0.01，过大引入噪声

2. 再调外环 (姿态环):
   - Kp从3.0开始，增大到姿态跟踪有响应
   - Kd从0.1开始，抑制超调
   - Ki一般为0（飞行时间<1s，积分来不及生效）

3. 联调验证:
   - 阶跃响应: 目标突变30°，观察超调量和收敛时间
   - 正弦跟踪: 目标±20°@1Hz，观察相位滞后
   - 抗扰测试: 手动拨动飞镖，观察恢复速度
常见振荡原因
现象	频率特征	原因	解决方案
低频大幅振荡	1~5Hz	外环Kp过大	减小姿态环Kp
中频振荡	10~30Hz	内环Kp过大	减小角速度环Kp
高频抖动	50~100Hz	微分项噪声	减小d_alpha (加强滤波)
发射瞬间振荡	突发	加速度计饱和	降低Mahony Kp
稳态振荡	持续	舵机死区	增大死区补偿
单侧振荡	不对称	舵机非线性	检查舵机行程对称性

状态机已全面更新。以下是变更总结：

## 修改的文件状态机
文件	变更
state_machine.h	重写: 7状态+12事件、发射检测器、健康监控、完整API
state_machine.c	重写: 状态处理、事件矩阵、发射检测、超时保护
guidance_ctrl.c	更新: 使用新SM API、移除旧detect_launch
状态转移图

STANDBY ──(arm_cmd)──> ARMED ──(accel>15g×5ms)──> LAUNCH_DETECT
                         │                              │
                         │                       (确认5ms)
                         │                              │
                         │                              ▼
                         │                         RAIL_EXIT (50ms)
                         │                              │
                         │                        (离轨完成)
                         │                              │
                         │                              ▼
                         │                      ATTITUDE_STABLE (30ms)
                         │                              │
                         │                       (AHRS收敛)
                         │                              │
                         │                              ▼
                         └──────(disarm)─────────── GUIDING (800ms)
                                                       │
                                                 (飞行超时)
                                                       │
                                                       ▼
                                                    FINISHED

任意状态 ──(IMU/Servo/Timeout error)──> ERROR
飞行时序

t=0ms      STANDBY/ARMED     等待发射
t=+0ms     LAUNCH_DETECT     加速度>15g，开始确认
t=+5ms     RAIL_EXIT         发射确认，等待离轨 (PID关闭)
t=+55ms    ATTITUDE_STABLE   离轨完成，AHRS收敛 (PID关闭)
t=+85ms    GUIDING           姿态稳定，PID制导开始
t=+885ms   FINISHED          飞行超时，舵面锁定

有效制导时间: ~800ms
离轨+稳定开销: ~85ms (不消耗飞行时间)
关键设计决策
1. 发射检测: 加速度阈值 + 持续时间

// 不是简单的单次阈值判断，而是持续超阈值5ms才确认
// 防止震动、碰撞等瞬时加速度误触发
if (accel_g >= 15.0f) {
    exceed_duration = now - exceed_start;
    if (exceed_duration >= 5ms) → confirmed
} else {
    // 加速度降到阈值以下 → 重置计时 (消抖)
    exceed_duration = 0;
}
2. RAIL_EXIT: 离轨延时

为什么需要50ms离轨延时?
- 飞镖在发射架内时舵面不能动，否则会打到发射架
- 离轨后需要等飞镖完全离开发射架再启用PID
- 50ms足够飞镖以15g加速度离开发射架
3. ATTITUDE_STABLE: AHRS收敛

为什么需要30ms姿态稳定?
- 离轨瞬间有剧烈震动，陀螺仪数据可能饱和
- Mahony滤波器需要几个周期才能收敛
- 过早启用PID会导致舵面剧烈摆动
4. PID/Servo使能分离

// 不同状态有不同的PID/Servo行为:
STANDBY:         pid=0, servo=1 (回中)
ARMED:           pid=0, servo=1 (回中)
LAUNCH_DETECT:   pid=0, servo=1 (回中)
RAIL_EXIT:       pid=0, servo=1 (回中，不控制)
ATTITUDE_STABLE: pid=0, servo=1 (回中，等待收敛)
GUIDING:         pid=1, servo=1 (PID控制)
FINISHED:        pid=0, servo=0 (锁定当前位置)
ERROR:           pid=0, servo=0 (锁定所有输出)
5. 安全保护

IMU健康监控:
- 每次IMU数据到达时报告SM_ReportIMUData()
- 100Hz检查IMU数据是否超时(50ms)
- 超时触发EVENT_IMU_ERROR → ERROR状态

状态超时保护:
- 每个状态停留不超过2000ms
- 防止状态机卡死在某个状态

飞行中不允许DISARM:
- GUIDING/RAIL_EXIT/ATTITUDE_STABLE状态不允许手动锁定
- 防止误操作中断飞行
调试建议
调试输出格式

// 在Task_Monitor中输出状态机信息
printf("SM: state=%s event=%s flight=%lu ms\n",
       SM_GetStateName(sm->current_state),
       SM_GetEventName(sm->last_event),
       SM_GetFlightTime(sm));
关键观测点
观测项	正常值	异常值	可能原因
LAUNCH_DETECT停留时间	5ms	>100ms	加速度阈值设置过高
RAIL_EXIT停留时间	50ms	>200ms	卡轨检测触发
ATTITUDE_STABLE停留时间	30ms	>100ms	AHRS未收敛
GUIDING飞行时间	~800ms	<100ms	提前超时
IMU健康状态	1	0	SPI通信故障
发射加速度峰值	15~30g	<15g	发射器推力不足

