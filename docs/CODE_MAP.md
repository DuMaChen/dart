# 飞镖工程代码导航

本文件按阅读和调试顺序组织现有源码，不移动目录，也不改变Keil分组与引用。

将源码对象对应到实物前，先看[机械与程序对应分析](MECHANICAL_ALIGNMENT.md)。CAD查图编号、程序变量和实际电调ID是三种不同标识，不能直接互换。

## 推荐阅读顺序

1. [main.c](../Src/main.c)：外设初始化、CAN启动、舵机初值、调度器入口。
2. [freertos.c](../Src/freertos.c)：实际创建的任务及被注释的任务。
3. [missile_task.h](../application/missile_task.h)：动作参数、状态枚举和控制结构。
4. [missile_task.c](../application/missile_task.c)：反馈、目标、PID、状态转移及CAN发送。
5. [CAN_receive.h](../application/CAN_receive.h)和[CAN_receive.c](../application/CAN_receive.c)：ID、数组绑定和四路报文槽位。
6. [tim.c](../Src/tim.c)、[usart.c](../Src/usart.c)、[gpio.c](../Src/gpio.c)：实际通道、引脚和电平。

## 目录职责

| 目录或文件 | 内容 | 修改时重点 |
|---|---|---|
| `MDK-ARM/chassis_task.uvprojx` | Keil工程入口 | 增删源文件需同步项目，不能只改目录 |
| `Src/`、`Inc/` | HAL初始化与中断 | 先区分初始化、启动、业务调用三个层次 |
| `application/missile_task.c/.h` | 当前飞镖控制 | 优先检查状态动作与状态转移两部分 |
| `application/CAN_receive.c/.h` | CAN电机协议 | ID与数组索引、发送槽位必须一起核对 |
| `application/remote_control.c/.h` | 遥控解码 | USART3中断、18字节帧、拨杆数值 |
| `application/referee*.c/.h`、`protocol.h` | 裁判协议 | 当前能收包，不等于动作已受裁判互锁 |
| `application/INS_task.c/.h` | IMU采集、姿态、温控 | 初始化重试、DMA、任务通知 |
| `application/AutoGimbal.c/.h` | 保留的视觉/PC逻辑 | USART1解包注释，PC发送任务未创建 |
| `application/Service_USB.c/.h` | 保留的USB视觉接包 | USB任务和队列未创建 |
| `application/gimbal_behaviour.*`、`shoot.*` | 通用云台/射击逻辑 | 不是当前飞镖主循环；部分函数会占用当前舵机通道，勿直接同时启用 |
| `bsp/boards/` | CAN、遥控、串口、PWM等封装 | 沿调用者确认是否实际用到 |
| `components/controller/pid.*` | 通用PID | 输入单位、限幅、积分状态 |
| `components/devices/` | BMI088、IST8310驱动 | 芯片片选、复位、就绪信号 |
| `components/algorithm/` | 数学、AHRS、滤波 | `.lib`为工程依赖，不能当编译垃圾删除 |
| `support/` | FIFO、CRC、内存支持 | 与`components/support/`存在同名文件，按Keil引用识别实际版本 |
| `usb_cdc/` | 本工程引用的USB设备实现 | `Src/`中的同名USB文件不能混作实际编译版本 |
| `Drivers/`、`Middlewares/` | HAL、CMSIS、FreeRTOS | 不作为本轮机构调试的常规修改入口 |

## 主控制调用关系

```text
main
 ├─ 外设初始化 / can_filter_init / remote_control_init
 ├─ 启动TIM1 CH1、CH2并写初值
 └─ MX_FREERTOS_Init → missile_task
                         ├─ missile_init
                         └─ 每轮
                             ├─ missile_feedback_update
                             ├─ missile_control_loop
                             ├─ missile_state_transition
                             └─ CAN_cmd_shoot → CAN1 / 0x200

CAN1/CAN2 FIFO0中断 → 共享反馈回调 → motor_chassis[0..3]
USART3 IDLE中断 → rc_ctrl → Missle_control.shoot_rc
GPIO轮询 → Missle_control.key_1 / key_2 / key_3
```

## 常用参数入口

| 参数 | 定义位置 | 当前含义 |
|---|---|---|
| `SPEED_3508` | missile_task.h | 反馈侧速度目标，1500rpm，不是滑台线速度 |
| `COUNT_3508` | missile_task.h | 编码跨圈条件−2，左右使用正负对应值 |
| `SPEED_2006` | missile_task.h | 换算后速度目标3，不是3rpm |
| `COUNT_2006` | missile_task.h | 跨圈计数65，不是65mm |
| `TRIGGER_UP/DOWN` | missile_task.h | 2500/1150μs |
| `PUSH_UP/DOWN` | missile_task.h | 1500/2200μs |
| 3508/2006有效速度PID | missile_task.c的missile_init | 不要把同头文件中保留的旧云台PID当作当前参数 |
| 遥控UP/MID/DOWN | remote_control.h | 1/3/2 |
| 三路限位引脚 | Inc/main.h | PI7/PI6/PC6 |

## 状态阅读方法

`Missle_control.currentState`在`missile_control_loop()`中决定动作，在`missile_state_transition()`中决定何时跳转。只读其中之一会漏掉实际行为。

首轮主路径：

```text
INITIALIZE →（可经过STRENGTH / STRENGTH_STOP）→ SLIDE_PUSH
→ CHECK_POSITION → SLIDE_MAKE_WAY → SLIDE_CHECK_MAKE_WAY
→ SLIDE_LIMIT → LAUNCH_PREPARE → LAUNCH_COMPLETE
```

后续主路径：

```text
AGAIN_INITIALIZE → AGAIN_SLIDE_PUSH → AGAIN_CHECK_POSITION
→ AGAIN_SLIDE_MAKE_WAY → AGAIN_SLIDE_LIMIT → AGAIN_BACK
→ AGAIN_LOADING → AGAIN_PREPARING → AGAIN_LAUNCH_PREPARE
→ AGAIN_3508_BACK → AGAIN_LAUNCH_PREPARED → AGAIN_LAUNCH_COMPLETE
```

这不是保证所有转移都满足预期的操作说明：源码存在case贯穿、无实际装填等待、未使用状态等情况；调试应逐个查看实际条件，不直接运行整条流程来试接线。
