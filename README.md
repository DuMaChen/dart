# 飞镖架固件交接规格

这一套工程包含两份固件。RoboMaster 开发板 C 型（STM32F407IGHx）运行 STM32 HAL 和 FreeRTOS，负责飞镖架主控及串口转发。独立采集板（STM32F103C8T6 + ADS1220）采集 DYMH-103 应变传感器，把数据经 C 板转发给 VOFA+。

本文是两套固件的统一交接文档，包含当前架构、构建、接线、协议和已知验证结果。仓库中的源码版本以 Git 提交为准，板上固件版本以实测回读或烧录记录为准。

| 接手时要做的事 | 入口 |
|---|---|
| 确认交接材料齐全 | [工程位置与交接清单](#工程位置与交接清单) |
| 找 C 板任务、外设和驱动 | [C 板主控](#c-板主控) |
| 找 ADC 采集、标定和输出逻辑 | [压力采集板](#压力采集板) |
| 接线、理解串口数据、定位无波形 | [接线与 FireWater](#接线与-firewater) |
| 构建固件、确认当前验证状态 | [构建与维护](#构建与维护)、[验证记录与交接验收](#验证记录与交接验收) |

## 工程位置与交接清单

仓库根目录是 C 板原有的构建入口，采集板位于 [firmware/force_sensor/](firmware/force_sensor/) 并独立构建。每套固件都从各自包含 `CMakeLists.txt` 和 `.ioc` 的目录打开。

```text
dart/
├── README.md                     两套固件的交接文档
├── Src/、Inc/                    C 板外设初始化、中断和调度入口
├── application/、bsp/、components/
│                                 C 板应用、板级驱动、设备和算法
├── support/、usb_cdc/            C 板公用组件和 USB CDC 实现
├── Drivers/、Middlewares/、STM32_USB_Device_Library/
│                                 C 板第三方依赖
├── MDK-ARM/、cmake/               C 板 Keil 和 GCC 平台文件
├── chassis_task.ioc
├── CMakeLists.txt、CMakePresets.json
└── firmware/force_sensor/
    ├── Core/、Drivers/、cmake/     采集、HAL 和生成工程的构建清单
    ├── force_sensor.ioc
    └── CMakeLists.txt、CMakePresets.json
```

| 交接项 | 应随交接提供的内容 |
|---|---|
| C 板源码和工程 | 当前源码工作区、`chassis_task.ioc`、Keil 工程、HAL/CMSIS/FreeRTOS 源码及链接所需的库 |
| C 板 GCC 构建 | 根目录构建清单、`cmake/` 和 `Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/` |
| 压力采集板 | `firmware/force_sensor/` 的完整源码工程，包括 `Core/`、`Drivers/`、`cmake/`、构建清单、`force_sensor.ioc`、启动文件和链接脚本 |
| 硬件依据 | C 板手册、采集板原理图、DYMH-103 手册，以及接手实物的连接器针号和线束标记 |
| 实测记录 | 固件产物及构建版本、对应板卡、实际接线、采样日志和未完成的验证。若移交了预编译固件，应标注来自哪份源码及预设 |

C 板历史源码基线是 `733898c`，独立旧云台通道的移除记录在 `bc79dd0`。交付前用 `git status --short` 检查工作区。CLI 构建以工程清单和工具链为准。个人编辑器设置与本机构建输出由 [gitignore](.gitignore) 排除。

本次将板级文档、接口说明、调试记录、采集板说明和 GCC 移植要点归并到本文。共用代码集中在 `support/`，USB CDC 实现集中在 `usb_cdc/`。当前两套 C 板构建均未引用的旧外设输出和历史草稿从交接目录移除，已跟踪的旧稿可在早期提交中查阅。

## C 板主控

### 启动与任务

[main.c](Src/main.c) 初始化 HAL、时钟和外设，建立板级接口并读取 Flash 校准参数，然后调用 [MX_FREERTOS_Init](Src/freertos.c) 创建任务，最后启动调度器。部分外设已初始化，也需要沿任务入口或中断调用确认业务是否实际在运行。

| 当前创建的任务 | 优先级 | 主要输入和职责 |
|---|---|---|
| `missile_task` | High | 读取遥控、GPIO 限位和 CAN 反馈，维护主控状态和执行器输出 |
| `INS_task` | Realtime | 采集板载 BMI088，更新惯性测量及姿态数据，管理 IMU 温控 |
| `referee_usart_task` | Normal | 从 USART6 RX 的 DMA 缓冲接收裁判系统数据，经 FIFO、帧头与 CRC 处理更新裁判状态 |
| `usart1_telemetry_task` | BelowNormal | 建立压力采集消息缓冲、启用 USART1 RX 中断，将完整行从 USART6 TX 转发 |
| `led_RGB_flow_task` | Normal | 更新板载 RGB 指示灯 |
| `test_task` | Normal | 兼容原工程的板级测试入口，应用层实现读取错误表并更新蜂鸣器状态 |

`detect_task`、`calibrate_task`、`PC_vosion_task` 和 `Task_USB` 的创建语句已注释。启动时读 Flash 的校准初始化仍会执行。裁判系统已接入接收和解包路径，当前主控状态机未接入裁判状态互锁。现有电脑链路用于单向观测 FireWater 数据，上位机调参仍属于后续需求。

### 源码职责与归属

| 路径 | 读代码时重点看什么 |
|---|---|
| [Src/](Src/) 与 [Inc/](Inc/) | HAL、外设初始化、中断入口、时钟及 FreeRTOS 配置。入口依次看 `main.c`、`freertos.c`、`stm32f4xx_it.c` |
| [application/](application/) | 任务及协议解析。主控在 `missile_task.c/.h`，遥控在 `remote_control.c/.h`，CAN 反馈在 `CAN_receive.c/.h`，裁判协议在 `referee_usart_task.c`、`referee.c` 和 `protocol.h` |
| [bsp/boards/](bsp/boards/) | 板级驱动。串口在 `bsp_usart.c`，其中有采集数据组行、消息缓冲、USART6 转发以及裁判 RX DMA |
| [components/](components/) | 设备驱动、控制器、AHRS 和数学支持。构建引用的 `.lib` 是源码交接的依赖 |
| [Drivers/](Drivers/) 与 [Middlewares/](Middlewares/) | STM32F4 HAL/CMSIS、FreeRTOS、CMSIS-RTOS 封装和平台端口 |
| [support/](support/) 与 [usb_cdc/](usb_cdc/) | FIFO、CRC、内存支持与 USB CDC 实现。 [CMake 源列表](CMakeLists.txt) 和 [Keil 工程](MDK-ARM/chassis_task.uvprojx) 共用这两处代码 |

板级接口盘点可从下表开始。硬件标号、程序对象名和实物位置各有独立含义，机上通道绑定以实际线束及实测为准。

| 接口 | 源码现状 |
|---|---|
| CAN1 与 CAN2 | CAN1 用于主控下发。两路接收共用反馈回调和反馈对象数组，联调需要核对两条总线上的反馈 ID 是否重叠 |
| TIM1 与 GPIO | 两路 TIM1 PWM 已启动，三个限位由任务读取。实物绑定、方向与极性待联调复核 |
| USART3 | 遥控接收及解包。源码为 100000 波特、STM32 的 8 位字长、偶校验、1 停止位。启用偶校验时占用一位字长，实际遥控协议格式仍需实测 |
| USART1 RX | 接收压力采集板 FireWater 文本，按行交给转发任务 |
| USART6 RX / TX | RX 接收裁判系统帧，TX 转发采集板 FireWater 文本。两方向使用同一 USART 的波特率与帧配置 |
| USB FS CDC | 相关实现和库仍在源码树中，当前初始化和收发任务未启动 |

## 压力采集板

### 硬件与运行流程

采集板使用 STM32F103C8T6，外部晶振 8 MHz，系统时钟 72 MHz。DYMH-103（50 kg 规格）是应变电桥，输出差分毫伏信号。ADS1220 使用 `AIN0 − AIN1`、PGA 32 倍、外部 `REFP0/REFN0`、20 SPS 连续转换，启用 50 Hz 和 60 Hz 同时抑制。原理图中电桥激励和 ADC 参考取自同一路 5 V，数字逻辑为 3.3 V。 [ADS1220 数据手册](https://www.ti.com/lit/ds/symlink/ads1220.pdf)

| 硬件信号 | STM32F103 侧 | 配置 |
|---|---|---|
| ADS1220 SPI1 | PA5/SCK、PA6/MISO、PA7/MOSI、PA4/CS | Mode 1，8 位，MSB 先发，128 分频，约 562.5 kbit/s，CS 低有效 |
| ADS1220 DRDY | PB0 | 轮询低电平，检测到数据就绪时记录采样毫秒数 |
| 采集板 USART1 | PA9/TX、PA10/RX | 115200、8N1、无流控。现有应用从 TX 向 C 板发送 |

| 相对于采集板工程根目录 | 职责 |
|---|---|
| [Core/Src/main.c](firmware/force_sensor/Core/Src/main.c) | 初始化 GPIO、SPI1、USART1，然后执行 `ForceSensor_Init()` 和主循环中的 `ForceSensor_Process()` |
| [Core/Src/ads1220.c](firmware/force_sensor/Core/Src/ads1220.c) | 复位 ADC、写入并回读四个配置寄存器、启动转换，等待 DRDY 后读取有符号 24 位结果 |
| [Core/Src/force_sensor_app.c](firmware/force_sensor/Core/Src/force_sensor_app.c) | 管理采样序号、差分 mV 换算、标定后 kg/N 换算、FireWater 文本输出及故障重试 |
| [Core/Inc/force_sensor_config.h](firmware/force_sensor/Core/Inc/force_sensor_config.h) | 保存参考电压、零点、参考点计数、参考质量和标定开关 |
| [force_sensor.ioc](firmware/force_sensor/force_sensor.ioc)、[cmake/stm32cubemx/](firmware/force_sensor/cmake/stm32cubemx/) | 描述 CubeMX 外设和生成的构建依赖，自定义应用源文件由采集板根 `CMakeLists.txt` 引入 |

采集板先输出 `#` 启动信息，再初始化 ADS1220。配置回读失败时约每秒重试。采样函数最多等待 DRDY 约 300 ms，SPI 读取失败也走同一异常分支，收到 `ADC read/DRDY timeout` 时应同时检查 DRDY 和 SPI。满量程端点会产生 `ADC saturated`，该次读数占用序号但跳过 `d:` 输出。启动时保留原始零偏，便于识别预载与回零。

### 读数和标定

默认 `FORCE_CALIBRATION_ENABLED=0`，输出有符号 ADC 计数和差分 mV。毫伏按 `raw × FORCE_REFERENCE_MV ÷ (2²³ × 32)` 换算，参考电压默认按 5000 mV 计。要精确显示 mV，可填入实测的 ADC 外部参考电压。

需要在台架显示 N 时，先取稳定无载时的多帧平均作为 `FORCE_ZERO_RAW`，再用已知静态载荷取得 `FORCE_CAL_RAW` 和对应的 `FORCE_CAL_MASS_KG`。参考质量填写实际施加载荷，固件要求大于 0 kg 且不超过 50 kg，两个参考计数至少相差 1。启用标定并构建采集板固件后，额外输出静态等效质量 kg 和力 N，换算使用 `force_N = mass_kg × 9.80665`。改变传感器、增益或参考连接后应复核标定。当前 20 SPS 用于静态和慢变化观测。

## 接线与 FireWater

```text
DYMH-103 电桥 → ADS1220 → SPI1 → 采集板 STM32F103
  ↓ 采集板 USART1 TX（PA9）
C 板四针 UART2 → USART1 RX（PB7）
  ↓ 按换行组帧，经消息缓冲到转发任务
C 板 USART6 TX（PG14）→ 三针 UART1 → DAP 或 USB-TTL RXD → 电脑 / VOFA+
```

以下针号按连接器 **Pin 1** 和实物方向核对。C 板外壳丝印 `UART2` 对应 MCU 的 `USART1`，`UART1` 对应 MCU 的 `USART6`。USART6 RX（PG9）在三针口 3 脚，供裁判系统接收路径使用。 [DJI C 板用户手册，第 11 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20%E5%BC%80%E5%8F%91%E6%9D%BF%20C%20%E5%9E%8B%E7%94%A8%E6%88%B7%E6%89%8B%E5%86%8C.pdf#page=13)

| 链路 | 起点 | 终点 |
|---|---|---|
| 传感器激励 | 红 / 黑 | 采集板 `FORCE IN` 1 脚 +5 V / 2 脚 GND |
| 传感器差分信号 | 白 / 绿 | 采集板 `FORCE IN` 3 脚 SIG− / 4 脚 SIG+ |
| 采集数据 | 采集板 UART 1 脚 `RX_C`，实际为 PA9/TX | C 板四针 `UART2` 1 脚 PB7/RX |
| 两板地 | 采集板 UART 3 脚 GND | C 板四针 `UART2` 3 脚 GND |
| 电脑侧数据 | C 板三针 `UART1` 2 脚 PG14/TX | DAP 虚拟串口或 3.3 V USB-TTL 的 RXD |
| 电脑侧地 | C 板三针 `UART1` 1 脚 GND | DAP 或 USB-TTL 的 GND |

采集板 UART 4 脚接其 5 V 电源网络。若采集板独立供电，联调线束只连接信号和地，电脑适配器也只接 RXD 和 GND。每块板的实际供电及线序以移交的实物为准。

### 协议契约

两段 UART 均为 **115200、8N1、无流控**，ASCII 数字用英文逗号分隔。每行以换行符 LF 结束，采集数据前缀为 `d:`。启动和错误诊断使用 `#`，现有诊断行以 CRLF 结束。VOFA+ 选择对应 USB 串口和 **FireWater**，排查文本时可切到 **RawData**。 [FireWater 官方格式](https://www.vofa.plus/docs/learning/dataengines/firewater/)

| 模式 | 数据行字段顺序 |
|---|---|
| 默认 | `d:<raw>,<input_mV>,<sample_ms>,<seq>` |
| 启用力值标定 | `d:<raw>,<input_mV>,<mass_kg>,<force_N>,<sample_ms>,<seq>` |

- `sample_ms` 是采集板检测到 ADS1220 DRDY 低电平时的本地开机毫秒数。正常相邻采样相差约 50 ms，可用于估算采样间隔。C 板和电脑按各自时钟运行。
- `seq` 从 0 开始，每次成功读取 ADC 后递增。饱和读数被抑制、C 板转发丢行或电脑少收一行都可能造成序号缺口，定位时结合 `#` 诊断和各段抓帧。两个计数均为 32 位无符号数，会随采集板重启归零并在到达上限后回绕。
- C 板 ISR 按 LF 组行。符合 `d:` 或 `#` 前缀的完整行进入 FreeRTOS 消息缓冲，最长 128 字节（含 LF）。串口错误、超长行或缓冲满会丢弃该行。低优先级任务轮询 USART6 TX 原样发送。当前转发器只判断前缀和行边界，字段解析由电脑完成。

### 无波形时按链路排查

台架验证仅给测量与通信链路供电。C 板启动会初始化执行器输出，验收压力和串口时保持外部执行机构断开。

| 观察点 | 正常应看到什么 | 异常优先核对 |
|---|---|---|
| 采集板 PA9/TX，使用单独串口监听 | 启动时出现 `#`，随后约每秒 20 行 `d:` | 0 字节先查供电、晶振、串口线和共地。只有 `# ERROR` 时查 ADC 初始化、DRDY、SPI 或饱和诊断 |
| C 板 PB7/RX | 与采集板 TX 相同的行进入接收缓冲 | 核对四针 `UART2` 的针号、共地、接收任务和实际固件 |
| C 板 PG14/TX | 接收到的完整 `d:` 和 `#` 行从三针口发出 | 核对当前固件是否为 USART6 转发版，以及三针 `UART1` TX 的引脚和适配器 RXD |
| 电脑 USB 串口 | RawData 能看到完整文本，FireWater 能按字段出曲线 | 先确认设备已枚举且串口未被其他程序占用，再核对 115200、8N1、端口号与协议 |

## 构建与维护

### CMake 与 GCC

安装 CMake、Ninja 和 Arm GNU Toolchain，把工具链的 `bin/` 加入 `PATH`，确保能找到 `arm-none-eabi-gcc`、`arm-none-eabi-g++` 和 `arm-none-eabi-objcopy`。C 板的预设文件使用 schema 6，读取该预设需要 CMake 3.25 或更新版本。采集板的工程最低声明为 CMake 3.22。本次复验使用 CMake 4.4.2、Ninja 1.13.2、Arm GNU Toolchain 15.3.Rel1。

在仓库根目录构建 C 板。构建采集板前运行 `cd firmware/force_sensor`。预设名区分大小写，按需要选择 Debug 或 Release。表中路径相对于各自的工程根目录。

| 工程 | 配置预设 | 构建命令 | 默认产物 |
|---|---|---|---|
| C 板 | `cmake --preset debug` | `cmake --build --preset debug` | `build/debug/dart_task.{elf,hex,bin}` |
| C 板 | `cmake --preset release` | `cmake --build --preset release` | `build/release/dart_task.{elf,hex,bin}` |
| 采集板 | `cmake --preset Debug` | `cmake --build --preset Debug` | `build/Debug/force_sensor.{elf,hex,bin}` |
| 采集板 | `cmake --preset Release` | `cmake --build --preset Release` | `build/Release/force_sensor.{elf,hex,bin}` |

如果工程随附的 `CMakeCache.txt` 来自其他机器或路径，用 `-B` 指定一个新建目录。以下命令从采集板工程根目录运行。

```sh
cmake --preset Release -B build/handoff-release
cmake --build build/handoff-release
```

C 板使用相同方式时，预设写成小写 `release`。交付固件时核对目标芯片、输出目录和产物名。C 板 GCC 的产物名是 `dart_task`，旧构建目录可能同时留有 `chassis_task.hex`。

C 板 GCC 路径使用 GCC 专用启动文件、链接脚本和 FreeRTOS 移植端口，链接已有的 `AHRS.lib`。CMSIS-DSP 三角函数由 GCC 路径中的兼容源码提供。修改跨工具链调用时应核对结构体布局、浮点 ABI 和预编译库的接口。采集板构建启用了 `_printf_float`，用于 FireWater 浮点格式输出。若用 STM32Cube IDE 扩展打开采集板，工程根目录应选 `firmware/force_sensor/`。

### C 板 Keil 工程

使用 Keil MDK 打开 [chassis_task.uvprojx](MDK-ARM/chassis_task.uvprojx)，选择 Target `chassis_task` 和 Device `STM32F407IGHx`。该配置使用 **ARM Compiler 5** 和 RVDS FreeRTOS 端口，历史产物位于 `MDK-ARM/chassis_task/`。重建后以日志的 `Using Compiler`、报错计数及实际生成的 `.axf`、`.hex` 为准。项目的独立 GCC 路径见上一节。

### 修改归属

- 配置外设时同时核对 `.ioc`、板级初始化和实际调用者。C 板有额外手工配置，准备 CubeMX 重新生成时先对照差异。用户业务逻辑优先保存在 `USER CODE` 区或独立模块。
- 增删 C 板源文件时核对 CMake 源列表和 Keil 文件组。修改采集板自写应用时检查根 `CMakeLists.txt` 中的用户源文件区。
- Markdown 使用 UTF-8。部分原 C/H 文件以 GBK 或 CRLF 保存，编辑时保留文件原有编码和换行，避免只因转码让固件差异难以审查。
- 串口协议变更需同时核对采集板发送、C 板组行上限和 VOFA+ 通道定义。交接时把两份源码与对应产物一起标记版本。

## 验证记录与交接验收

### 证据表

| 动作 / 版本 | 当前证据 |
|---|---|
| 2026-11-27，C 板当前源码的独立 GCC 构建 | `debug`、`release` 均编译通过并生成 ELF、HEX、BIN，各有 23 条警告。Release 固件占用 FLASH 60,504 B、RAM 52,632 B |
| 2026-11-27，采集板当前源码的独立 GCC 构建 | `Debug`、`Release` 均编译通过并生成 ELF、HEX、BIN，均无警告。Release 固件占用 FLASH 22,344 B、RAM 2,560 B |
| 2026-10-23，旧 C 板基线的 Keil 重建 | Keil MDK 5.43a、ARM Compiler 5.06 update 6 build 750，0 错误、51 警告。该记录属于当时的源码，当前 USART6 转发版的 Keil 重建仍待复验 |
| 旧 C 板基线的主机模拟 | 模拟 HAL 覆盖了 CAN 反馈解码、通道独立性、报文打包和已移除通道对反馈的影响。结果限于主机模拟 |
| 2026-11-26，C 板旧转发版本的实测 | 通过 SWD 从 C 板 USART1 接收缓冲读到真实 FireWater 帧，例如 `d:-11206,-0.208728,258875,5139`，连续采样约 20 帧/秒。该次观察的发送口为旧版 PA9/TX，Mac 的虚拟串口未读到数据 |
| C 板当前 USART6 转发版本 | 源码、独立构建和模拟转发检查已通过。当前暂无新版固件烧录回读、三针口抓帧及 VOFA+ 实板出图记录 |

项目结构整理完成后，四个 GCC 预设均从新目录复建通过。两套 Release BIN 的 SHA-256 各自与整理前一致。Keil 的源文件路径和头文件搜索目录已核对，Windows 实际重建待复验。

### 交接时怎样确认链路跑通

1. 从交接包为两块板分别构建。保存构建预设、编译器版本、产物名和结果。对照项目名与芯片型号确认拿到的是对应板子的固件。
2. 使用上方的分段排查表。先在采集板 TX 记录完整 `d:` 帧及序号，再检查 C 板接收和三针口 TX。对同一段完整行，C 板两端的字段与数值应一致。
3. 在 VOFA+ 中确认默认 4 通道或标定后 6 通道顺序与协议相符，稳定采样时间间隔约 50 ms。施加和卸除静态测试载荷时，检查波形变化及回零。保存接线、实测时长、序号缺口和结果，供下一位接手人复核。

### 实物与维护待确认项

- 实物编号、程序通道和电调实际 ID 分别记录。机械记录给出的候选关系需要核对，本仓库的源码和构建结果不能单独确定实物方向、极性或连接方式。
- 源码侧还有遥控字长、限位输入电平、现场掉线与异常状态处置待测。接手人应补充对应硬件、当前固件版本、测试条件、观察结果和证据路径。
- 规划里的执行器数量及上位机功能应作为需求对照。当前源码启用的任务和接口以上文为准。
