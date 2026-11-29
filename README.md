# TestGimbal

DreamChaser EC 云台台架的双轴云台**测试固件**，跑在 STM32F103C8T6（LQFP48，64 KiB Flash / 20 KiB RAM）上。
板子扮演协议从机：只接受**树莓派链路（Link.PI）**的 Fusai 运动协议 **v2.2** 命令，驱动两路 50 Hz 舵机，
并回报状态。仓库里同时带了 PC 侧的串口调试 GUI（`gimbal_gui.py`，见 [README_GUI.md](README_GUI.md)）。

这是台架测试工程，不是产品固件：舵机行程、角度限位、标定参数都是按当前台架实测的，换机器要重新量。

## 一览

| 项目 | 值 |
| --- | --- |
| MCU | STM32F103C8T6（Cortex-M3，72 MHz，HSE 8 MHz × 9） |
| RTOS | FreeRTOS + CMSIS-RTOS v2，任务与队列全部静态分配 |
| 主机链路 | USART1：PB6 = TX / PB7 = RX，115200 8N1；RX 用 DMA1_Channel5 循环 + IDLE 中断 |
| 舵机输出 | TIM1 CH1（PA8）= yaw，TIM1 CH2（PA9）= pitch；PSC 71 / ARR 19999 → 50 Hz，500–2500 µs |
| 协议 | Fusai v2.2，仅 PI 链路（`PROTO_LINK_COUNT = 1`） |
| 角度单位 | 0.01°；PAN −90.00°…+90.00°，TILT 0.00°…+90.00° |
| 构建 | CMake ≥ 3.22 + Ninja + `arm-none-eabi-gcc` |
| 调试 | OpenOCD + ST-Link（`.vscode/launch.json`，cortex-debug） |

## 目录

| 路径 | 说明 |
| --- | --- |
| `Core/Src/app/` | 应用层：任务创建（`app.c`）、命令分发（`command_router.c`）、运动运行时（`motion_runtime.c`）、遥测（`telemetry.c`）、发送队列（`tx_queue.c`） |
| `Core/Src/motion/` | 纯模型：云台运动学（`gimbal.c`）与单主运动仲裁（`motion_arbiter.c`），不依赖 HAL / FreeRTOS |
| `Core/Src/protocol/` | 帧编码（`protocol_codec.c`）、字节流解码状态机（`protocol_decoder.c`）、消息打包 |
| `Core/Src/driver/` | 舵机通道表与 PWM 输出（`servo.c`）、UART + DMA 接收（`uart_connection.c`） |
| `Core/Inc/app/app_config.h` | 全部可调参数：任务优先级/栈、队列深度、控制周期、超时、行程窗口、角度限位 |
| `Core/Src/main.c`、`Core/Src/freertos.c` | CubeMX 生成的时钟/外设初始化 |
| `Drivers/`、`Middlewares/` | STM32F1 HAL / CMSIS 与 FreeRTOS，CubeMX 生成，不手改 |
| `cmake/stm32cubemx/` | CubeMX 生成的构建脚本 |
| `sdk/` | Fusai 协议 Python SDK 副本，GUI 依赖它 |
| `gimbal_gui.py`、`selftest_gui.py`、`run_gui*.bat` | PC 侧调试 GUI 与无窗口自测 |
| `calib_*.csv` | GUI 误差校准导出的台架实测数据（文件名是采样时间戳） |
| `TestGimbal.ioc`、`.mxproject` | CubeMX 工程文件与上次生成记录 |

## 运行时

一个物理端点（PI 链路）对应一条收任务和一条发任务，再加三个周期任务，全部用 `xTaskCreateStatic` 建在 `.bss` 里：

| 任务 | 优先级 | 栈（word） | 职责 |
| --- | --- | --- | --- |
| `link_pi` | 5 | 512 | DMA/IDLE 唤醒后批量取字节，跑解码状态机，把完整帧送进命令队列；10 ms 超时兜底轮询，顺带重启异常停掉的 DMA |
| `command` | 4 | 320 | 从命令队列（深度 6）取帧执行，一次把突发排空；同时检查心跳超时并上报 |
| `pose` | 3 | 128 | 20 ms 控制周期：`Gimbal_Step()` 让实际位置逼近目标，再写舵机 PWM |
| `tx_pi` | 2 | 320 | 从发送队列（深度 4）取帧、编码、写 UART |
| `telemetry` | 1 | 192 | 1 s 周期 + 状态变化时上报 `GIMBAL_STATUS` |

启动路径：`main()` → CubeMX 外设初始化 → `StartDefaultTask` → `App_Init()` 创建上述任务 → 删除默认任务。

## 协议（PI 链路，v2.2）

### 帧格式

```
AA 55 | LEN | CMD | DATA... | CRC_L | CRC_H | 0D
```

- `LEN` = CMD + DATA 的字节数，1…242（即 DATA 最多 241 字节）；
- CRC16-Modbus：初值 `0xFFFF`，反射多项式 `0xA001`，覆盖 `LEN + CMD + DATA`，低字节在前放在帧尾；
- 转义：`LEN`/`CMD`/`DATA`/CRC 里出现的 `0xAA` 写成 `AA 00`，因此 `AA 55` 只可能是帧头。

### 命令

| 命令 | 值 | 说明 |
| --- | --- | --- |
| `SET_TARGET` | 0x01 | 绝对角度 (pan, tilt)，越限钳位后回 `ACK`，结果位带 `CLAMPED` |
| `SET_DELTA` | 0x02 | 相对增量 |
| `SET_TARGET_STREAM` | 0x05 | 最多 10 个路点，按序执行 |
| `SET_MODE` | 0x04 | 0 释放 / 1 跟踪 / 3 急停 / 4 机械臂（PI 链路拒绝） |
| `CUSTOM_MESSAGE` | 0x06 | 参考机上做 PI↔BT 透传；本板只有一条链路，接受后丢弃 |
| `HEARTBEAT` | 0x10 | 500 ms 超时 |

`SET_VELOCITY`(0x03，底盘)、`SET_ARM_ANGLES`(0x07)、`GET_ARM_POSITIONS`(0x08) 属于蓝牙链路，
在 PI 链路上会被 `ERROR(WRONG_LINK)` 拒绝；未定义的命令码回 `ERROR(UNKNOWN_CMD)`。

### 上报

| 帧 | 值 | 说明 |
| --- | --- | --- |
| `READY` | 0x80 | 上电广播；flags bit0 = `has_gimbal`。错过上电的客户端在第一次心跳时补发一次 |
| `GIMBAL_STATUS` | 0x81 | 实际角度、状态、owner、错误计数、flags |
| `ACK` | 0x82 | 结果位：`AT_TARGET` 0x01 / `CLAMPED` 0x02 / `ACCEPTED` 0x04 / `REJECTED` 0x08 |
| `NACK_BUSY` / `NACK_SEQ_LOST` | 0x84 / 0x85 | 运动权被占 / 序号断档 |
| `ERROR` | 0x86 | CRC 0x01 / FRAME 0x02 / STATE 0x03 / HEARTBEAT 0x04 / UNKNOWN_CMD 0x07 / WRONG_LINK 0x08 |
| `ACK_MOTION` | 0x83 | 协议保留，本固件只发 `ACK` |

### 运动与安全

- 目标按 `max_speed = 9000 LSB/s`（90°/s）逼近，到达容差 0.1°；只有 `SET_MODE(1)` 之后模型才跟踪目标。
- **从不松开舵机**：急停、心跳丢失、`SET_MODE(0)` 都只让模型停在原地，PWM 保持最后值——只有断电才松开。
- 心跳 500 ms 超时：冻结云台并发一帧 `ERROR(HEARTBEAT)`；急停会锁存，`SET_MODE(0)` 或 `(1)` 解除。
- `driver/servo.c` 每次写 PWM 都按 `app_config.h` 的行程窗口再钳一次，角度的软限位和舵机的硬行程是两道独立的闸。

## 构建

前置：`arm-none-eabi-gcc`（Cortex-M3）、CMake ≥ 3.22、Ninja。工具链文件是 `cmake/gcc-arm-none-eabi.cmake`，
要求 `arm-none-eabi-` 在 `PATH` 里。

```bash
cmake --preset Debug
cmake --build --preset Debug
```

产物在 `build/Debug/`：`TestGimbal.elf`、`.bin`、`.hex`，构建末尾打印 size。要体积就换 `Release` preset（`-Os`）。

### 烧录与调试

```bash
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
        -c "program build/Debug/TestGimbal.elf verify reset exit"
```

VS Code 里已经配好 `STM32F103 Debug (ST-Link)`（cortex-debug + OpenOCD，4 Hz live watch），直接 F5。

## PC 侧调试 GUI

GUI 扮演树莓派那一侧，只发云台指令，协议实现直接复用 `sdk/`。完整说明见 [README_GUI.md](README_GUI.md)。

```bat
run_gui.bat                        :: 连 COM7 / 115200
python gimbal_gui.py --port COM5   :: 换串口
python gimbal_gui.py --simulate    :: 没有板子也能点界面
python selftest_gui.py             :: 无窗口自测，内置模拟固件跑完整往返
```

## sdk/

Fusai 协议 v2.2 的宿主侧 Python SDK 副本（源自 `DreamChaser-EC-SDK-MMXTeam`）。`gimbal_gui.py` 会自动把它加进
`sys.path`；单独跑 SDK 测试：

```bash
cd sdk
uv sync
uv run pytest
```

## 说明

- `TestGimbal.ioc` 是 CubeMX 工程；`Drivers/`、`Middlewares/`、`cmake/stm32cubemx/` 和 `main.c` 的外设初始化部分是生成代码，
  手改会在下次生成时被覆盖——自己的代码放在 `USER CODE` 区或 `Core/Src/app|motion|protocol|driver|utils/` 下。
- 协议实现以 `Core/Src/protocol/` 为准；`app_config.h` 里的注释写的是每个数字的来历（为什么 512 字节环、为什么这个栈大小）。
