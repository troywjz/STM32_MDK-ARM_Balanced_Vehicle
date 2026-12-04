# STM32 两轮自平衡车 / STM32 Self-Balancing Robot

基于 STM32F103C8T6 的两轮自平衡小车，串级 PID 闭环控制，支持蓝牙遥控与超声波测距。
A two-wheel self-balancing robot built on STM32F103C8T6, with cascaded PID control, Bluetooth remote control and ultrasonic ranging.

[中文](#中文) · [English](#english)

---

## 演示 / Demo

![两轮自平衡车演示](demo.gif)

若动图未显示，可直接查看原始视频 [video.mp4](video.mp4)（7.7 秒，1280×720）。
If the animation does not load, open the original clip [video.mp4](video.mp4) (7.7 s, 1280×720).

---

## 中文

### 简介

小车通过 MPU6050 的 DMP 输出姿态角，配合双编码器测速，用**串级 PID**（速度环 → 直立环 → 转向环）计算出左右轮的 PWM 占空比，驱动两个直流电机维持直立平衡。控制周期不是靠定时器或 RTOS，而是直接使用 MPU6050 的 INT 引脚中断（100Hz）作为节拍。

### 功能

- 直立平衡：直立环 PD + 速度环 PI 串级控制
- 转向控制：转向环 PD，通过左右轮差速实现
- 蓝牙遥控：串口接收单字节指令，控制前进 / 后退 / 左转 / 右转 / 刹车
- 超声波避障：HC-SR04 实时测距（代码中避障逻辑已预留，默认注释）
- 状态显示：0.96" OLED 显示左右编码器读数、俯仰角、距离

### 硬件

| 器件 | 型号 / 说明 |
|---|---|
| 主控 | STM32F103C8T6（72MHz，LQFP48） |
| 姿态传感器 | MPU6050（软件 I2C） |
| 电机驱动 | TB6612FNG 双路 H 桥 |
| 电机 | 带霍尔编码器的直流减速电机 ×2 |
| 测距 | HC-SR04 超声波 |
| 显示 | 0.96" OLED（SSD1306，硬件 I2C1） |
| 通信 | HC-06 蓝牙串口模块 |
| 电源 | XT30 输入，MP1584 降压模块 12V → 5V |

### 引脚分配

| 引脚 | 功能 | 说明 |
|---|---|---|
| PA0 / PA1 | TIM2_CH1 / CH2 | 左编码器 A / B 相（编码器模式） |
| PA2 | EXTI2 | HC-SR04 ECHO，上升沿与下降沿均触发 |
| PA3 | GPIO 输出 | HC-SR04 TRIG，12μs 高电平触发 |
| PA8 | TIM1_CH1 | 右电机 PWM |
| PA11 | TIM1_CH4 | 左电机 PWM |
| PA13 / PA14 | SWDIO / SWCLK | 下载与调试 |
| PB3 | GPIO（软件 I2C SDA） | MPU6050 |
| PB4 | GPIO（软件 I2C SCL） | MPU6050 |
| PB5 | EXTI9_5 下降沿 | MPU6050 INT，控制周期触发源 |
| PB6 / PB7 | TIM4_CH1 / CH2 | 右编码器 A / B 相 |
| PB8 / PB9 | I2C1 SCL / SDA | OLED（地址 0x78） |
| PB10 / PB11 | USART3 TX / RX | 蓝牙模块，9600 8N1 |
| PB12 / PB13 | GPIO 输出 | 左电机方向 |
| PB14 / PB15 | GPIO 输出 | 右电机方向 |

> 电机 PWM 定时器 TIM1 的计数周期为 7199，因此占空比取值范围是 −7200 ~ +7200。

### 原理图

![电路原理图](docs/schematic.png)

嘉立创 EDA 绘制的 A4 单页原理图。电源经 XT30 接口（CN3）与 SS-12D10 拨动开关（SW1）进入，由 MP1584 模块（U1）将 12V 降到 5V 供各模块使用。

MCU 与各外设的网络标号与上表一致。两处细节：MPU6050（P1）只用 SCL / SDA / INT 三根线，`XDA` / `XCL` / `FSYNC` 悬空；TB6612 的 A 通道（PWMA / AIN1 / AIN2）接左轮，B 通道（PWMB / BIN1 / BIN2）接右轮。

### 控制流程

```
MPU6050 INT (PB5, 100Hz)
        │
        ▼
   Control()  ──> 读编码器增量 + DMP 姿态角 + 原始角速度
        │
        ├─> 速度环 PI：目标速度偏差 → 目标倾角修正量
        ├─> 直立环 PD：倾角偏差 + 角速度 → PWM 基值
        └─> 转向环 PD：目标转向 + Z 轴角速度 → 差速量
        │
        ▼
   Load(左, 右)  ──> PWM 占空比 + 方向引脚
```

对应代码：中断回调在 `Core/Src/sr04.c` 的 `HAL_GPIO_EXTI_Callback()`，控制主体在 `Core/Src/pid.c` 的 `Control()`。

### 蓝牙指令

| 字节 | 动作 |
|---|---|
| `0x00` | 刹车 |
| `0x01` | 前进 |
| `0x05` | 后退 |
| `0x03` | 右转 |
| `0x07` | 左转 |

### 编译与烧录

1. 用 Keil MDK-ARM V5 打开 `MDK-ARM/STM32_MDK-ARM.uvprojx`
2. F7 编译，ST-Link（SWD）下载
3. 如需修改引脚，用 STM32CubeMX 6.15 打开 `STM32_MDK-ARM.ioc`（固件包 FW_F1 V1.8.6）

### PID 调参步骤

代码中 `Core/Src/pid.c` 的五个参数**默认全部为 0**，必须先调参小车才能平衡。建议顺序：

1. 手扶小车前后倾倒，测出临界角度并取平均，赋给机械中值 `Med_Angle`
2. 给直立环（`Vertical_Kp` / `Vertical_Kd`）和速度环（`Velocity_Kp` / `Velocity_Ki`）各一个很小的值，确认极性（方向）正确
3. 调直立环 `Vertical_Kp`（回中速度）：从 100 起每次加 100，直到出现小幅高频回中摆动
4. 调直立环 `Vertical_Kd`（回中阻尼）：从 1 起每次加 1，直到出现高频抖动
5. 此时 Kp / Kd 处于临界值，两者同乘 0.6 留出余量，防止超调
6. 调速度环：`Velocity_Kp = 0.4`、`Velocity_Ki = 0.002` 起步，直到稳定；若始终向一个方向偏，回到第 1 步重新修正机械中值
7. 调转向环：`Turn_Kp = 10`、`Turn_Kd = Velocity_Kp` 起步

### 注意事项

- **用 CubeMX 重新生成代码后**，必须注释掉 `Core/Src/gpio.c` 末尾两行 `HAL_NVIC_SetPriority/EnableIRQ(EXTI9_5_IRQn)`。MPU6050 的 INT 中断只能在传感器初始化完成后使能，所以这段被移到 `main.c` 中 `MPU_Init()` 与 `mpu_dmp_init()` 之后执行。`gpio.c` 末尾已有注释提醒。
- 若 `mpu_dmp_init()` 返回 8（自检失败但传感器实际可用），注释掉 `MyCode/inv_mpu.c:2964-2965` 的 `run_self_test()`。
- MPU6050 按板子默认方向水平安装；若换方向，需修改 `MyCode/inv_mpu.c` 中的 `gyro_orientation` 矩阵，并同步调整直立环里使用的轴（当前用 `pitch` 与 `gyroy`）。

### 目录结构

```
Core/            CubeMX 生成的外设初始化（main / tim / i2c / usart / gpio）
Core/Src/pid.c   串级 PID 主体
Core/Src/motor.c 电机 PWM 与方向控制
Core/Src/encoder.c 编码器读数
Core/Src/sr04.c  超声波测距 + 外部中断回调总入口
Core/Src/oled.c  OLED 驱动
MyCode/          MPU6050 驱动（含 InvenSense DMP 库）
MDK-ARM/         Keil 工程
docs/            原理图等文档素材
STM32_MDK-ARM.ioc  CubeMX 工程文件
demo.gif         演示动图（README 内嵌）
video.mp4        演示视频原始片段
```

### 许可证

本项目代码采用 MIT 许可证，见 [LICENSE](LICENSE)。

但 `MyCode/` 下的 InvenSense 运动驱动（`inv_mpu*.c/h`、`dmpKey.h`、`dmpmap.h`）为第三方专有代码，**不适用 MIT**，详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

---

## English

### Overview

The robot reads attitude angles from the MPU6050's DMP and wheel speed from two quadrature encoders, then runs a **cascaded PID** loop (velocity → balance → steering) to compute left/right PWM duty cycles for two DC motors. The control period is not driven by a timer or RTOS — it uses the MPU6050 INT pin interrupt at 100Hz directly.

### Features

- Balance control: inner PD loop on tilt angle, outer PI loop on wheel speed
- Steering: PD loop driving a differential between the two wheels
- Bluetooth remote: single-byte commands over UART (forward / backward / left / right / brake)
- Ultrasonic ranging with HC-SR04 (obstacle-avoidance logic is present but commented out by default)
- 0.96" OLED showing encoder counts, pitch angle and distance

### Hardware

STM32F103C8T6 (72MHz) · MPU6050 · TB6612FNG dual H-bridge · 2× geared DC motor with Hall encoders · HC-SR04 · SSD1306 OLED · HC-06 Bluetooth module. Power comes from an XT30 connector through an MP1584 buck module (12V → 5V).

### Pinout

| Pin | Function | Notes |
|---|---|---|
| PA0 / PA1 | TIM2_CH1 / CH2 | Left encoder A / B (encoder mode) |
| PA2 | EXTI2 | HC-SR04 ECHO, both edges |
| PA3 | GPIO output | HC-SR04 TRIG, 12μs pulse |
| PA8 | TIM1_CH1 | Right motor PWM |
| PA11 | TIM1_CH4 | Left motor PWM |
| PA13 / PA14 | SWDIO / SWCLK | Debug |
| PB3 | GPIO (soft-I2C SDA) | MPU6050 |
| PB4 | GPIO (soft-I2C SCL) | MPU6050 |
| PB5 | EXTI9_5 falling | MPU6050 INT, control tick |
| PB6 / PB7 | TIM4_CH1 / CH2 | Right encoder A / B |
| PB8 / PB9 | I2C1 SCL / SDA | OLED (0x78) |
| PB10 / PB11 | USART3 TX / RX | Bluetooth, 9600 8N1 |
| PB12 / PB13 | GPIO output | Left motor direction |
| PB14 / PB15 | GPIO output | Right motor direction |

PWM range is −7200 to +7200 (TIM1 period = 7199).

### Schematic

![Schematic](docs/schematic.png)

Single A4 sheet drawn in LCEDA (JLC EDA). Power enters through an XT30 connector (CN3) and an SS-12D10 slide switch (SW1), then an MP1584 module (U1) drops 12V to 5V for the peripherals.

Net labels match the pinout table above. Two details worth noting: the MPU6050 (P1) uses only SCL, SDA and INT — `XDA`, `XCL` and `FSYNC` are left unconnected; on the TB6612, channel A (PWMA / AIN1 / AIN2) drives the left wheel and channel B (PWMB / BIN1 / BIN2) the right one.

### Control loop

`HAL_GPIO_EXTI_Callback()` in `Core/Src/sr04.c` dispatches the MPU6050 INT to `Control()` in `Core/Src/pid.c`, which reads encoder deltas, DMP attitude and raw gyro, then runs the three PID stages and calls `Load(left, right)`.

### Bluetooth commands

`0x00` brake · `0x01` forward · `0x05` backward · `0x03` turn right · `0x07` turn left

### Build and flash

Open `MDK-ARM/STM32_MDK-ARM.uvprojx` with Keil MDK-ARM V5, build with F7, flash over ST-Link (SWD). To change pin assignments, open `STM32_MDK-ARM.ioc` with STM32CubeMX 6.15 (firmware package FW_F1 V1.8.6).

### Tuning

All five PID gains in `Core/Src/pid.c` default to **0** — the robot will not balance until they are tuned:

1. Tilt the robot by hand to find the critical angle, average it, and assign to `Med_Angle`
2. Give the balance loop and velocity loop small gains, verify the sign (direction) is correct
3. Raise `Vertical_Kp` from 100 in steps of 100 until a small high-frequency oscillation appears
4. Raise `Vertical_Kd` from 1 in steps of 1 until it starts to buzz
5. Multiply both by 0.6 to leave headroom against overshoot
6. Tune the velocity loop starting from `Velocity_Kp = 0.4`, `Velocity_Ki = 0.002`; if it keeps drifting one way, redo step 1
7. Tune the steering loop starting from `Turn_Kp = 10`, `Turn_Kd = Velocity_Kp`

### Caveats

- After regenerating with CubeMX, comment out the last two `HAL_NVIC_SetPriority/EnableIRQ(EXTI9_5_IRQn)` lines in `Core/Src/gpio.c`. The MPU6050 INT must not be enabled until the sensor is initialised, so `main.c` enables it after init instead.
- If `mpu_dmp_init()` returns 8, comment out `run_self_test()` at `MyCode/inv_mpu.c:2964-2965`.
- The MPU6050 is assumed to be mounted flat in its default orientation. A different mounting requires editing the `gyro_orientation` matrix in `MyCode/inv_mpu.c` and the axis used by the balance loop.

### License

Project code is MIT licensed — see [LICENSE](LICENSE). The InvenSense motion driver under `MyCode/` is third-party proprietary code and is **not** covered by MIT; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
