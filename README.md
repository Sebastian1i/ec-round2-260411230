# STM32 4-DOF Robotic Arm

**项目版本：V1.1（工程配置与文档整理阶段）**

基于 STM32F103C8T6 的四自由度舵机机械臂电控项目，采用 STM32 HAL、STM32CubeMX 和 CMake 工程。

> V1.1 是工程与文档整理版本，不代表任务书 T0～T5a 全部功能已经通过验收。

## 1. 硬件组成

| 硬件 | 型号或配置 |
|---|---|
| 主控 | STM32F103C8T6 |
| 姿态传感器 | MPU6050（GY-521） |
| 舵机 | SG90 9g × 4 |
| 调试器 | ST-Link V2 |
| 通信 | USB CDC |
| 舵机定时器 | TIM2 |

### 1.1 舵机接口

| 舵机 | STM32 引脚 | 定时器通道 | 用途 |
|---|---|---|---|
| A1 | PA0 | TIM2_CH1 | 底座旋转 |
| A2 | PA1 | TIM2_CH2 | 肩关节 |
| A3 | PA2 | TIM2_CH3 | 肘关节 |
| A4 | PA3 | TIM2_CH4 | 夹爪 |

TIM2 配置：定时器时钟 72 MHz，PSC=71，ARR=19999，计数频率 1 MHz，目标 PWM 频率 50 Hz。

注意：当前程序中的 PWM 启动调用处于关闭状态，四路舵机最终联调及 A4 安全行程尚未完成。

### 1.2 MPU6050 接口

| GY-521 | STM32 |
|---|---|
| VCC | 按模块供电要求连接 |
| GND | GND |
| SCL | I2C1_SCL |
| SDA | I2C1_SDA |
| AD0 | 默认地址配置 |

当前 I2C1 配置为 100 kHz，设备地址为 0x68。任务书要求 400 kHz，该项尚未达到要求。

### 1.3 调试与供电

- STM32 主控由 USB 供电。
- 舵机采用独立外部电源供电，控制信号需要与主控共地。
- ST-Link 使用 SWD 接口；接线应以实物开发板接口为准。
- 未确认供电关系前，不应将 ST-Link 供电输出与板载电源直接并接。

供电检查见 `POWER_AND_INTERFACE_SAFETY.md`。

参考原理图：`Hardware/original-schematic-STM32F103C8T6-Blue_Pill.pdf`。

该图为公开 Blue Pill 参考图，尚未确认与项目实物板完全一致，不代表实物板原厂图纸。

## 2. 软件开发环境

| 工具 | 版本 |
|---|---|
| STM32CubeIDE | 2.3.0 |
| STM32CubeMX | 6.19.0 |
| STM32CubeF1 | 1.8.7 |
| CMake | 4.4.3 |
| Ninja | 1.13.2 |
| GNU Arm Embedded Toolchain | 14.3.1 |
| VS Code | 1.143.1 |
| C 语言标准 | C17 |

## 3. 工程构建

工程使用 CMake Presets，提供 Debug 和 Release 配置。

Debug 构建：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

Release 构建：

```bash
cmake --preset Release
cmake --build --preset Release
```

构建依赖：CMake 3.22 或更高版本、Ninja、arm-none-eabi-gcc。

工程包含 `CMakePresets.json`、`cmake/gcc-arm-none-eabi.cmake`、`.clangd` 和 `.vscode/` 配置。CubeMX 生成的工具链文件应保持原样。

### 3.1 当前构建记录

| 配置 | 结果 | Flash | RAM |
|---|---|---:|---:|
| Debug | 构建成功 | 48308 B | 7360 B |
| Release | 构建成功 | 24964 B | 7360 B |

Release 构建存在 5 条来自 CubeMX 生成 USB 源文件的 unused parameter 警告。构建成功不代表硬件功能验收通过。

## 4. 软件模块

| 文件或模块 | 主要职责 |
|---|---|
| `main.c` | 系统初始化及主循环 |
| `servo_control.c/.h` | 舵机 PWM 控制接口 |
| `robot_control.c/.h` | 机械臂控制及运动管理 |
| `robot_protocol.c/.h` | 通信帧解析及 CRC8 |
| MPU6050 相关代码 | I2C 读取、陀螺仪零偏校准、姿态角计算 |
| USB_DEVICE | USB CDC 底层及数据收发 |

## 5. USB CDC 通信协议

当前协议采用二进制帧：

`帧头 + 指令类型 + 数据长度 + 数据载荷 + CRC8`

- 帧头：`0xA5`
- CRC8 多项式：`0x07`
- CRC8 初始值：`0x00`

当前代码定义的指令：

| 指令 | 功能 |
|---|---|
| `0x10` | 状态报告 |
| `0x20` | 四关节目标角度设置 |
| `0x21` | 控制模式及故障清除请求 |
| `0x22` | 急停 |
| `0x23` | 心跳通信 |
| `0x24` | 固件版本查询 |

状态报告周期配置为 50 ms（20 Hz），心跳超时阈值为 3000 ms。协议代码存在不代表所有指令均已完成上位机联调。

## 6. 当前开发状态

### 已完成并有实际验证的部分

- 主控板基础调试。
- A1、A2、A3 舵机独立可行性测试。
- MPU6050 I2C 设备识别及数据读取。
- 陀螺仪静止零偏校准。
- Pitch / Roll 姿态角计算及方向检查。
- 通信协议解析框架及 CRC8 代码。
- 软件运动插值框架。
- CMake Debug、Release 构建。
- VS Code 下 Debug、Release 构建任务。

### 尚未完成或尚未通过完整验收的部分

- 四路舵机最终联调及 A4 夹爪安全行程校准。
- 四轴零位、方向及软限位完整验证。
- 多轴同步插补指标及梯形/S 曲线验收。
- 自动回零实际动作。
- MPU6050 400 kHz 通信及任务书指标验收。
- I2C 故障安全态完整测试。
- USB CDC 连续上报及完整上位机联调。
- 整机综合运行测试。

## 7. 安全注意事项

当前版本不应视为已经完成整机安全验收的最终产品。未完成舵机行程标定前，不应执行全行程动作。接线、插拔和测量前应确认供电状态。

## 8. 项目文档

- [项目状态](PROJECT_STATUS.md)
- [AI 使用记录](AI.MD)
- [供电与接口安全检查表](POWER_AND_INTERFACE_SAFETY.md)
- [参考开发板原理图](Hardware/original-schematic-STM32F103C8T6-Blue_Pill.pdf)

## 9. 版本说明

V1.1：工程构建配置、开发环境说明及项目交付文档整理版本。

本版本不代表任务书全部必做功能已经完成。实际功能完成情况以代码、硬件测试记录和验收结果为准。