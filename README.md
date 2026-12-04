# STM32 四自由度舵机机械臂

**软件版本：** V2.0 Final（当前代码快照；验收状态以本文及 `ACCEPTANCE_CHECKLIST.md` 为准）  
**主控：** STM32F103C8T6  
**工程：** STM32CubeIDE / CubeMX 生成工程 + CMake + Ninja

本项目以四路 SG90 舵机实现底座、肩、肘和夹爪控制，使用 MPU6050 获取姿态数据，通过 USB Device CDC 与实验室上位机交换二进制协议帧。任务书必做范围为 T0～T5a；Custom HID（T5b）为选做，本仓库当前未实现 HID 传输层。

> 代码实现、目标板构建、下载和量化实机验收是不同层级。本文不会把尚未完成的实测项目标记为通过。

## 1. 硬件与接线

| 功能 | MCU 引脚 / 外设 | 说明 |
|---|---|---|
| A1 右肩 | PA0 / TIM2_CH1 | SG90，1200～1900 μs |
| A2 底座 | PA1 / TIM2_CH2 | SG90，500～2500 μs |
| A3 左肩/肘轴 | PA2 / TIM2_CH3 | SG90，1500～1900 μs |
| A4 夹爪 | PA3 / TIM2_CH4 | SG90，900～1000 μs |
| MPU6050 SCL | PB6 / I2C1_SCL | I2C1，400 kHz |
| MPU6050 SDA | PB7 / I2C1_SDA | I2C1，400 kHz |
| USART1 TX/RX | PA9 / PA10 | 115200, 8N1；调试打印 |
| LED | PC13 | 500 ms 翻转，完整闪烁周期 1 Hz |
| 外接按键 | PB12 | 内部上拉；按键另一端接 GND；30 ms 软件消抖 |
| USB FS Device | PA11 / PA12 | CDC 虚拟串口 |

**供电原则：** 主控板由 USB 供电；四路舵机使用独立外部 5 V 电源。主控 GND 与舵机电源 GND 必须共地；不得从开发板 3.3 V/5 V 引脚给舵机供电。当前电源板标称 5 V/3 A，实际带载能力、开发板电源路径和 IO 电平兼容性仍需按实物复核，见 [供电与接口安全检查表](POWER_AND_INTERFACE_SAFETY.md)。

## 2. PWM 与运动控制

TIM2 计数时钟 1 MHz（PSC=71），ARR=19999，理论 PWM 频率 50 Hz、计数步进约 1 μs。四轴使用独立脉宽范围，不能将所有 SG90 一概设置为 500～2500 μs。

| 轴 | 最小脉宽 | 最大脉宽 | 软件参考回零 |
|---|---:|---:|---:|
| A1 | 1200 μs | 1900 μs | 1550 μs |
| A2 | 500 μs | 2500 μs | 1500 μs |
| A3 | 1500 μs | 1900 μs | 1700 μs |
| A4 | 900 μs | 1000 μs | 900 μs |

TIM3 配置为 200 Hz 运动调度。支持梯形速度规划和五次多项式 S 曲线；主循环依据统一起始时刻和运动时长计算四轴目标位置。200 Hz 实际无丢拍、轴间同步误差和重复定位精度仍须在目标板测量。

软件参考回零是输出预设 PWM 位置，不是由限位开关或编码器确认的物理回零。SG90 未接入位置反馈，状态帧中的 `q*_act` 是软件估算角度，不是真实舵机测量值。

## 3. MPU6050

I2C1 使用 PB6/PB7，代码配置 400 kHz；启动时探测 0x68/0x69 地址并检查 WHO_AM_I，执行 200 次静止陀螺仪零偏采样，读取加速度和角速度并计算静态 Pitch/Roll。基础识别、读取、校准和方向验证已有实测记录；拔 SDA 后 1 秒内安全停止、故障上报及重新接入恢复仍待整机验收。

## 4. USB CDC 协议 V1.0

帧格式：`A5 | TYPE | LENGTH | PAYLOAD | CRC8`。CRC8 多项式 0x07、初值 0x00、不反射、不异或；多字节字段小端序；角度为有符号 int16，单位 0.1°；载荷最大 32 字节。

| 类型 | 方向 | 载荷 | 说明 |
|---|---|---:|---|
| 0x10 | 设备→上位机 | 19 B | 状态帧；完整帧 23 B，50 ms 周期（20 Hz） |
| 0x20 | 上位机→设备 | 11 B | 四轴目标、duration、profile |
| 0x21 | 上位机→设备 | 1 B | 手动/自动/软件回零/清故障 |
| 0x22 | 上位机→设备 | 1 B | 急停 |
| 0x23 | 双向 | 1 B | 心跳序号原样回显 |
| 0x24 | 双向 | 2 B | 版本查询；设备返回 1.0 |

协议关节顺序为 q1 底座、q2 肩、q3 肘、q4 夹爪；固件映射为 q1→A2、q2→A1、q3→A3、q4→A4。状态位 bit0～bit5 按协议定义；bit6～bit7 保留并填 0。设备在 3 秒未收到目标帧或心跳时保持当前输出并置位 bit5。CDC 当前实现收发协议帧；Custom HID 未实现。

**兼容性边界：** 协议将 profile=0 定义为阶跃，但任务书 T2 禁止阶跃。当前固件将 profile=0 请求转换为 profile=1（梯形规划），不执行瞬时阶跃；profile=1 为梯形、profile=2 为 S 曲线。任务书 T3 要求的限位状态标志与协议 V1.0 的 status 字节定义存在缺口：bit6～bit7 明确保留，当前固件不擅自占用，须由考核方确认扩展方式。

## 5. 工具链与构建

已确认的本机版本：

- STM32CubeIDE：2.3.0
- STM32CubeF1：1.8.7
- ARM GNU Toolchain：14.3.1
- CMake：4.4.3
- Ninja：1.13.2
- C 标准：C17
- CubeMX：由 STM32CubeIDE 集成使用；独立 CubeMX 版本号未单独记录。

仓库包含 Debug、Release 两组 CMake configure/build presets。评审构建命令：

```bash
cmake --preset Release
cmake --build --preset Release
```

Debug 对应命令：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

截至 2026-12-05，本轮 STM32CubeIDE Debug Clean Build 通过（0 errors、0 warnings）；Release 配置构建日志通过（0 errors、0 warnings）。Release 可留存日志为增量构建；Clean 后 IDE 曾自动触发构建，但未单独留存该次完整日志。Release arm-none-eabi-size 输出 text=29,880 B、data=488 B、bss=7,384 B（Flash text+data=30,368 B，RAM data+bss=7,872 B）。CMakeLists.txt 已启用 `-Wall` 与 `-Wextra`。

## 6. 当前验收状态与交付索引

基础板级调试、A1～A3 可行性测试、MPU6050 基础测试、Debug Clean Build、Release 构建、Release 固件下载校验及启动观察已有记录；T1/T2 量化指标、T3 物理回零与限位状态上报、T4 拔线恢复、T5a 长时间稳定性及上位机完整联调尚未全部验收。

- [项目状态](PROJECT_STATUS.md)
- [任务书验收清单](ACCEPTANCE_CHECKLIST.md)
- [设计说明（含采购清单）](DESIGN_DESCRIPTION.md)
- [供电与接口安全检查表](POWER_AND_INTERFACE_SAFETY.md)
- [采购明细](PURCHASE_AND_COSTS.md)
- [最终 PWM 标定](FINAL_PWM_CALIBRATION.md)
- [AI 使用记录](AI.MD)
- [上下位机协议兼容说明](PROTOCOL_COMPATIBILITY.md)
- [演示与验收记录](DEMO_AND_ACCEPTANCE_RECORD.md)

演示视频链接：尚未提交；按考核方最终通知决定现场演示或视频提交。
