# 整体替换说明

## 替换前

1. 关闭 STM32CubeIDE 和 VS Code，确保没有程序正在写入工程。
2. 将电脑上的原工程目录 `D:\STM32\RobotArm_HAL\STM32_4DOF_RobotArm` 重命名为 `STM32_4DOF_RobotArm_backup_20261204`。
3. 不要删除备份目录。它保留你电脑上 ZIP 上传之后产生的任何本地变化。

## 替换

1. 解压本压缩包。
2. 将压缩包内的 `STM32_4DOF_RobotArm` 文件夹放到 `D:\STM32\RobotArm_HAL\`。
3. 确认新目录内存在 `.project`、`.cproject`、`.ioc`、`Core/`、`Drivers/`、`Middlewares/`、`USB_DEVICE/` 和 `CMakeLists.txt`。
4. 使用 STM32CubeIDE 打开新目录中的工程。

本包保留了 ZIP 上传时的 `.git` 历史和原始 `v1.1`、`v2.0-beta` 标签；新修改仍处于未提交工作区，不会自动推送到 GitHub。

## 重要限制

本包不是已通过目标板完整构建和实机验收的正式发布固件。当前执行环境没有 `arm-none-eabi-gcc`，本轮只完成主机侧 C 语法检查和协议解析冒烟测试。首次上板前仍需在本机 ARM GNU 工具链下构建，并对舵机保持保守供电和机械行程。

不要在未确认舵机安全行程时直接执行大角度运动；尤其不要扩大 A4 夹爪的 900～1000 μs 当前软件限制。
