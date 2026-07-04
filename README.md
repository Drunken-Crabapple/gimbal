# Gimbal

二维云台相关固件工程集合。

## 目录

- `QDrive-Software-master_usart/`：QD4310 电机驱动板固件，负责电机本体 FOC 控制，支持 CAN、USART3 二进制控制协议和 USB CDC shell 配置。
- `CAN_STM32F4/`：STM32F407 串口转 CAN 桥接工程，负责接收上位机串口命令，并转发为 QD4310 CAN 控制帧。

## 当前用途

电脑可以先通过 `CAN_STM32F4` 工程烧录的 F407 板发送串口命令，由 F407 转成 CAN 控制 QD4310 电机。QD4310 电机板运行 `QDrive-Software-master_usart` 工程中的固件。

## 备注

仓库只保留源码、工程配置、测试文件和必要文档；`build/`、`Output/` 等编译产物不纳入版本管理。
