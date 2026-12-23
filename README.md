# VisionCar 智能车控制

基于 NXP MIMXRT1064（Cortex-M7, 600MHz）的麦克纳姆四轮小车控制系统，具备视觉 + 编码器融合定位、A* 路径规划与 PID 运动控制能力。

## 硬件

- **MCU**: NXP MIMXRT1064DVL6A（Cortex-M7, 600MHz, 4MB Flash, 1MB SRAM）
- **底盘**: Mecanum 四轮 + 四路编码器
- **视觉**: OpenMV 摄像头（AprilTag 定位）
- **姿态**: IMU660RA
- **显示**: IPS200 车载调试屏 + 车载无线显示屏（供摄像头识别地图）
- **IDE**: IAR EWARM 9.40 / Keil MDK (ARMClang V6)

## 功能

- 视觉（AprilTag）与编码器融合定位
- 12×16 网格地图建模，像素 / 网格 / 米制坐标转换
- A* 路径规划（自由 / 正交 / 智能三种模式）
- 麦克纳姆轮全向运动，车身坐标系 PID 速度/位置闭环

## 目录结构

```
├── car/                 # 主板 MCU 工程
│   ├── code/            # 核心代码（控制、定位、路径规划、外设驱动）
│   ├── user/            # main.c / 中断服务
│   ├── libraries/       # 第三方库（见下方声明）
│   ├── iar/             # IAR 工程
│   └── mdk/             # Keil MDK 工程
├── camera/              # OpenMV 摄像头代码（MicroPython）
└── CLAUDE.md            # 项目开发文档
```

## 第三方库声明

`car/libraries/` 包含以下第三方代码，版权归各自作者所有，本仓库的 MIT 许可证**不覆盖**这些目录：

- `libraries/sdk/` — NXP MCUXpresso SDK
- `libraries/zf_common/`、`zf_driver/`、`zf_device/` — 逐飞科技（SeekFree）库

使用或再分发时，请遵守上述第三方库各自的许可条款。

## 许可证

本仓库自研代码以 [MIT License](LICENSE) 开源。第三方库见上节声明。
