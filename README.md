# AEAI 小车 — 地面站遥控系统

无人机方向嵌入式软件组终轮考核项目。以「地面小车 — 地面站」遥控系统为载体，实现 STM32 嵌入式开发、位姿数据采集与回传、上位机可视化与指令下发。

## 演示视频

见 [`docs/VIDEO_LINK.txt`](docs/VIDEO_LINK.txt)（视频文件或网盘链接）。

## 硬件清单

| 器件 | 型号 |
|---|---|
| 控制板 | STM32F103RCT6（工程目标兼容 C8） |
| 电机 | JGB520-333rpm（带霍尔编码器） |
| 驱动板 | L298N |
| 姿态传感器 | MPU6050 |
| 无线通信 | JDY-31 蓝牙串口模块（9600） |

## 已实现功能

| 考核要求 | 实现方式 |
|---|---|
| ① 直线行驶 δ < 1.0°/5m | MPU6050 陀螺仪 Z 轴积分航向 + `Nav.c` 航向纠偏差速（上电静止 2s 自动标定零偏） |
| ② 速度、转向、启停控制 | TIM3 PWM 驱动 L298N，TIM2/TIM4 正交编码器测速，双轮 PID 速度环 |
| ③ 结构化数据串口回传 | 自定义帧 `AA 55 LEN TYPE PAYLOAD SUM`，10Hz 遥测：位置、航向、左右轮速、运行状态、目标点 |
| ④ 图形化显示 + 点击下发 | `GroundStation/ground_station.html`：雷达画布显示位置/姿态/速度/轨迹；左键点击地图任意点下发前往指令，小车自动转向并到达 |

附加：手动方向键控制、失联 2s 自动停车、里程计清零、轨迹清空、缩放平移、跟随视图、无硬件模拟演示模式。

## 目录结构

```
Firmware/           STM32 标准库 Keil 工程（双击 Project.uvprojx 打开）
  ├─ User/          本项目固件源码：Motor / Encoder / MPU6050 / PID / Nav / Radio / Tick / main
  ├─ Start/         启动文件与 CMSIS
  ├─ Library/       STM32F10x 标准外设库
  ├─ System/        延时
  └─ README.md      接线表、协议表、调参说明
GroundStation/      地面站（单文件 HTML，Edge/Chrome 打开）
  ├─ ground_station.html
  └─ README.md      连接步骤与协议速查
docs/               验证视频或视频链接
```

## 快速开始

1. **固件**：用 Keil uVision5 打开 `Firmware/Project.uvprojx`，编译（0 Error 0 Warning）后下载到 STM32。上电后保持小车静止约 2 秒完成陀螺仪标定。
2. **硬件**：JDY-31 与电脑蓝牙配对，Windows 会生成「标准串行端口 COMx」。
3. **地面站**：用 Microsoft Edge 或 Chrome 打开 `GroundStation/ground_station.html`，点「连接串口」选择该 COM 口（9600）。
4. **操作**：左键点击雷达地图任意位置 → 小车前往该坐标；或按住方向按钮手动驾驶。无硬件可点「模拟演示」预览。

> 首次使用前请按 `Firmware/README.md` 实测修改 `Encoder.h` 的 `ENCODER_CPR` 与 `Nav.h` 的 `WHEEL_BASE_MM`，否则里程计会有误差。

## 通信协议（简）

帧：`AA 55 LEN TYPE PAYLOAD SUM`，小端，`SUM = (LEN + TYPE + PAYLOAD 各字节) & 0xFF`

- 遥测 `TYPE=0x01, LEN=16`：`seq, x(i16 cm), y(i16 cm), heading(i16 0.01°), speedL, speedR, mode, targetX, targetY`
- 指令：`0x10` 手动速度(vL,vR mm/s) · `0x11` 前往目标(x,y cm) · `0x12` 停车 · `0x13` 里程计清零

完整定义见 `Firmware/README.md` 与 `GroundStation/README.md`。

---

AEAI 具身智能部 · 无人机方向嵌入式软件组终轮考核 · 2026.12
