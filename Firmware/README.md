# AEAI 嵌软终轮考核 — 小车固件（STM32F103RCT6 / 标准库 / Keil uVision5）

## 一、怎么打开

**双击 `Project.uvprojx` 就能用**（基于你桌面江协工程模板组装，已通过 Keil 编译验证：0 Error 0 Warning，固件大小 10.9KB）。

- 工程目标芯片暂设为 **STM32F103C8**（和你学习板一致）。如果你的车板是 **RCT6**，在 Keil 里 *Options for Target → Device* 改成 `STM32F103RC`，并把 `Start` 组里的 `startup_stm32f10x_md.s` 换成同目录下的 `startup_stm32f10x_hd.s` 即可，代码不用动。
- 下载固件：用你平时下程序的 ST-Link / J-Link 就行，工程配置和模板一致。

## 二、接线表

| 模块 | 引脚 | 说明 |
|---|---|---|
| L298N ENA | PA6 (TIM3_CH1) | 左电机 PWM |
| L298N IN1/IN2 | PB12 / PB13 | 左电机方向 |
| L298N ENB | PA7 (TIM3_CH2) | 右电机 PWM |
| L298N IN3/IN4 | PB14 / PB15 | 右电机方向 |
| 左编码器 A/B | PA0 / PA1 (TIM2) | 上拉输入 |
| 右编码器 A/B | PB6 / PB7 (TIM4) | 上拉输入 |
| JDY-31 TX→ | PA10 (USART1_RX) | 蓝牙接收 |
| JDY-31 RX← | PA9 (USART1_TX) | 蓝牙发送 |
| MPU6050 SCL/SDA | PB8 / PB9 | 软件 I2C，**务必接 3.3V** |
| 状态 LED | PC13 | 板载 LED |

供电：电池接 L298N 12V 档（7.4V 锂电亦可），L298N 5V 输出可给单片机供电；**共地**。
JDY-31 是 3.3V 电平，VCC 接 3.3V，波特率默认 9600（已和程序一致）。

## 三、通信协议（电脑 ↔ 小车，均为小端）

帧格式：`[0xAA][0x55][LEN][TYPE][PAYLOAD][SUM]`，`SUM = (LEN+TYPE+PAYLOAD各字节) & 0xFF`

**下行指令（电脑→小车）**

| TYPE | 含义 | PAYLOAD |
|---|---|---|
| 0x10 | 手动速度 | vL i16, vR i16（mm/s，带符号） |
| 0x11 | 前往目标 | x i16, y i16（cm） |
| 0x12 | 停车 | 无 |
| 0x13 | 里程计清零 | 无（当前位置设原点，航向归零） |

**上行遥测（小车→电脑，100ms 一帧，TYPE=0x01，LEN=16）**

`seq u8 | x i16(cm) | y i16(cm) | heading i16(0.01°) | speedL i16(mm/s) | speedR i16 | mode u8 | targetX i16 | targetY i16`

mode：0=待命 1=手动 2=转向对准 3=直行逼近 4=已到达

## 四、上电流程与调参

1. **上电后小车必须静止约 2 秒**（LED 慢闪期间陀螺仪在标定零偏），之后才能用。
2. 先测手动模式：发 `0x10` 指令让两轮各以 200 mm/s 前进，看是否跑偏。
3. 必改参数（在对应 `.h` 顶部）：
   - `Encoder.h`：`ENCODER_CPR`（编码器每圈计数，实测：把轮子转一圈看计数差值）、`WHEEL_DIAMETER_MM`
   - `Nav.h`：`WHEEL_BASE_MM`（两轮距）
   - 若车轮前进时编码器计数为负，在 `Encoder_GetDelta` 返回值加负号
4. 直线行驶靠 `Nav.c` 的 `HD_KP` 航向纠偏 + 陀螺仪积分，考核要求 δ<1.0°/5m，调 `HD_KP` 到直线不画弧为止；陀螺仪零偏已在上电时标定，但长时间仍会漂，**每次考核前重启小车即可**。
5. 速度环 PID 在 `Nav.c` 顶部 `SP_KP/SP_KI`，默认偏保守，速度超调大就调小 KI。

## 五、代码结构

| 文件 | 职责 |
|---|---|
| `main.c` | 主循环：10ms 控制 / 100ms 遥测 / 失联保护 / 状态灯 |
| `Motor.c` | L298N PWM + 方向（TIM3） |
| `Encoder.c` | TIM2/TIM4 正交编码器计数 → 速度/距离 |
| `MPU6050.c` | 软件 I2C 读陀螺仪 Z 轴，零偏标定 |
| `PID.c` | 通用 PID（速度环用） |
| `Nav.c` | 里程计 + 模式机（手动/前往目标）+ 航向纠偏 |
| `Radio.c` | 蓝牙串口协议：指令解析 + 遥测打包回传 |
| `Tick.c` | TIM1 毫秒时基（避开 SysTick，与模板 Delay 兼容） |
| `System/Delay.c` | 模板自带的忙等待延时（上电标定用） |

## 六、地面站

上级目录 `../AEAI_GroundStation/ground_station.html`：用 Edge/Chrome 双击打开，点「连接串口」选蓝牙配对生成的 COM 口即可。雷达画布显示位置/姿态/轨迹，**左键点击地图下发目标点**；无硬件时可点「模拟演示」先看效果。详见该目录 README。
