# STM32 PWM 驱动 SG90 舵机

STM32F103C8T6 裸机工程（CubeMX + HAL）。TIM2_CH1 输出 50 Hz PWM，让 SG90（180° 型）按 0° → 45° → 90° → 135° → 180° 依次转动、每点停留 1 秒，同时把「目标角度 / CCR / 脉宽」显示在 OLED 上并同步打印到串口。支持两个按键 ±15° 微调（进阶 A）。

这是南海鲨战队（RoboMaster2027）电控组招新培训的**第四次作业**。

演示视频：[`demo.mp4`](demo.mp4)（上电自动扫描 0→45→90→135→180，每点停 1 秒；按键 ±15°；OLED 与串口同步刷新）。

## 一、作业要求与实现位置

| 作业要求 | 实现位置 |
|---|---|
| PWM 驱动 SG90（180° 型） | `Core/Src/main.c` → `HAL_TIM_PWM_Start()`，TIM2_CH1 → PA0 |
| 0→45→90→135→180，每点停 1 s | `s_angle_table[5]` + `Servo_Process()` |
| OLED 显示目标角度 / CCR / 脉宽 | `Ui_Refresh()`，四行 `ANGLE / CCR / PULSE / MODE` |
| 串口打印同样的内容 | `Report_Process()`，`ANGLE=45,CCR=1000,PULSE=1000us` |
| 进阶 A：两键 ±15° | `Key_Process()`，PA11 加、PB0 减，按下即切手动模式 |

## 二、50 Hz 是怎么算出来的

| 参数 | 值 | 说明 |
|---|---|---|
| 定时器时钟 | 72 MHz | APB1 分频 ≠ 1 时，定时器时钟 = APB1 × 2 |
| PSC | 71 | 72 MHz ÷ (71+1) = 1 MHz → **1 个计数 = 1 µs** |
| ARR | 19999 | 0~19999 共 20000 个数 → 20 ms → **50 Hz** |
| CCR | 500 ~ 2500 | 高电平宽度 0.5 ~ 2.5 ms，对应 0° ~ 180° |

因为 1 个计数正好 1 µs，**CCR 的数字就是脉宽微秒数**，后面的角度换算不需要再乘除。

## 三、角度 → CCR 对照表

| 目标角度 | 实际输出 | CCR | 脉宽 |
|---|---|---|---|
| 0° | 2° | 522 | 522 µs |
| 45° | 45° | 1000 | 1000 µs |
| 90° | 90° | 1500 | 1500 µs |
| 135° | 135° | 2000 | 2000 µs |
| 180° | 178° | 2477 | 2477 µs |

0° 和 180° 各留 2° 余量（`SERVO_ANGLE_MIN/MAX = 2/178`），避免顶到机械限位后堵转——SG90 堵转电流接近 700 mA，长期堵转会烧齿轮。

## 四、硬件与接线

| 器件 | 引脚 | 说明 |
|---|---|---|
| SG90 橙线（信号） | **PA0** | 板上丝印 PA0 / WKUP，即 TIM2_CH1 |
| SG90 红线（电源） | **独立 5 V ≥ 1 A** | 绝不从板子取电 |
| SG90 棕线（地） | 独立电源 GND，**并与板 GND 相连** | 不共地会乱抖 |
| OLED SCL / SDA | **PB8 / PB9** | 四针 I²C SSD1306，软件模拟 |
| 按键 1（+15°） | **PA11 ↔ GND** | 内部上拉，按下为低 |
| 按键 2（−15°） | **PB0 ↔ GND** | 同上 |
| CH340 TX → 板 | **PA3**（USART2_RX） | 115200-8-N-1 |
| CH340 RX ← 板 | **PA2**（USART2_TX） | 交叉接 |

```
   独立 5V 电源（≥1A）
     +5V ──────────────────── SG90 红线
     GND ───┬──────────────── SG90 棕线
            │
  板 GND ───┘   ← 必须共地

  板 PA0 ─────────────────── SG90 橙线（50Hz PWM）
```

**三条铁律**：舵机独立供电；必须共地；同一时刻板子只有一个 3.3 V 来源（ST-LINK 的 3.3 V 与外部电源不要同时接）。

> 本仓库的演示视频里，舵机是由**板载 5 V** 供电的：手头的 12 V 转 5 V 电源模块实测输出不是 5 V（疑似 12 V 直通配电板），为避免烧舵机临时改用板载 5 V。舵机空载电流约 100~200 mA，短时演示可用；**正式使用仍应按上表接独立 5 V，并先量输出电压再插舵机**。

## 五、代码逻辑

```
角度(0~180)
   ↓ Angle_To_Ccr()：限幅 2~178，500 + angle×2000/180
CCR(522~2477)
   ↓ Servo_Apply()：__HAL_TIM_SET_COMPARE(TIM2, CH1, ccr)
TIM2->CCR1 寄存器
   ↓ 硬件比较（CNT < CCR 输出高，否则低）
PA0：20 ms 周期、高电平 = CCR 微秒的方波
   ↓
SG90 按高电平宽度转到对应角度
```

| 函数 | 职责 |
|---|---|
| `Angle_To_Ccr` | 角度 → CCR，含两端 2° 限幅 |
| `Servo_Apply` | 只把 ccr 写进比较寄存器 |
| `Servo_SetAngle` | 改状态 + 换算 + 写寄存器 + 置脏标记 |
| `Servo_Process` | 每 1 s 推进到表里下一个点（`tick_base += 1000` 防漂移） |
| `Key_Process` | 轮询 PA11/PB0，±15°，按下即 `s_auto = 0` |
| `Report_Process` | 脏标记 + 查 `gState` 空闲后 `HAL_UART_Transmit_IT` |
| `Ui_Process` / `Ui_Refresh` | 脏标记触发，只覆盖变化的四行，不清屏 |

主循环顺序：`Key_Process → Servo_Process → Report_Process → Ui_Process`（先改状态，再刷新外设）。

## 六、串口输出

```
ANGLE=0,CCR=522,PULSE=522us
ANGLE=45,CCR=1000,PULSE=1000us
ANGLE=90,CCR=1500,PULSE=1500us
ANGLE=135,CCR=2000,PULSE=2000us
ANGLE=180,CCR=2477,PULSE=2477us
```

仅状态变化时发送，不刷屏。

## 七、工程结构

```
Fourth_work/
├── Core/
│   ├── Inc/        CubeMX 头文件 + OLED.h / OLED_Font.h
│   ├── Src/
│   │   ├── main.c  ★ 舵机逻辑（换算、扫描、按键、上报、显示）
│   │   ├── tim.c   TIM2：PSC=71 / ARR=19999 / PWM1 / CH1
│   │   ├── OLED.c  SSD1306 驱动（软件 I²C，PB8/PB9）
│   │   └── gpio.c / usart.c / dma.c / stm32f1xx_it.c   CubeMX 生成
│   └── Startup/    启动汇编与向量表
├── Drivers/        STM32F1 HAL 与 CMSIS
├── Fourth_work.ioc CubeMX 工程文件
├── CMakeLists.txt
└── STM32F103C8TX_FLASH.ld
```

## 八、构建与烧录

```bash
# 烧录（elf 路径用正斜杠，-c 按 TCL 解析会吞掉反斜杠）
openocd -f D:/STM32_CFG/stm32f1.cfg \
  -c "program D:/Clion_Project/STM32/Bare_Metal/STM32F103C8T6/Fourth_work/cmake-build-debug/Fourth_work.elf verify reset exit"
```

输出 `** Programming Finished **` / `** Verified OK **` 即成功。

## 九、验证步骤（先不接舵机）

只接 OLED + CH340，上电应看到：

```
ANGLE: 000
CCR:   522
PULSE: 522us
MODE:  AUTO
```

串口每秒一行，五组数值与第三节的对照表一致。**这五组对上了，说明角度换算、定时、屏幕、串口四条链路都是通的**，剩下只有 PA0 到舵机那一根线的问题。

接上舵机后应看到 0→45→90→135→180 依次转、每点停 1 秒；按 PA11 加 15°、按 PB0 减 15°，`MODE` 变为 `MANU`，自动扫描停止。

## 十、开发环境

| 项目 | 版本 |
|---|---|
| MCU | STM32F103C8T6（64 KB Flash / 20 KB RAM） |
| 配置工具 | STM32CubeMX 6.15.0 |
| 编译器 | arm-none-eabi-gcc 10.3.1 |
| HAL | STM32F1xx HAL Driver |
| IDE | CLion 2026.2.2 |
| 烧录 | OpenOCD 0.12.0 + ST-LINK V2 |
| 资源占用 | FLASH 42.7 KB / 65%，RAM 4.5 KB / 21.6% |

## 十一、已知限制

- 角度切换是「阶跃」而非渐变，舵机会有小幅抖动；做平滑需每隔 10 ms 微调 CCR。
- 按键用轮询而非中断：PB0 的 EXTI0 在 CubeMX 中未开启 NVIC，轮询在主循环中零成本且不必重配工程。
- PWM 频率固定 50 Hz（SG90 规格），改频率会改变脉宽-角度对应关系。
