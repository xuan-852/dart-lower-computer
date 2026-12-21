# dart-lower-computer · 飞镖发射架下位机固件

面向 RoboMaster 飞镖发射架的 **STM32F103C6T6**（LQFP48，32 KB Flash / 10 KB SRAM）Classic CAN 2.0A（1 Mbit/s）下位机固件，兼容上位机 **RMCS** 原有 `0x301 / 0x302` 8 字节协议，并将板载剩余外设封装为**默认静默、按需订阅**的通用 CAN 扩展接口。

> **当前状态**：已完成主机单元测试、Keil / EIDE 双工具链 AC6 编译，以及 **HSI 64 MHz 临时时钟下的实板双向 CAN 联调**（零总线错误）。由于实板外部 8 MHz 晶振 `X1` 尚未起振，当前仓库暂默认 `FW_USE_HSI = 1`；补焊 `X1` 后请切回 `0`（HSE 72 MHz）用于正式比赛。

- [完整外设分配、CAN 协议与硬件核对单](C6T6_外设分配与CAN协议.md)
- [单页接线与 CAN 速查 PDF](output/pdf/C6T6_接线与CAN速查.pdf)
- [板级硬件工程（EasyEDA Pro）](板级文件/Board_1.epro2) *(注：原理图标注 U31 为 C8T6，实物为 C6T6)*

---

## 核心功能与引脚分配

| 模块 | 板端接口 | MCU 引脚 / 外设 | 说明 |
|---|---|---|---|
| 主舵机 PWM1 | H7.1（GND：H9.1） | PA0 / `TIM2_CH1` | 50 Hz，`0x301` B2–3；上电/禁止/超时强制锁定 `2060 µs`（待机构标定） |
| 辅助舵机 PWM2 | H7.2 | PA1 / `TIM2_CH2` | 50 Hz，`0x301` B4–5；`0` 关闭，非零钳位 `500–2500 µs` |
| 扩展 PWM3–8 | H7.3、H4.1–3、H1.1–2 | PA2/3/6/7、PB0/1（`TIM2/3`） | 50 Hz，`0x303 / 0x304`；各路独立使能，同定时器共周期 |
| 微动开关 DI1–5 | H10.1–5（GND：H10.8） | PB14/15/6/13/7 | 内部上拉，低电平按下报 `1`；1 ms 采样、3 ms 稳定消抖、跳变立即加发 |
| 可切换 IO A / B | H10.6 / H10.7 | PA4 / PA5（`ADC1_IN4/5`） | 可配高阻 / 上拉输入 / 推挽高低 / 12 位 ADC；上电高阻 |
| CAN 通信 | CN1（1=`CAN_L`, 2=`CAN_H`） | PB8 RX / PB9 TX（重映射 10） | U32 `TJA1044GTK/3Z`，Classic CAN 2.0A，1 Mbit/s，DLC=8 |
| 串口透传 | CN2（1=GND, 2=TX, 3=RX） | PA9 / PA10（`USART1`） | 115200 8N1，中断收发，6 B/片、5 ms 凑帧，每方向限速 100 帧/s |
| 用户指示灯 LED1 | 板载 LED1 | PA8 | 由 `0x305` B3 bit0 控制 |
| 受控供电 PO1–3 | H2 / H5 / H8 | PC15 / PC14 / PC13 | **默认 `FW_PO_MASK = 0` 全高阻**；PO3 永久排除远程写入 |
| 下载调试 | U33（SWD 4 针） | PA13 / PA14 / GND / 3.3V | J-Link SWD（禁用全 JTAG；无 NRST 引脚） |

C6T6 的 USB 与 CAN 共用专用 SRAM，启用 CAN 时禁用 USB 数据功能；`I²C1 / SPI1 / USART2` 与微动或 PWM 复用冲突，v1 不同时开放。

---

## CAN 协议速览

默认节点号 `FW_NODE_ID = 0`；多板部署时只需设置不同节点号（`0–15`），实际 ID = 下表 ID + `0x10 × n`。多字节整数为**小端无符号**。

| ID | 方向 | 用途 | 频率 |
|---|---|---|---|
| `0x301` | 下行 | 全局使能、PWM1 使能与目标脉宽、PWM2 脉宽 | 必选，50–100 Hz |
| `0x302` | 上行 | DI1–5 位图、超时位、序号回显、心跳、PWM1 生效脉宽 | 必选，100 Hz + 跳变加发 |
| `0x303` / `0x304` | 下行 | PWM3–5 / PWM6–8 | 可选，建议 50 Hz |
| `0x305` | 下行 | A/B 模式与输出、LED1、PO1–2 远程请求 | 可选，建议 20 Hz |
| `0x306` / `0x307` | 上行 | 扩展状态回显 / A、B 原始 12 位 ADC | 订阅后 20 Hz |
| `0x308` / `0x309` | 下行 / 上行 | USART1 低速透传（1–6 字节/帧） | 按需 / 订阅后按需（≤100 帧/s） |
| `0x30A` / `0x30B` | 下行 / 上行 | 能力查询与订阅（每 500 ms 续订，1000 ms 过期） | 按需 |

### 关键安全语义

- **锁定优先于卸力**：上电、连续 `300 ms` 未收到合法 `0x301`、或收到禁止帧（`B0 = 0x00 / 0x02`），均强制 `PWM1 = FW_LOCK_US`（默认 `2060 µs`）、`PWM2–8 = 0`、清空扩展输出与 UART 发送队列。
- **超时锁存**：禁止帧**不会**清除已置位的超时标志，仅新的合法使能帧可解锁；只有 `0x301` 刷新全局计时（重复合法帧也会刷新，上游数据源冻结时 RMCS 需主动停发或清使能位）。
- **独立超时与防重放**：`0x303 / 0x304 / 0x305` 各自独立 `300 ms` 超时；CAN 接收超过 `10 ms` 的旧帧丢弃，发送队列与硬件邮箱超过 `20 ms` 的旧帧淘汰并终止重发。
- **供电双重保护**：`protocol.c` 与 `io.c` 均排除 `PO3` 远程控制；打开 `FW_PO_MASK` 时编译期强制要求定义 `FW_PO_ACTIVE_LOW_MASK`，且 PC13–15 仅使用开漏模式。
- **软件保护边界**：未启用独立硬件看门狗（`IWDG`），超时保护依赖主循环与正常供电；无专用电源电压采样，`0x302` 的电压和欠压字段固定为 `0`。

完整字节布局与验收样例见 [C6T6_外设分配与CAN协议.md](C6T6_外设分配与CAN协议.md)。

---

## 实板联调进展与排查记录

### 已验证（2026-12-21）

- **芯片核验**：J-Link SWD 读取 `DBGMCU_IDCODE = 0x10006412`（低密度 STM32F10x）、Flash 容量寄存器 `0x0020`（**32 KB**），确认为真 `STM32F103C6T6`；烧录校验 `16,664 B` 全部通过。
- **运行态核验（`FW_USE_HSI = 1`）**：`SystemCoreClock = 64 MHz`、`TIM2/3` 为 `50 Hz / 1 µs`、`PWM1` 初始生效 `2060 µs`、`PO1–3` 为 `ANALOG` 高阻、`DI1–5` 上拉读高、`USART1 BRR = 0x022C`（115,108 bps）。
- **双向 1 Mbit/s CAN 闭环（C 板 ↔ C6T6）**：间隔 `2.201 s` 抓帧实测：
  - `CAN1->ESR = 0x00000000`（`TEC=0, REC=0, LEC=0, BOFF=0`，零总线错误）
  - 接收 `111` 帧 `0x301`（`50 Hz`，`seq_ack: 0xED → 0x5C`，零丢帧）
  - 发送 `220` 帧 `0x302`（`100 Hz`，`heartbeat: 0x28 → 0x04`），`enabled=1, timed_out=0`
  - `TIM2->CCR1` 与 `active[0]` 正确跟随上位机在 `2060 µs ↔ 1900 µs` 间切换。

### 踩坑记录（复现给硬件 / 联调同学）

1. **`X1`（8 MHz 外部晶振）未起振**：HSE 模式下启动 `100 ms` 后 `HSERDY = 0`，停在 `SystemClock_Config()` 内联的 `Error_Handler()`。补焊 `X1` 与 `C23 / C24`（12 pF）后，需将 `FW_USE_HSI` 切回 `0`。
2. **`U32.8`（TJA1044 `STB`）悬空导致待机**：原理图/PCB 中 `U32.8` 与 `R32.1` 未连线，内部上拉使芯片进入 Standby，`CAN1->ESR` 持续报 `LEC = 5`（显性位错误）并循环 Bus-Off。当前台架已将 `U32.8` 飞线接地，后续改版/焊接需固化。
3. **只接 J-Link 3.3 V 时 `U32.VCC` 仅 `2.7 V`**：供电链为 `XT30 (VIN) → U11 (RY8411, +5V) → U10 (HR1117V-3.3, 3.3V)`。仅用 J-Link 供 3.3 V 时，电流经 `U10` 体二极管倒灌至 `+5V`（`3.3 − 0.6 ≈ 2.7 V`），触发 TJA1044 欠压待机阈值（`Vuvd(stb)(CC)` 典型 `4.0 V`，无视 `STB = GND`）。**必须给 `+5V` 正常供电**（`U32.3 VCC` 达 `4.75–5.25 V`），且不要同时接入 USB 5 V 与 XT30 24 V（`R43` 0 Ω 跨接 `VOUT` 与 `+5V`）。

### 待验证项

- [ ] H7.1（PA0）示波器 / 逻辑分析仪波形核对与空载舵机动作测试
- [ ] H10.1–5 微动逐路短接 GND，核对上位机边沿跳变日志
- [ ] 停发 `0x301` 验证 `300 ms` 超时置位及自动回锁 `2060 µs`
- [ ] 扩展帧 `0x303–0x30B`（PWM3–8、A/B GPIO 与 ADC、LED1、USART1 透传、订阅续订）实板测试
- [ ] 补焊 `X1` + `C23/C24`，切换 `FW_USE_HSI = 0`（HSE 72 MHz）并做全温区 CAN 稳定性验证
- [ ] 完成硬件核对单：`U32.8 STB` 固化、`R8`（标 `50 Ω`）终端电阻、`R43` 装配与 `VOUT` 确认、`PO1–3` 驱动极性与电压

---

## 软件架构

```text
├── App/
│   ├── fw_port.h        # 节点号 FW_NODE_ID、锁定脉宽 FW_LOCK_US、FW_USE_HSI、FW_PO_MASK 及抽象接口
│   ├── firmware.c/.h    # 单前台拥有者调度：1 ms 采样、CAN 启动失败 500 ms 重试、逐帧 commit
│   └── protocol.c/.h    # 零 HAL 依赖的纯 C99 状态机（校验、消抖、超时、上报、订阅、限速）
├── Bsp/
│   ├── can_bus.c/.h     # 3 组 32 位 IDLIST 精确过滤、FIFO0 中断收帧、0x302 优先队列、过期丢帧
│   ├── pwm.c/.h         # TIM2/3 共 8 路 PWM，无毛刺启动、UDIS 原子更新、UIF 追踪实际生效脉宽
│   ├── io.c/.h          # H10 快照、A/B 模式切换、非阻塞交替 ADC、LED1、PO 开漏与编译期保护
│   └── serial.c/.h      # USART1 中断收发、6 B/5 ms 凑片、禁用即丢弃待发队列
├── Core/                # STM32CubeMX 生成代码（业务仅挂载在 main.c 的 USER CODE 入口）
├── MDK-ARM/             # Keil µVision 5 工程与启动文件
├── Tests/               # 主机端 hal_stub 单元测试（protocol / can_bus / firmware）
├── tools/test.ps1       # 一键主机测试脚本
├── 板级文件/            # EasyEDA Pro 硬件工程
├── C6T6_外设分配与CAN协议.md
└── output/pdf/          # 单页接线与 CAN 速查 PDF
```

---

## 时钟模式开关（`FW_USE_HSI`）

在 [App/fw_port.h](App/fw_port.h) 中切换 `FW_USE_HSI`（同步作用于 [Core/Src/main.c](Core/Src/main.c)）：

| 配置 | 系统时钟 | `TIM2/3` 预分频 | `CAN1`（1 Mbit/s）时序 | 适用场景 |
|---|---|---|---|---|
| `FW_USE_HSI = 1`（当前） | `HSI/2 × 16 = 64 MHz`（`PCLK1 = 32 MHz`） | `63`（1 µs/格） | `Prescaler=2, BS1=11, BS2=4, SJW=4`（16 TQ，采样点 75%） | 无 `X1` 时临时台架调试 |
| `FW_USE_HSI = 0`（正式） | `HSE 8 MHz × 9 = 72 MHz`（`PCLK1 = 36 MHz`） | `71`（1 µs/格） | `Prescaler=2, BS1=14, BS2=3, SJW=1`（18 TQ，采样点 83.3%） | 已焊接 `X1`，正式上车与比赛 |

> HSI 出厂常温精度约 ±1%，全温区漂移可能超出 1 Mbit/s CAN 容差，**仅用于常温台架验证**。另外 `#if FW_USE_HSI` 块位于 CubeMX 生成区域内，重新生成 `.ioc` 后请注意保留或先切回 `FW_USE_HSI = 0`。

---

## 构建、烧录与测试

### 工具链（本机已验证）

| 项目 | 配置 |
|---|---|
| 目标芯片 | `STM32F103C6T6`（`STM32F103x6`，`0x08000000` 启动） |
| CubeMX / HAL | STM32CubeMX 6.18.1，STM32Cube FW_F1 V1.8.7 |
| Keil | µVision 5.26.2，Arm Compiler 6.10.1，DFP 2.3.0，CMSIS 5.4.0 |
| EIDE | 3.27.2，AC6，`unify_builder` 3.11.1；两套工程共用同一份源文件（C99、`-Os`、MicroLIB） |
| 链接统计 | Flash `16,656 B`（50.8%），RAM `2,720 B`（26.6%），BIN `16,664 B` |

### 常用操作

- **VS Code / EIDE**：打开 [dart_down.code-workspace](dart_down.code-workspace)，选中目标 `dart_down`，按 `Ctrl+Shift+B` 编译（输出至 `build/dart_down/`）；按 `F5` 可通过 J-Link + Cortex-Debug 附加调试。
- **Keil MDK**：打开 [MDK-ARM/dart_down.uvprojx](MDK-ARM/dart_down.uvprojx)，按 `F7` 编译（输出至 `MDK-ARM/dart_down/`）。
- **主机单元测试**（需 GCC，可用 `-Compiler` 指定路径）：
  ```powershell
  ./tools/test.ps1
  ```
  覆盖 7 组协议测试、CAN 过滤/队列/超时/优先级测试，以及调度器联调测试（`-std=c99 -Wall -Wextra -Wpedantic -Wconversion -Werror`）。

### 首次台架检查要点

1. 确认 **`U32.8 (STB)` 已接地**且 **`U32.3 (VCC)` 为 4.75–5.25 V**；避免同时接入 USB 5 V 与 XT30 24 V；确保 CN1 与上位机节点**共地**。
2. 未确认供电极性与电压前保持 `FW_PO_MASK = 0`，先在空载条件下测试 `H7.1 / H9.1`。
3. 监听 CAN `0x302`（100 Hz），上电 300 ms 无 `0x301` 时 `B1 bit0` 置 1、`B4–5` 为 `0x080C`（`2060 µs`）。
4. 扩展测试可发 `0x30A` `01 03 00 00 00 00 00 00`，预期回 `0x30B` `01 01 00 00 2F FF 00 03` 并按 20 Hz 上报 `0x306 / 0x307`。

---

## 扩展与注意

- **多板部署**：修改 `App/fw_port.h` 中的 `FW_NODE_ID`（`0–15`），协议与硬件过滤会自动按 `0x10 × n` 偏移，新增前需与 RMCS 全网 ID 表核对。
- **开放 PO1/2 远程供电**：仅在实物极性、电压、复位偏置与开漏驱动均确认后，设置 `FW_PO_MASK` 的 bit0/1 并定义 `FW_PO_ACTIVE_LOW_MASK`（PO3 始终由本地安全策略保留）。
- **调试提示**：`0x308`（UART TX）超过 `100 帧/s` 的多余帧会被静默丢弃而不置 `UART_TX_DROP`（仅 TX 队列满 8 片才置位）；`0x306 B7 bit6`（`CAN_DROP`）是 RX 溢出、TX 丢帧、邮箱超时 abort 与总线错误的汇总锁存位。
- **重新生成 CubeMX**：不要把工程改为 C8T6；保持主入口在 `Core/Src/main.c` 的 `USER CODE` 中。
