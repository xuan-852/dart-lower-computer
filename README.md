# dart_down · C6T6 CAN 外设扩展板

第一版固件面向 STM32F103C6T6、8 MHz 外部晶振和 1 Mbit/s 经典 CAN。工程已完成主机测试和两套目标构建，**尚未烧录或在实板上验证**。

- 用 VS Code 打开 [dart_down.code-workspace](dart_down.code-workspace)，通过 EIDE 选中 `dart_down`，按 Ctrl+Shift+B 编译。
- 用 Keil 打开 [MDK-ARM/dart_down.uvprojx](MDK-ARM/dart_down.uvprojx)，选择同名目标，按 F7 编译。
- 用 CubeMX 打开 [dart_down.ioc](dart_down.ioc)。工程已包含生成的 HAL、CMSIS 和启动文件，首次构建无需重新生成。
- [完整协议、接线和实板验收表](C6T6_外设分配与CAN协议.md)　·　[单页接线速查](output/pdf/C6T6_接线与CAN速查.pdf)

## 构建与输出

| 项目 | 本机已验证配置 |
|---|---|
| 芯片 | STM32F103C6T6，低密度 `STM32F103x6`，32 KB Flash、10 KB SRAM，应用从 `0x08000000` 启动 |
| 生成器 | STM32CubeMX 6.18.1、STM32Cube FW_F1 V1.8.7，HAL，MDK-ARM 工程 |
| Keil | µVision 5.26.2，Arm Compiler 6.10.1，Keil STM32F1xx_DFP 2.3.0，Arm CMSIS 5.4.0 |
| EIDE | 3.27.2，AC6，使用随扩展安装的 unify_builder 3.11.1 验证。两边均用 C99、-Os、MicroLIB |
| 下载调试 | J-Link，SWD。EIDE 设为 1 MHz。VS Code 的 F5 配置为 Cortex-Debug 附加，需要本机的 J-Link GDB Server 和 arm-none-eabi-gdb |
| Keil 输出 | `MDK-ARM/dart_down/dart_down.hex`、`dart_down.axf` |
| EIDE 输出 | `build/dart_down/dart_down.hex`、`dart_down.bin`、`dart_down.axf` |

两个工程共用同一份源文件。在其他电脑上用 EIDE 时，将 AC6 路径指向 Keil 的 `ARM/ARMCLANG`，检查 J-Link 路径。默认构建任务只编译。烧录操作与编译分开。

在本机完成的干净构建中，Keil 和 EIDE 生成了相同的 HEX。链接统计为 Flash 16,656 B、RAM 2,720 B，含对齐的 BIN 长度为 16,664 B。Keil 保留 `-Wall -Wextra`，对 ST HAL ADC 扩展源文件中的多余比较括号使用了 `-Wno-parentheses-equality` 这一项工程级例外，未修改厂商驱动。

## 首次台架检查

1. **先核对硬件。** X1 需补焊且能稳定起振。当前只按 HSE 8 MHz 配置，时钟失败进入 `Error_Handler`，没有 HSI 降级模式，此时无法保证 PWM 或 CAN 已启动。检查 U32 的 STB、R8 的总线终端、R43 的电源连接及 PO3 电压。详见协议第 2 节。VIN 标称 24 V 仍待硬件组确认。
2. **先不接执行机构。** 本版不驱动 PC13–15，三路均为高阻，实际供电状态由板上偏置和装配决定。H7.1 是 PA0 主 PWM，H9.1 是地。确认 H8.1 电源和实物机械锁定位之前，在空载条件下测试。
3. **观察复位与通信。** 上电初始化完成后，PWM1 应为 50 Hz、2060 µs，其余通道保持低电平。节点 0 的 CN1.1 接 CAN_L、CN1.2 接 CAN_H。正常总线应每 10 ms 收到 `0x302`。上电后 300 ms 仍无合法 `0x301` 时，B1 bit0 置位。
4. **验证输入。** H10.1–5 分别对应 B0 的 bit0–4，H10.8 接地。按下和释放各自稳定满 3 ms 后都应额外收到状态帧。RMCS 按前后位图的差异判断边沿。
5. **验证保护。** 先在无负载条件下核对系统禁止、卸力、通信超时与恢复。收到合法使能帧才退出超时锁定。只有 `0x301` 能刷新全局计时。重复合法帧也会刷新，因此上游失效时 RMCS 需停止重播旧帧。锁定值需按机构标定。该软件保护依赖主循环和正常供电，未配置独立硬件看门狗。
6. **再联调扩展。** 发 `0x30A`、数据 `01 03 00 00 00 00 00 00`，应收到 `0x30B`、数据 `01 01 00 00 2F FF 00 03`，并开始上报 `0x306/0x307`。每 500 ms 续订，1 s 不续订即停止。A/B 未切换到 ADC 模式时，模拟值无效。没有专用电源采样，`0x302` 的电压和欠压字段固定为 0。

## 模块与扩展

| 位置 | 修改范围 |
|---|---|
| [App/fw_port.h](App/fw_port.h) | 节点号 `FW_NODE_ID`、锁定脉宽 `FW_LOCK_US`、供电权限 `FW_PO_MASK`，以及协议与板级驱动间的数据结构 |
| [App/firmware.c](App/firmware.c) | 前台调度，1 ms 采样、CAN 启动失败重试、处理队列、同步输出 |
| [App/protocol.c](App/protocol.c) | 无 HAL 依赖的协议状态机，处理序号、独立超时、消抖、上报、订阅和限速 |
| [Bsp/can_bus.c](Bsp/can_bus.c) | 三组 32 位精确列表过滤，FIFO0 中断收帧，优先发送微动状态，清理过期帧 |
| [Bsp/pwm.c](Bsp/pwm.c) | TIM2/3 每组四路 PWM，预装载及更新事件跟踪。回传生效脉宽，没有角度反馈 |
| [Bsp/io.c](Bsp/io.c) | H10 输入、A/B 数字与模拟切换、ADC 非阻塞采样、LED、供电权限 |
| [Bsp/serial.c](Bsp/serial.c) | USART1 115200 8N1，中断收发，最多 6 字节一片，5 ms 凑帧。每方向 CAN 限速 100 帧/s |
| [Core/Src/main.c](Core/Src/main.c) | CubeMX 初始化和 USER CODE 入口。应用层代码独立放在 App、Bsp 目录 |

- **多板**只需给每块板设置不同的 `FW_NODE_ID`（0–15），并核对总线 ID 占用。协议和硬件过滤同步使用 `0x10 × 节点号` 偏移。
- **外设扩展**优先沿用通道编号。在协议层定义新字段，在板级驱动实现动作，并同步更新接收列表、能力应答与主机测试。新增源文件要加入 Keil 分组，EIDE 按源目录收集。
- **供电**默认 `FW_PO_MASK = 0`。仅当实物的极性、电压、复位偏置和开漏驱动条件均已核实时，才设置 PO1/2 的可写位并定义 `FW_PO_ACTIVE_LOW_MASK`。PO3 不开放远程写入。任何远程控制都不会绕过硬件配置开放未授权输出。
- **时序**过期 10 ms 的 CAN 接收帧不再执行，发送队列与硬件邮箱中的旧帧在 20 ms 后丢弃。队列丢帧反映在 `0x306` B7 bit6，UART 发送和接收丢数据分别在 bit4、bit5。卸力或回锁由 PWM 预装载在下一完整周期生效，可能再等最多 20 ms。
- **重新生成**在 CubeMX 保留用户代码和外设标签，保持主初始化位于 Core/Src/main.c。已在副本中测试重新生成及编译。该版本 CubeMX 的命令行日志会提示无法加载可选虚拟引脚 `VP_RIF_VS_RIF1`，当前工程不依赖该功能。不要把整个项目初始化为 C8T6。

## 运行主机测试

在根目录 PowerShell 执行 `./tools/test.ps1`，需要能在 PATH 找到本机 GCC。也可用 `./tools/test.ps1 -Compiler <gcc.exe 路径>` 指定编译器。脚本只在临时目录生成测试程序，不连接下载器。

- 协议测试共 7 组，覆盖上电、通信保护、边界钳位、消抖、回显、独立超时、ADC、UART、订阅、节点隔离和时钟回绕。
- CAN 传输测试用 HAL 模拟检查过滤条件、无效帧、队列、邮箱超时和发送优先级。
- 调度测试将真实协议接入模拟硬件，验证启动重试、每毫秒采样、同批次的禁止与恢复、300 ms 保护。

这些检查无法代替真实的时钟精度、CAN 仲裁与终端匹配、PWM 波形、传感器抖动及供电验证。
