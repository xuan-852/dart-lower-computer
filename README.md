# CanIoBoard V2 · STM32F103C6T6 通用 CAN 外设板

[上位机对接文档和逐帧示例](CAN_V2.md) · [板级文件](板级文件/Board_1.epro2)

该分支使用 V2，节点 0 收 0x400–0x407、发 0x408–0x40F。Classic CAN，标准帧，1 Mbit/s，DLC 8。V1 固件及联调步骤保留在 test/board-bringup 分支，旧版协议和 PDF 仅供查线参考。上位机无需改动 LibRMCS 或 USB 板卡固件。

## 首次运行

1. 断开执行器及旧跳线，核对独立供电、CAN_H/L、共地和总线终端。确认收发器正常供电。供电排针与信号脚分开管理，软件高阻不能切断负载电源。
2. 用 Keil 打开 [dart_down.uvprojx](MDK-ARM/dart_down.uvprojx) 或 EIDE 打开 [工作区](dart_down.code-workspace)，全量重建。目标是 STM32F103C6T6，AC6，SWD。启动由 Core/Src/main.c 负责，优先使用板载 8 MHz 晶振。CubeMX 重新生成后复核时钟、CAN 重映射、定时器及工程源文件。
3. 本机构建可用 artifacts/v2/can-io-board.hex 和同名 AXF。构建产物不进入 Git。启动后 LED1 每 500 ms 翻转，先收 408 和 40F，随后按协议文档验证 PB14。配置仅保存在 RAM。上电不主动输出任何舵机锁定脉冲。
4. Ozone 观察 clock_hz、bench 和 can_diag。bench.raw 是原始 GPIO 寄存器快照，结合 40A 的 valid 使用。bench.drive 是已请求驱动的脚，can_diag.tx_submitted 仅代表进入发送邮箱。用对端时间戳和示波器独立确认收发及 PWM 波形。
5. 分别验证单组停发、系统停发、重新使能、取消配置、复位重连、ADC 已知电压和 UART 回环。首次测试将负载保持断开。应用层超时依赖主循环运行，调试暂停或 CPU 故障时不保证撤销输出。需要外部失效保护的设备应独立设置保护。

## 模块与测试

- App/fw_port.h 管理节点和引脚数据模型。App/profile_internal.h 执行配置能力检查。App/protocol.c 管理会话、事务、超时、上报及控制。App/firmware.c 负责前台调度。
- Bsp/can_bus.c 管理 bxCAN 硬件过滤与收发队列。Bsp/io.c 管理物理引脚与 ADC。Bsp/pwm.c 管理两组 PWM。Bsp/serial.c 使用 USART1 中断收发。
- 在 PowerShell 运行 `powershell -NoProfile -ExecutionPolicy Bypass -File tools/test.ps1`。需要 GCC。测试使用模拟硬件，不能替代板级验证。
- 首版边沿事件是毫秒轮询，短于采样周期的脉冲可能漏采。串口仅适合低吞吐分片。系统不承诺各引脚同时切换，重配期间输出会中断。
