# UMH V7

- 四颗 WS2812 并联在同一根 DI 线上。FPGA 每次发送一组 24 位 GRB 数据，四颗灯始终显示相同颜色和亮度。
- `motion_engine` 是实时空间运动生产者：只能在 render task 中 service；路径和配置由协议任务在互斥锁保护下更新；继续复用 `spatial_renderer` 与 `fpga_link_submit`，不要另写相位、载波或 SPI 路径。与块播放、Demo、校准和调制孔径之间要检查输出所有权；`MOTION_START` 可以清理普通计划后接管。
- `frame_ring` 的 `LOOP_RAM` 快照就地复用同一组 slots（`loop_start_index`、`loop_iteration_last`），不要增加第二份帧池。普通生产者由运行中的计划和 `BLOCK_BEGIN` 检查互斥。
- 调制孔径 `aperture_mod` 的 FPGA 电平 FIFO 也是管道的一部分。`block_max = clamp(prebuffer/8, 32, 255)`、`fifo_target = 2*block_max`，环填充伺服的目标为 `max(prebuffer - fifo_target, prebuffer/2)`。保留至少一个 256 样本 USB 包的环形缓冲余量。填充按每个输出样本累加，每 8 个样本取平均并滤波，不要改成每 8 个样本只采样一次。仅在 `fill + block_max <= fifo_target` 时生成补充块；发送失败的块留在 `pending_block`，重试成功后才继续生成新样本。
- CDC OUT 只有在 USB 接收环至少有一个 64 字节包的空间且调制环可接收时才重挂。能保留连续 64 字节时直接收进环；遇到回绕或没有连续空间时用 scratch buffer。环接近满时保持 NAK 背压；协议任务在接收暂停时每 2 ms 重试 `umh_cdc_rx_resume()`。解析任务每批最多处理 256 字节。
- `MOD_FEED`（FPGA 命令 `0x1A`）是独立帧格式，不经过 36 字节帧头解析器：opcode、版本之后的每个字节直接进入电平 FIFO，CS 结束事务。不要把它改回普通帧格式。
- FPGA 电平 FIFO 是 1024×8，填充回读为 10 位。状态快照 byte 1 为低 8 位；byte 14 的 canonical `[1:0]` 为高 2 位，同时兼容早期 `[7:6]` 布局。调整深度或编码时同步更新 RTL 和 MCU 解码。
- `MOD_FIXED` 的 fast 位选择包络取样速率：清零时每两个 40 kHz 载波周期取一个电平（20 kHz）；置位时每个载波周期取一个（40 kHz）。固件只在主机包络率高于 20 kHz 时启用快模式。
- 满幅空间幅度映射为 `level=128`，即 40 kHz 方波的 50% 占空比；`level=255` 接近直流。直接通道状态输入仍将 `level` 作为原始占空比。
- PA9 `SYNC_IN` 上电为带下拉的 GPIO 输入；初始化后改为 TIM2_CH3 AF10 上升沿输入捕获。TIM2 自由运行于 1 MHz，捕获不启用逐边沿中断，不参与输出使能，也不构成计划启动源。USB `GET_SYNC_STATUS`（空请求 `0x05`，响应 `0x06`）固定为 16 字节小端 `<QII>`：设备时间 `uint64 us`、最近一次边沿时间戳 `uint32 us`（按 32 位回绕，仅保留最新样本）、flags。flags bit0=VALID、bit1=本次查询读到新捕获、bit2=OVERCAPTURE（尽力报告曾有捕获被覆盖）、bit3=当前输入高。不要把该输入解释为跨设备相位锁定。
- 播放计划启动模式 2 保留；输出空闲时，长度正确的模式 2 `SET_PLAN` 请求返回 `UNSUPPORTED`。其余模式保持立即、设备时间与下一帧边界的语义，不加入外部输入启动耦合。
- FPGA `EHXPLLJ` 使用 PA8 的 8 MHz HSE MCO：`CLKI_DIV=1`、`CLKFB_DIV=8`、`CLKOP_DIV=8`、`CLKOP_CPHASE=7`、`FEEDBK_PATH="INT_DIVA"`，输出 64 MHz，VCO 512 MHz。保留 PLL 的 `FREQUENCY_PIN_CLKI="8.000000"`、`FREQUENCY_PIN_CLKOP="64.000000"`、`ICP_CURRENT="9"`、`LPF_RESISTOR="72"` 属性，以及 LPF 中的 64 MHz `pll_clk` 约束。
- PLL LOCK 同步后只作为状态字 bit 13 的诊断信息。`us_tx` 输出使能仍由 `running` 和 `stop_event` 控制，不能用 LOCK 门控。
- `us_tx` 必须保留组合 `us_tx_next` 加无条件寄存器提交结构。事件表通道掩码使用 `ev_ch` 组合译码的 `ev_ch_bit`，不要换成 84 位 one-hot 移位逻辑。
- SPI1 为 mode 0、42.5 MHz（170 MHz PCLK2 / 4）；LPF 的 `spi1_sck` 约束与之匹配。状态 MISO 由 SCK 下降沿寄存，不能恢复 128:1 组合状态 mux。
- WS2812C-2020-V6 的 RESET 低电平至少 280 µs；当前 64 MHz 下 20,000 周期为 312.5 µs。保持当前位时序。两块板之间的 `_RGB_DATA`/`RGB_DATA` 是由排针连接的同一网络。
- Diamond 3.13 构建入口是 `FPGA/run_diamond.cmd`；验收要求 64 MHz 约束下 `0 setup errors, 0 hold errors`。不要直接启动 `synthesis.exe` 或 `pnmainc -batch`。烧录 `.xcf` 后执行 `UMH_7_Programmer_Refresh.xcf`，使 FPGA 从 Flash 重新加载。
- MCU 只烧录当前 `build/UMH_Controller.elf`（或同目录 `.bin`/`.hex`），不要按历史 `debug` / `release` 目录选择镜像。用 GDB 经 DWARF 符号读取状态，不要手工按 `nm` 地址读取。
- OLED 阻塞刷新必须留在独立 display task，不能移回 UI 或 input task；连续失败 3 次后按 `OLED_BACKOFF_MS` 退避，避免 I2C 故障阻塞界面和输出。
- 只维护可运行的开发调试工程，不创建额外指南文件；使用 CLI。除非特殊情况，代码中不写注释。

ARM_GCC_PATH = D:\SOFTWARE\GCC-ARM-NONE-EABI-10.3-2021.10\BIN
OPENOCD = D:\Software\OpenOCD\bin\openocd.exe

## FPGA Diamond 构建

FPGA 使用 Lattice Diamond 3.13，目标器件为 `LCMXO2-2000HC-4MG132C`。固定入口是 `FPGA/run_diamond.cmd`；脚本设置 Diamond 环境，调用 `build_full.tcl` 并记录完整日志。成功标准包括脚本返回码为 0、`UMH_7_1 Diamond build completed`、`PAR_SUMMARY::Run status = Completed`、`PAR_SUMMARY::Number of errors = 0`，并生成最新 `.ncd`、`.par`、`.twr`、`.bit`、`.jed` 文件。

```powershell
Set-Location 'D:\Data\OneDrive\Projects\UMH\Software\UMH Controller\FPGA'
cmd /d /c run_diamond.cmd
```

一次只运行一个 Diamond 实例。若中断构建留下锁定的 `.ngd` 或 `.ncd`，关闭 Diamond 进程后可用 `CLEAN_DIAMOND=1` 重跑；清理模式只处理 `UMH_7_1/` 下的生成实现文件，不删除 RTL、约束或工程文件。保持 `FEEDBK_PATH="INT_DIVA"`、相位匹配的 `CLKOP_CPHASE` 和 `UMH_7.lpf` 源时钟约束。
