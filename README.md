# UMH Controller v7

面向空气中 84 路超声相控阵设备的 STM32G491KCU 固件，当前版本 `v7.6.0`，USB 协议版本 7。设备提供块流播放、Demo、实时运动、全息关键帧和调制孔径；各路径共用同一个 FPGA 提交接口。USB 音频播放、CH347T 原始 PDM 流、校准 I/Q 与 FPGA PCM 诊断各有独立用途。实时帧只放在静态 RAM 和 FPGA 缓冲中，SPI3 NOR 仅保留离线写入的永久静态加速数据；协议与输出路径不分配动态堆。

协议结构、设备能力和状态字段见 [umh_protocol.h](Core/Inc/umh_protocol.h)、[device_profile.h](Core/Inc/device_profile.h) 与 [system_status.h](Core/Inc/system_status.h)。FPGA 接口与构建说明见 [FPGA README](FPGA/README.md)。

## 硬件

* **STM32G491KCU**：170 MHz（8 MHz HSE 经 PLL），256 KiB Flash，96 KiB SRAM1 + 16 KiB CCM，FreeRTOS 静态任务模型，`configTOTAL_HEAP_SIZE` 为 128 B。
* **LCMXO2-2000HC-4MG132C**：8 MHz HSE 经 PA8 MCO 进入 `EHXPLLJ`，生成 64 MHz 主时钟（512 MHz VCO）。[UMH_7.lpf](FPGA/UMH_7.lpf) 按 64 MHz 约束。保留 PLL 的 `FREQUENCY_PIN_*`、`ICP_CURRENT` 和 `LPF_RESISTOR` 属性，否则 PLL 无法正常锁定。LOCK 仅供诊断，不参与输出使能；输出由 `running` / `stop_event` 控制。
* **84 路阵列**：`us_tx` 为 40 kHz 数字方波。通道 `level` 是每个载波周期 256 个时隙中的高电平数：`0` 关闭，`128` 为 50% 占空比，`255` 接近直流。空间渲染器把满量程幅度映射到 `level=128`；直接通道状态输入使用原始占空比。
* **4 颗 SPH0641LU4H-1**：共用 `MIC_CLK`，分布在两条 PDM 数据线上，由 FPGA 采样。原始流经 `SPI_MIC_*` 送到 CH347T，由 CH347T 作为独立 USB 设备上传，不占用 STM32 控制链路。
* **4 颗 WS2812C-2020-V6**：并联在同一根 `rgb_data` 上，FPGA 只发一组 24 位 GRB，四颗灯始终同色同亮度。RESET 低电平必须 ≥280 µs，当前 64 MHz 下为 20,000 周期（312.5 µs）。两块板之间的 `_RGB_DATA` 由排针连通。
* **外置 NOR**：`W25Q128`（16 MiB）挂在 SPI3（PB3/PB4/PB5）。
* **I2C1**：SSD1315 OLED（128×64，地址 0x78）与 AT24C16 EEPROM（2 KiB，地址 0x50）共享总线，由互斥锁和总线恢复逻辑保护。
* **SPI1**：8 bit、mode 0、软件片选（PA4），42.5 MHz（170 MHz PCLK2 / 4）。完整帧 36 字节头 + 168 字节通道 + 12 字节 RGB = 216 字节，约 40.7 µs；相位帧为 36 + 84 字节。状态 MISO 在 SCK 下降沿寄存。
* **PA9 / `SYNC_IN`**：上电为带下拉的 GPIO 输入，系统时间初始化后切换到 TIM2_CH3 AF10，以上升沿捕获 1 MHz 自由运行计数。无逐边沿中断，不控制阵列输出。
* 硬件资料中 FPGA 料号（BOM `LCMXO2-2000HC-4MG132C`）与网表封装字符串（`LCMXO640C-4MN132I`）不一致，生产前必须复核。

## 软件结构

| 模块 | 职责 |
| --- | --- |
| `device_profile` | 通道数、阵元坐标、载波、时间基准、FPGA FIFO、RAM 额度、能力位与自校准代数；`GET_PROFILE` 的 1118 字节线上结构 |
| `spatiotemporal_block` / `block_parser` | 块头、轨道描述符和记录解析；把时间线编译成 84 路帧 |
| `spatial_renderer` | 用实测阵元坐标、介质声速和 EEPROM 校准把空间点合成为 84 路相位与幅度（内部相位单位为 1/1024 转） |
| `frame_ring` / `playback_plan` | 24 个 232 字节静态帧槽；计划启动、重复、欠载策略和 `LOOP_RAM` 快照 |
| `fpga_link` | SPI1 DMA、输出帧与状态轮询、校准 I/Q 与 PCM 诊断、公共电平流和安全 STOP |
| `demo_engine` | 三个内建 Demo（ULM/LML/LMC），编译成 24 帧后按 `LOOP_RAM` 播放 |
| `motion_engine` | 对上传路径或实时目标做运动规划，使用共享空间渲染与 FPGA 提交 |
| `hologram_engine` | 在主机上传的 84 路关键帧之间插值 |
| `aperture_mod` | 固定空间图像的公共电平包络；可由 USB 音频提供样本 |
| `usb_audio` / `usb_audio_dsp` | UAC1 自适应单声道播放：48 kHz PCM → 20 kHz 包络 |
| `us_calibration` | 台面回波自校准、自检、原始 I/Q 采集和探针 |
| `flash_nor` | 只读 NOR 驱动；运行时无页编程或擦除路径 |
| `eeprom_profile` / `i2c_bus` / `oled_ssd1315` | 双副本校准记录、I2C1 互斥与恢复、OLED 页刷新 |
| `device_gui` / `input_events` / `system_status` / `task_stats` | 九页 OLED 界面、按键事件、故障与状态快照、任务 CPU 统计 |

任务全部静态创建，共八个（含 FreeRTOS `IDLE`）。下表优先级为相对等级：

| 任务 | 优先级 | 职责 |
| --- | --- | --- |
| `render` | Realtime | 按计划提交帧，调度 motion、hologram 与调制孔径 |
| `protocol` | High | USB 接收、协议解析、块编译、兼容应答与 UAC 供数 |
| `cal` | Normal | 自校准、自检、`CAL_RAW`/`CAL_PROBE` 和 SWD 台架邮箱 |
| `input` | Normal | 每 10 ms 扫描四个按键 |
| `ui` | BelowNormal | 事件分发和界面渲染 |
| `disp` | BelowNormal | 独立刷新 OLED |
| `health` | Low | 心跳、运行时间和 4 Hz 任务统计快照 |

## 播放链路

`USB CDC -> RX ring -> ProtocolTask -> BlockParser -> FrameRing -> RenderTask -> FPGA Link`。

CDC OUT 在 4 KiB 接收环有连续 64 字节空间时直接收包，否则在环尾或端点初始化时使用临时缓冲。设备重新枚举时，如果解析器尚未释放上一会话的缓冲区，会暂存新会话的起始包。除初始化外，重挂端点前同时检查 USB 环容量与调制环余量，空间不足时用 USB NAK 背压主机；暂停时协议任务以 2 ms 超时重试。协议任务每批直接从环中解析最多 256 字节，检查帧头并完成块编译。完整帧写入帧环，由渲染任务按计划提交 FPGA；应答使用两个 2064 B 静态槽。

`PlaybackPlan` 仍为 32 字节，包含块 ID、启动方式、重复模式、欠载策略、输出路由（当前必须为 0）、有理数速率和预缓冲。支持立即（0）、设备时间（1）和下一帧边界（3）。模式 2 保留；输出空闲时，长度正确的模式 2 `SET_PLAN` 请求返回 `UNSUPPORTED`。`ONCE` 和 `HOLD_LAST` 在最后一帧后停止调度但保留 FPGA 最后状态。`LOOP_RAM` 直接复用帧环同一组槽（`loop_start_index` + `loop_iteration_last`），没有第二份帧池。

完整帧同时提交阵列、RGB、数字和扩展字段；电平及使能不变时可走仅相位帧（`0x1B`）。图像不变时不重发整帧，每 10 ms 用状态事务维持链路。FPGA 链路看门狗约为 30 ms，超时会自行关闭输出。

## 设备端生产者

输出由一个生产者独占。与当前所有权冲突的命令可返回 `BUSY`；`MOTION_START` / `HOLOGRAM_START` 接管前会先停止普通计划、取消块流。`STOP_PLAN` 请求停止，`CLEAR_PLAN` 立即中止并安全停止。

### 内建 Demo

`SET_DEMO`（`0x61`）接受一个 Demo ID：`0=ULM`、`1=LML`、`2=LMC`。设备生成 24 帧作为一段 5 ms 轨迹，按 `LOOP_RAM` 播放；成功 ACK 携带 ASCII 名称。

### 实时运动（`motion_engine`，`0x62..0x68`）

* 路径最多 1024 点，每点 8 字节；单帧最多 255 点。长路径用 `CHUNKED` 分块，`KEEP_PHASE` 在运行中换路径时保留循环相位。
* `MOTION_CONFIG` 接受 69/76/84 字节；支持 50–4000 Hz 输出帧率、1–60000 ms 路径周期、限速与限加速度、16 色调色板。`MOTION_DISPLAY` 扩展支持平滑调色板、逐点亮度和 `MOTION_RATE` 平滑变速。
* 52 字节状态包含规划位置、当前循环相位、DWT 测得的 `service/render/submit` 耗时及丢帧数；`MOTION_STOP` 先淡出 20 ms 再安全停止。

### 全息关键帧（`hologram_engine`，`0xA0..0xA3` / `0xA5`）

* 最多保存十个 84 路关键帧，每帧 168 字节（相位 84 + 电平 84），可按槽位分批上传。12 字节 `CONFIG` 设置提交帧率（10–1000 Hz）、循环周期、插值时间、电平上限及 `HOLD_LAST` / `GAMMA` / `STATIC` 标志。
* 设备只插值，不重新计算图样。相位按 8 位环上的最短路径插值，电平不超过配置上限。状态为 42 字节，显式停止时淡出 20 ms。

### 调制孔径（`aperture_mod`，`0x90..0x95`）

* `MOD_CONFIGURE` 的 20 字节基础配置可后接额外点数与最多七个 14 字节点。固件先渲染并装载固定相位，再用 8 位公共包络更新电平。
* 主机包络率为 8–40 kHz。渲染任务从 2048 字节环线性插值，以填充度伺服修正时钟差（±3000 ppm），再向 FPGA 的 1024×8 电平 FIFO 补数。主机速率不高于 20 kHz 时 FPGA 每两个载波周期取一个电平；高于 20 kHz 时逐周期取样。
* USB `MOD_FEED`（`0x92`）不发 ACK，序列号取自 `stream_sequence`；SPI `MOD_FEED`（`0x1A`）每块不超过 255 个电平。块长和 FIFO 填充目标按预缓冲计算，发送失败的块先重试，再继续生成后续样本。
* `RAMP_BURST`（`0x95`）是单通道开通瞬态的台架诊断，使用同一个公共电平通路。

### USB 音频（UAC1）

* 复合设备为 CDC（接口 0/1、端点 `0x81/0x01/0x82`）与 UAC1 自适应单声道播放（AC 接口 2、AS 接口 3、端点 `0x03`），VID/PID `0x0483/0x5740`，产品名 `UMH Speaker`。音频为 48 kHz、16 bit、单声道；等时 OUT 每帧声明 48 个样本（96 字节）。
* PCM 经过 48 抽头多相 FIR，重采样到 20 kHz，再经直流阻断、前瞻限幅、峰值 AGC 和静音门送入 `aperture_mod`。UAC 静音有效；音量控制不会再缩放量化后的 8 位包络。主机停止流或 40 ms 未收到音频包时，固件释放输出。
* 这是设备播放输出，不是对手机扬声器的镜像。手机需支持 USB 主机模式并满足 OTG 供电。

## 存储

| 区域 | 布局 |
| --- | --- |
| SPI3 NOR（16 MiB） | 仅保存永久静态加速数据，采用离线烧写；固件仅支持 JEDEC ID 查询和读取（`READ` / `FAST_READ`），不包含页编程、扇区或块擦除、元数据日志和运行时上传路径 |
| AT24C16（2 KiB） | 运行时校准：两个 1 KiB 副本，v3 记录含魔数、版本、generation、84 路相位（16 bit 存储，实际使用高字节）、84 路增益、84 路使能位图、四路 RGB 修正、数字默认值、CRC32 和提交标志。启动时选择 CRC 正确且 generation 最新的副本；EEPROM 是校准唯一权威来源 |
| STM32 RAM | 帧环 24 × 232 B、块解析 512 B 记录缓冲、4 KiB USB 接收环、2048 B 包络环、8 KiB 运动路径、10 × 168 B 全息关键帧；均为静态数组 |

实时播放数据只驻留内存。旧存储命令由协议任务直接应答，不访问 NOR：空 `LIB_STATUS`（`0x57`）返回 60 个零字节，`LIB_STOP`（`0x59`）返回 ACK，其余旧 Flash 对象 / 序列库请求返回 `UNSUPPORTED`。

## 板载界面与按键

SSD1315 128×64，5×7 固定 ASCII 字体，21 列 × 6 行正文。九个页面为 `STATUS`（首页）、`PLAYBACK`、`DEVICE`、`CALIB`、`STORAGE`、`DEBUG`、`SYSTEM`、`DEMOS` 和 `LED TEST`。

* KEY0 返回，KEY1 确认，KEY2 下移或下一页，KEY3 上移或上一页。四键均在三个稳定样本（约 30 ms）后上报按下；持续按住 3 s 上报一次 `LONG`。
* `DEBUG` 页包含 32 条可滚动诊断，例如故障摘要、协议/FPGA/欠载/USB 计数、FPGA 状态、设备时间及 EEPROM 错误数。`SYSTEM` 页显示空闲堆、任务数和 CPU 占比，由低优先级 `health` 任务采样。
* `DEMOS` 选择内建 Demo；`LED TEST` 切换四颗 WS2812 的 OFF/RED/GREEN/BLUE/WHITE。
* OLED 在独立 `disp` 任务中刷新，连续失败三次后退避 2 s，面板故障不会阻塞按键和输出。

## 校准

* `CAL_START`（`0x82`）使用平坦台面回波进行生产自校准：先估计台面距离，再做 0/180° 相位循环差分，按生产渲染器几何拟合并检查通道健康。只有质量检查通过、补偿后验证结果不劣于零校正时才写入 EEPROM v3。`CAL_RESULT`（`0x81`）查询结果。
* `CAL_SELFTEST`（`0x84`）是独立相位自检，结果（`0x85`）包含聚焦增益、相干性与各麦克风的一致性；不写 EEPROM。
* `CAL_RAW`（`0x83`）回传原始 `[pattern][mic][I,Q]`；`CAL_PROBE`（`0x86`）采集多门 I/Q 时间剖面；`CAL_DUMP`（`0x80`）导出重构矩阵、瞬态剖面与拟合指标。近场直接耦合拟合仅用于诊断，不写 EEPROM。FPGA 另保留 PCM 诊断路径，与校准 I/Q 和 CH347T 原始 PDM 流独立。

## 协议与能力位

* 帧：16 字节头 + ≤2048 字节载荷；标志 `ACK_REQUIRED/FIRST/LAST/RESPONSE/ERROR`；状态码 `OK/BAD_HEADER/BAD_LENGTH/BAD_SEQUENCE/NO_MEMORY/UNSUPPORTED/INVALID_STATE/BUSY/IO/CRC`。
* 消息组：`0x01/0x03/0x05` 查询，`0x10..0x13` 块流，`0x20..0x23` 计划，`0x30` FPGA 状态，`0x40..0x42` EEPROM，`0x50..0x59` 旧存储兼容应答，`0x60` 错误计数，`0x61` Demo，`0x62..0x68` 运动，`0x80..0x86` 校准，`0x90..0x95` 调制孔径，`0xA0..0xA3` / `0xA5` 全息；通用应答 `0x70 ACK` / `0x71 NACK`。
* `DeviceProfile`（1118 字节）：型号 `UMH-84`、固件 `v7.6.0`、协议 `UMH7`、84 通道 / 4 RGB / 4 麦克风、8 bit 相位与强度、最高 14000 帧/s、1 MHz 时间基准、40 kHz 载波、343 m/s 声速、112 KiB RAM、64 帧 FIFO 字段、校准版本/代数、84 个实测坐标（µm，z=+7000）和能力位。通道 i 与 FPGA `us_tx` 位 i 对应。
* 能力位：bit0 `CHANNEL_STATE`、1 `SPATIAL_POINT`、2 `RGB`、3 `DIGITAL`、4 `EXTENDED`、5 `LOOP_RAM`、6 `LOOP_STREAM`、7 `GEOMETRY_VALID`、8 `FOCUSED_AM`、9 `MOTION`、10 `FOCUSED_AM_MULTI`、11 `HOLOGRAM`、12 `MOTION_DISPLAY`、13 `MOTION_LONG_PATH`、14 `SYNC_INPUT`，当前均置位。
* `GET_STATUS`：bit0 已连接、bit1 正在输出、bit2 FPGA 就绪、bit3 Flash 就绪、bit4 校准有效、bit5 欠载、bit6 错误、bit12 USB 音频；bit7..11 保留为 0。USB `FPGA_STATUS` 仍为 16 字节，不随 FPGA 的电平 FIFO 填充编码改变。
* `GET_SYNC_STATUS`（空请求 `0x05`）返回 `SYNC_STATUS`（`0x06`），固定为 16 字节小端 `<QII>`：`device_time_us` 为 64 位设备时间，`edge_tick_us` 为最近一次捕获的 32 位 TIM2 时间戳（µs，模 `2^32` 回绕），`flags` 为 32 位。bit0 `VALID` 表示已有有效捕获，bit1 `FRESH` 表示本次查询读到新捕获，bit2 `OVERCAPTURE` 表示检测到有边沿被覆盖，bit3 `INPUT_HIGH` 是当前引脚电平。只保留最新捕获，不排队；`OVERCAPTURE` 是尽力报告，不是漏采计数。该输入不启动计划，也不锁定设备间相位。

## 构建与烧录

使用 ARM GNU Toolchain 10.3（`arm-none-eabi-gcc`）和 `make`：

```powershell
$env:PATH = 'D:\SOFTWARE\GCC-ARM-NONE-EABI-10.3-2021.10\BIN;' + $env:PATH
make -j 4
```

输出为 `build/UMH_Controller.elf` 及同目录的 `.hex`、`.bin`。编译和链接检查协议结构尺寸及静态内存预算。烧录只选择当前构建产物，不使用历史 `debug/` 或 `release/` 镜像：

```powershell
openocd -f openocd.cfg -c "program build/UMH_Controller.elf verify reset exit"
```

FPGA 侧使用本地 Diamond 启动脚本 `FPGA/run_diamond.cmd`，验收条件见 [FPGA README](FPGA/README.md)。写入 FPGA Flash 后还要执行 [UMH_7_Programmer_Refresh.xcf](FPGA/UMH_7_Programmer_Refresh.xcf)，否则 FPGA 可能仍运行旧镜像。

## 台架与调试

* [umh_probe.py](Utiles/umh_probe.py) 通过 OpenOCD/GDB 读取快照与任务统计；探针会暂停 MCU，流式输出时不要运行。
* [umh_mod_bench.py](Utiles/umh_mod_bench.py) 通过串口测试调制包络输入和计数器。[uac_tone.ps1](Utiles/uac_tone.ps1) 产生 UAC 测试音，[mic_volume.ps1](Utiles/mic_volume.ps1) 调整 PC 麦克风增益。
* 读状态优先用 `arm-none-eabi-gdb` 的 `p <符号>`，让 DWARF 解析地址，不要手工按 `nm` 地址读。常用符号有 `umh_usb_audio_stats`、`umh_task_stats`、`umh_bench_cmd`、`umh_bench_status` 和 `umh_bench_arg`。
