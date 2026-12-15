# UMH-84 · UMH Next v8

STM32G491KCU 与 LCMXO2-2000HC-4MG132C 共同执行 84 路 40 kHz 发射、四路同步 PDM 采集与脱机镜面回波校准。上位机负责实验编排、轨迹、声场策略和信号前处理。USB 仅提供一个 CDC ACM 功能。配套固件、FPGA 和主机协议须同时更新。

[USB 与 SPI 线格式](Docs/UMH_v8_Protocol.md) · [线结构定义](Core/Inc/umh_protocol.h) · [实测阵列](Core/Src/device_profile.c) · [引脚约束](FPGA/UMH_8.lpf)

## 构建与测试

在仓库根目录使用 GNU Make、Arm GNU Toolchain、原生 GCC、Icarus Verilog 和 vvp。链接脚本使用支持 `READONLY` 的 GNU ld。Windows 下 `make clean` 使用 Git for Windows 提供的 `rm`。

```powershell
make clean
make -j8
make test
```

`build/UMH_Controller.{elf,hex,bin,map}` 是固件产物。`make sim` 单独运行 42.5 MHz SPI RTL 回归。`make test` 还运行本机 C 测试，覆盖物理出口、序列、同步、包络重采样与背压、协议分包和 EEPROM 原子提交。主机测试还使用合成的镜面回波和模拟 CORDIC 运行完整求解器，覆盖坏道、聚焦、弱回波与取消。RTL 测试从 PLL 输出端注入时钟。

在 Diamond 3.13 下从 `FPGA` 目录运行以下命令。将 `pnmainc.exe` 所在目录加入 PATH，或指定其完整路径。

```powershell
Push-Location FPGA
pnmainc.exe build_full.tcl
Pop-Location
```

工程 `UMH_8.ldf` 使用 LSE。脚本核对布线后的 STA、8 块 EBR 和三个保留引脚，再导出 `FPGA/impl/UMH_8_impl.bit` 与 `.jed`。`.mrp`、`.pad`、`.twr` 用于资源、管脚和时序验收。板上编程前先断开换能器驱动电源。FPGA 与 MCU 配套更新后先在低电平下核对波形。

## 执行路径

| 静态任务 | 栈 | 职责 |
|---|---:|---|
| `rt_engine` | 4096 B | TIM7 单次唤醒，SPI1 DMA 唯一拥有者，帧提交、序列步进、包络补数、门控和连续采集、同步与保活 |
| `comms` | 2048 B | CDC 端点槽、分帧、命令信箱、控制应答和声学上行 |
| `sys_ops` | 6144 B | AT24C16 读写、镜面回波求解，向实时任务请求同步探测 |
| `ui` | 2560 B | 按键、心跳、运行时间统计、SSD1315 差分刷新 |

另有 FreeRTOS IDLE。无动态堆。SRAM1 为 96 KiB，含 56 KiB 连续 Arena、SPI 和 USB 缓冲、任务栈、面板缓存和 2 KiB 主栈预留。16 KiB CCM 放渲染几何与有效通道表、校准缓存、输出帧、序列与包络状态和 CORDIC 工作区。所有 DMA 地址位于 SRAM1。Arena 按会话独占，供两端交替装载的驻留序列、包络环或回波矩阵及求解器复用。四麦流使用 8 个独立的 344 B 上行槽，SPI DMA 直接写最终槽，12 B SPI 状态区原地替换为采集元数据。OUT 端点在 16 个 64 B 接收槽中轮换，跨包帧在解析器中组装。

所有阵元数据按 `us_tx[0..83]` 排列。实测坐标以麦克风端口平面为原点，阵元高度 7000 µm。四颗并联灯只接受一种颜色。W25Q128 的 PB6 在启动时拉高。PA8 输出 HSE 8 MHz，PLL 产生 64 MHz，LOCK 仅供诊断。PA9 空闲时用 TIM2_CH3 捕获上升沿，启用同步后归 TIM1。TIM2 始终提供 1 µs 时间基准。

`emitter.c` 统一处理校准、可选幅度线性化、同步、软启动、淡出和差量提交。`fpga_tx_synth.v` 按实际高电平时隙数限幅并减去半脉宽，共用同一事件构建器。24 位 DDS 步长 2684355，每周期丢弃 704 个小数单位的舍入余量，使 256 个时隙正好占 1600 个 64 MHz 时钟，与 100 个 4 MHz PDM 采样相干。双 Bank 仅在载波边界翻转。包络模式按每一或每两个周期取样，空 FIFO 归零，恢复供数重新爬坡。

| FPGA 模块 | EBR | 内容 |
|---|---:|---|
| `fpga_tx_synth` | 1 + 5 + 1 | 相位电平暂存、512×84 翻转事件表、1024×8 电平 FIFO |
| `fpga_mic_fe` | 1 | 512×16 门控结果或连续流环，四通道共用时分积分器 |
| `fpga_spi_slave`、`fpga_pll_clk`、`fpga_ws2812` | 0 | 字节跨域、提前读、时基与看门狗、24 位 GRB 和至少 20000 周期复位低电平 |

链路看门狗依赖有效 SPI 事务，约 57.3–61.4 ms 失联后关闭发射、采集和灯效。超时锁存后 FPGA 只接受 `TX_STOP`，MCU 检测到失联时作废发射缓存并释放会话。USB 断开时 MCU 仍可执行驻留任务。主机应显式发送 `STOP` 或 `ESTOP`，面板 K3 可独立急停。

## 面板与校准

K0/K1 切换 STATUS、CALIB、SYSTEM。K3 去抖后急停。空闲时在 CALIB 页长按 K2 约一秒启动校准。请将平整反射面与阵列平行放置，求解允许的板面距离为 40–250 mm。测距先估计回波到达时间，再依次测量各通道 0/180° 差分门，筛除坏道和无效麦克风对。秩一交替投影后剥离常数、平面和二次项，进行 Wiener 收缩与实际聚焦验证。只有质量通过才写入 EEPROM。

AT24C16 两个 1 KiB 副本按代数选择，CRC32 与最后写入的提交标记共同判定有效性。新记录使用 v8 布局。升级前保留已有校准备份，首次启动无有效记录时默认全通道启用、增益 255、相位零，代数为 0。此时需重新校准或按 v8 写入记录。OLED 的 I2C DMA 完成由中断唤醒 UI，EEPROM 轮询与其共用静态互斥量。单纯 NACK 不触发总线复位。

## 数字板 USB 回归

先断开发射级电源，保持数字逻辑、四麦及 MCU 数据口连接。用 `pyserial` 运行 [实板测试](Tests/board_test.py)，替换实际端口名。脚本会提交发射帧、改变同步模式和斜坡设置、清空运行会话，不写 EEPROM。每种连续采集的测试时间由 `--seconds` 指定。

```powershell
python Tests/board_test.py COM6 --driver-power-off --seconds 10
```

回归涵盖跟随器无参考拒发、两种门控模式、按索引读回、序列上传与热替换、全双工连续采集及 20/40 kHz 包络背压。默认 8 步斜坡下，脚本检查 10 kHz 仅相位序列和 1/2/4/8 源空间序列的 10/5/3/2 kHz 更新率。全双工用两帧仅相位序列配 `width=1`，检查设备漏点、四麦流序号、溢出位及时间跨度。`missed=0` 表示调度器没有跳过整个更新时间点，实际相位抖动需测量输出引脚。

本板单源、满幅、16 或 32 步斜坡时，10 kHz 起振期间需连续发送整帧，分别观察到 1 和 2 个漏点。相同输入在 8 kHz 各做 8 次启动，均无漏点。需要长斜坡时可将 8 kHz 作为实测起点。更换输入、校准记录或并行负载后应重新检查 `missed` 和 `overflow`。

## 板级验收

- 检查 USB 枚举、端点重挂、持续双向吞吐、主机停读和重连。用目标实验负载测定可用序列更新率与任务栈余量。
- 测量 HSE/MCO、PLL 锁定、42.5 MHz SPI 的 CS 间隔和 MISO 建立保持裕量。Diamond 的独立时钟域约束不覆盖异步传输及 PCB 走线。
- 示波器核对通道位序、跨零脉宽、中心相位、软启停、欠载恢复、MCU 失联、灯复位及谐振过冲。
- 核对四麦极性、预热和相位一致性，测量触发延时、连续采集溢出及门控回波，实测反射面距离和校准前后聚焦增益。
- 验证 PA9 多板相位微调和失锁停机，检查 OLED 热拔插、I2C 卡线恢复、实际 EEPROM 断电写入及重启选副本。
