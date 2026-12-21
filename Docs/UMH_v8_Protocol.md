# UMH v8 线协议

与 `Core/Inc/umh_protocol.h`、`device_profile.h`、`carrier_sync.h`、`system_status.h` 对应。所有多字节字段小端，`u/i` 表示无符号/有符号，后缀为位数，`f32` 为 IEEE 754。下表按线序列出所有字段，无隐含填充。保留字段发送零。通道号始终为 `us_tx` 的物理位号 0–83。

## CDC 帧

USB 2.0 FS CDC ACM，Bulk OUT `01`、Bulk IN `81`，中断 IN `82`，Bulk 最大包 64 B。串口波特率设置不改变链路速率。主机须持续排空 IN，允许一帧跨多个 USB 包或一个 USB 包包含多帧。

| `header_t` 偏移 | 类型 | 内容 |
|---:|---|---|
| 0 | u16 | magic `0x384D`，线上 `4D 38` |
| 2 | u8 | op，命令和应答共用操作码 |
| 3 | u8 | result，请求为 0 |
| 4 | u32 | seq，主机任取，应答原样回传 |
| 8 | u16 | bytes，紧跟帧头的载荷长度 0–1088 |
| 10 | u16 | flags，请求位 0 `NO_ACK`、位 1 `WAIT_SYNC`，应答及上行均为 0 |

总长 `12 + bytes`，无尾部校验字段，传输差错由 USB 分组 CRC 检测。找不到同步字、长度越界、请求 result 非零时丢弃无效帧头并重找同步字。`00 OK`、`01 INVALID`、`02 BUSY`、`03 UNLOCKED`、`04 IO_ERROR`、`05 NOT_READY`、`06 UNSUPPORTED`。失败应答没有数据。表中 `—` 表示空载荷。异步 `MIC_DATA` 可穿插在应答间。

`NO_ACK=1` 对所有请求有效。成功时省略整个应答，包括可能的数据。失败仍按原 op、seq 返回错误。`ENV_FEED` 成功总是静默。可据此推送 `DIRECT`、`RGB`、变速、目标和变换指令。主机仍须排空错误帧。`WAIT_SYNC=2` 只用于 `SEQ_PLAY`、`ENV_PLAY`、`MIC_START`。其他组合或未知位返回 `INVALID`。两个标志可以按位或，需要确认已武装时保留 ACK。

```python
import struct

def command(op, seq, payload=b'', flags=0):
    assert len(payload) <= 1088
    return struct.pack('<HBBIHH', 0x384d, op, 0, seq, len(payload), flags) + payload

status = command(0x02, 1)
# 4d 38 02 00 01 00 00 00 00 00 00 00
arm = command(0x40, 2, struct.pack('<HHBBBB', 8, 2, 2, 16, 0, 0))
read_gates = command(0x42, 3, bytes([0, 16]))
stop = command(0x03, 4)
```

## 系统与同步

| op | 请求 | 成功载荷 |
|---|---|---|
| `01 DESCRIBE` | — | `umh_device_profile_t` 1040 B |
| `02 STATUS` | — | `status_t` 28 B |
| `03 ESTOP` | — | —，立即停发、清灯、清 FIFO、取消采集与校准请求 |
| `04 SYNC_SET` | `mode, trim, 0, 0` 各 u8 | —，须空闲 |
| `05 SYNC_GET` | — | `sync_t` 32 B |
| `06 MEDIUM` | `sound_speed_um_per_s:u32` | —，200000000–500000000，默认 343000000 |

- 描述符依次为 `model[8]` ASCII 零填充、`version, channels` 两个 u16、`carrier_hz, timebase_hz, sound_speed_um_per_s, arena_bytes, generation` 五个 u32、`coordinates[84]`。每个坐标为三个 i32，单位 µm。代数为 0 表示尚未加载有效副本。
- 状态依次为 `now_us, faults, generation, missed` 四个 u32、`fifo, load_permille` 两个 u16、`mode, link, ready, sense, role, locked, cal_state, progress` 八个 u8。`now_us` 是 TIM2 的低 32 位。`missed` 为漏过的序列更新时间点。`fifo` 为硬件电平数，`ready` 为可读麦克风帧数。`mode` 依次为 0 空闲、1 直通、2 序列、3 包络、4 自校准。`sense` 位 7 表示已配置，低两位是传感 flags。`role` 同同步模式，`locked` 表示当前允许发射。`link` 见 SPI 状态。
- `faults` 为上电以来的锁存位。位 0–7 依次为 SPI 错误或硬件看门狗超时、同步失锁、EEPROM 无有效记录或读写失败、校准失败、调度漏帧、采集溢出、包络欠载、OLED 传输异常。
- `SYNC_SET.mode` 为 0 捕获、1 跟随、2 源。`trim` 为源或跟随模式的 1/256 周期相位微调。PA9 同时只能归一个定时器。TIM1 源输出 1 kHz 开漏参考，跟随器捕获下降沿，在 32 个有效周期后锁定，超过 4500 µs 无合格边沿则失锁停发。失锁后重发 `SYNC_SET` 重新捕获。级联需各板频率相同并校准初始相位；1 kHz 参考只补偿时钟漂移。
- `sync_t` 前 16 B 是 `device_time_us:u64, edge_tick_us:u32, flags:u32`。flags 位 0–3 为捕获有效、本次有新边沿、过捕获、PA9 高。后 16 B 是 `mode, flags, trim, applied_phase` 各 u8，随后 `drift_ppb:i32, last_edge_age_us:u32, losses:u32`。flags 位 0 为跟踪中，位 1 为失锁锁存。无边沿时年龄为 `FFFFFFFF`。

`MEDIUM` 立即重建坐标缓存，`DESCRIBE` 返回当前值。后续空间合成与镜面校准使用新声速。已提交的静态孔径保留原值，需重新提交空间源才重新合成。配置只在本次上电期间有效。等待发射触发、校准或 EEPROM 作业期间返回 `BUSY`。

### PA9 单次触发

1. `SYNC_SET` 选模式 0，保持 PA9 低。TIM1 源或跟随模式与 `WAIT_SYNC` 互斥，冲突时返回 `BUSY`。
2. 上传序列或配置包络。包络先写入至少 `prebuffer` 个样本，否则等待式 `ENV_PLAY` 返回 `NOT_READY`。等待式 `SEQ_PLAY` 用于新会话，正在使用的序列不能原地改为等待。
3. 如需联合触发，先 `MIC_START(WAIT_SYNC)`，再 `SEQ_PLAY(WAIT_SYNC)` 或 `ENV_PLAY(WAIT_SYNC)`。也可单独武装。发射 ACK 表示 FPGA 已预建首个事件表。武装完成后再送上升沿。等待期间没有自动超时，`STOP` 取消发射，`MIC_STOP` 取消采集，`ESTOP` 同时取消两者。等待时包络环不能继续消耗，放不下的整包返回 `NOT_READY`，以便接收停机指令。
4. TIM2_CH3 锁存 PA9 上升沿，中断唤醒实时任务，通过一次 SPI `FIRE` 释放预建表与采集。下一次触发需重新武装。等待式门控即使没有发射也会启动。FPGA 空闲或已预建且无活动采集时可重置载波周期起点。已有独立运行的发射或采集时保留原载波边界。

`SYNC_GET` 返回 MCU 捕获时刻。PA9 仅接 MCU，中断、在途 SPI 事务与 FPGA 载波边界都会影响启动延时。MCU 捕获时刻和 FPGA 采样原点各有计数起点，多板对齐须测量各板延迟及偏移。

## 发射

发射会话互斥。切换载体前发 `STOP`，采集独立保留。跟随器未锁定时拒绝发射。`phase` 为基波中心相位，一圈 256。`level` 为高电平时隙数 0–128，128 对应 50% 占空比。增益和相对幅度以 255 为单位增益。`rgb_t` 始终为 `r,g,b` 三个 u8。主机无需减半脉宽。

| op | 请求 | 成功载荷 |
|---|---|---|
| `20 DIRECT` | `direct_t` + 孔径数据 | — |
| `21 GUARD` | `steps:u8, brightness:u8`，可附 `master:u8` | —，步数 2–32，默认 8，亮度与全局发射增益均为 0–255，默认 255 |
| `22 RGB` | `rgb_t` | — |
| `23 STOP` | — | —，异步淡出、关灯、释放 Arena |
| `28 SEQ_BEGIN` | `sequence_t` + 局部源核 | — |
| `29 SEQ_WRITE` | `offset:u32` + 1–1084 B | — |
| `2A SEQ_PLAY` | — | —，采用完整的新序列 |
| `2B SEQ_RATE` | `scale_q16:u32, ease_ms:u32` | —，0–16 倍，65536 为原速，0–60000 ms |
| `2C SEQ_TRANSFORM` | `offset:position_t, mdeg:i32[3]` | —，绕 X、Y、Z 旋转后平移 |
| `2D SEQ_TARGET` | `node_t` | —，更新单节点空间序列 |
| `30 ENV_BEGIN` | `envelope_t` + `direct_t` + 孔径数据 | — |
| `31 ENV_PLAY` | — | —，等待预缓冲就绪后供数 |
| `32 ENV_FEED` | 1–1088 个 u8，0–128 | 成功无 ACK，失败返回错误 |
| `33 ENV_STATUS` | — | `buffered:u32, fifo:u16, started:u16, servo_ppm:i32` |

`GUARD` 的两字节形式保留当前 master。三字节形式按 `round(gain × master / 255)` 合并发射增益，作用于直通、序列和后续入 FIFO 的包络样本。固定孔径的使能掩码保持不变。已经进入 FPGA FIFO 的样本不会重新缩放。亮度单独控制 RGB。等待发射触发期间禁止改动护栏。

FPGA 对所有模式统一使用 `increment = ceil(128 / steps)`。从静音启动，每载波周期提高脉宽上限一个增量，实际脉宽取目标值与上限的较小值。对于不能整除的步数，可能提前到达满幅。`STOP` 从当前峰值逐周期降低上限，ACK 表示已提交淡出。重新装载前等待 `STATUS.link` 位 0 为 1。淡出期间请求可能返回 `BUSY`。`ESTOP` 立即清零。

`direct_t` 为 8 B，依次为 `kind, options, gain, count` 四个 u8，`rgb_t` 和一个保留字节。options 位 0 `CALIBRATED` 对原始孔径施加静态相位、增益与坏道屏蔽，位 1 `LINEARIZE` 使用 `round(256/π × asin(level/128))`，位 2 `COLOR` 更新 RGB。空间合成固定使用校准。`source_t` 为 `x_um,y_um,z_um` 三个 i32、`amp,phase` 两个 u8、`reserved:u16`，共 16 B。

| kind | count | 数据 |
|---|---:|---|
| 0 RAW | 0 | 84 对 `phase:u8,level:u8`，共 168 B |
| 1 PHASE | 0 | 84 个相位，复用当前原始电平，停机后电平为 0 |
| 2 SPACE | 1–8 | `source_t[count]`，复权重相加后限幅 |
| 3 PLANE | 0 | 空，仅 `ENV_BEGIN` 可用，校准平面波 |

在包络会话里，`DIRECT` 只更新相位页。可传 PHASE 原始相位或 SPACE 空间源，要求 `gain=255`，options 仅允许 `CALIBRATED`。原始相位按选项叠加校准相位，空间源采用渲染结果的相位。掩码、标量流、RGB 及 FIFO 位置保持不变。完整的新页只在载波边界交给构建器。

`sequence_t` 为 24 B。依次为 `kind,options,interpolation,kernel` 各 u8、`count,hz` 两个 u16、`loops,step_us,max_speed,max_accel` 四个 u32。`count` 为节点数。`hz` 为 1–10000 的请求更新率，`step_us` 为 25–1000000000 的节点间隔。更新时刻为 `floor(k × 1000000 / hz)` µs，保留周期余数。实际可用更新率取决于源数、孔径变化量和收发带宽，监测 `missed`。`loops=0` 无限，速度 µm/s 与加速度 µm/s² 为零时不限制。位 3 `KEEP_PHASE` 在热替换时保留归一化进度，位 4 `HOLD_LAST` 每遍有 `max(count−1,1)` 段，有限循环结束后保持末节点。未置位时每遍有 `count` 段，末节点插值回起点，有限循环结束后淡出。

- SPACE 紧跟 1–8 个 `source_t`，其中坐标为局部偏移，amp 为相对幅度，phase 为相对相位。Arena 每步 `node_t` 为 `position_t` 12 B、`amp:u8`、`rgb_t` 共 16 B。插值 0 跳变、1 线性、2 Catmull-Rom。速度与加速度限制作用于变换后的轨迹中心。
- RAW 和 PHASE 令 kernel、速度、加速度和 COLOR 位均为 0，无源核。Arena 每步分别为 168 B 或 84 B。PHASE 序列用统一电平 128。插值 0 保持、1 最短圆弧相位与线性电平，半圈相位差取 −128。
- `SEQ_WRITE` 仅上传步骤区，offset 从 0 严格递增，允许任意字节边界。未传完不能播放。旧序列与待替换序列总字节数不得超过 `arena_bytes`。64 KiB 可单独存 4096 个空间节点、390 个全孔径关键帧或 780 个相位关键帧。
- `envelope_t` 为 `input_hz:u32, output_hz:u16, prebuffer:u16`。输入 1000–192000 Hz，输出为 `carrier_hz` 或 `floor(carrier_hz/2)`，也接受 40000/20000 作为全速/半速选择符，FIFO 每一/二个实际载波周期取样，预缓冲 32–32768 个输入样本。固定孔径非零电平表示启用。建议配置后立即 `ENV_PLAY`，随后连续 `ENV_FEED`。线性重采样需要后一输入点，结束时可补零。填充度伺服按输入样本折算 MCU 环与 FPGA FIFO 的总占用，目标为 prebuffer，Q16 低通，最多 ±2000 ppm。运行时环满会暂停 OUT 重挂，主机需允许写入阻塞。未启动且环满时返回 `NOT_READY`。清空会话前不要依赖端点中尚未处理的数据。

## 四麦相干传感

| op | 请求 | 成功载荷 |
|---|---|---|
| `40 MIC_START` | `sense_t` 8 B | —，清空之前的捕获并启动或武装 |
| `41 MIC_STOP` | — | —，停采并复位 |
| `42 MIC_READ` | `base:u8, count:u8` | 门控数据，按零基索引读，未完成为 NOT_READY |
| `43 MIC_DATA` | 设备主动发送 | `stream_t` 12 B + 连续数据 |
| `44 MIC_ORIGIN` | — | `origin_us:u32`，本次会话首次成功读门或首包入队后可读，其他情况为 `NOT_READY` |

`sense_t` 为 `start:u16, step:u16, width:u8, count:u8, flags:u8, reserved:u8`。flags 位 0 为连续流，位 1 为基带密度。宽度 1–64，门数 1–64，`step>=width`，单位均为载波周期 `T = 1e6 / DESCRIBE.carrier_hz` µs。普通门控从下一次提交孔径或取出包络样本所对应的 Bank 切换开始计时，内部斜坡刷新不重复触发，第 k 门覆盖 `[start+k×step, start+k×step+width)`。一次武装只采一组，可重复按索引读回。重发相同的直通帧也会触发。连续模式从下一载波周期边界开始，忽略 start、step、count 的调度含义，仍须传入合法值。

- I/Q 每帧 16 B，八个 i16，顺序 `I0 I1 I2 I3 Q0 Q1 Q2 Q3`。密度每帧 8 B，四个 i16，顺序 `D0 D1 D2 D3`。每路按 4 MHz 做 ±1 累加，绝对值上限 `ceil(4×T×width)`。通道 0、1 对应 data_0 的高、低半周期，2、3 对应 data_1。开机等待约 10.24 ms 后以 200 kHz 预热，约 30.72 ms 切入 4 MHz。`link` 位 4 未置位时返回 `NOT_READY`。
- `stream_t` 为 `first:u32, origin_us:u32, count:u8, flags:u8, width:u8, overflow:u8`。first 与帧头 seq 相同，按本次会话已出队帧数从零累加。第二字段语义已改为采集启动边界锁存的 FPGA 1 MHz 原点。本次会话每包相同，SPI 和 USB 排队不影响它。
- 未溢出时，包内第 j 帧积分窗口起点为 `origin_us + (first+j) × T × width` µs。门控第 k 门起点为 `origin_us + (start+k×step) × T` µs。索引从零开始。每个窗口长度为 `T × width` µs。32 位原点约 71.6 分钟回绕，长会话应在主机扩展帧索引和时间计数。原点表示载波触发边界，PDM 采样边沿、麦克风群延时及绝对时钟误差须另行标定。
- I/Q 环深 64 帧，密度环深 128 帧。满时保留旧帧、丢弃新帧并锁存 overflow，需重新启动采集清除。溢出后 first 无法表示丢失的样点数。上行以 16 个载波周期为组包目标，单包最多 320 B 采样数据，即 20 帧 I/Q 或 40 帧基带。主机停读可能造成驱动缓冲丢字节。若出现帧失步、序号跳变或 overflow，请标记数据中断，停止采集、排空接收队列再重新开流。名义 40 kHz 且 width=1 时纯数据为 640 或 320 kB/s，需为 USB 帧头、控制通信及反向流量保留带宽。

## 校准与 EEPROM

| op | 请求 | 成功载荷 |
|---|---|---|
| `60 CAL_START` | — | —，异步镜面回波校准 |
| `61 CAL_STATUS` | — | `cal_status_t` 112 B |
| `62 CAL_READ` | — | `trims_t` 256 B，当前生效记录 |
| `63 CAL_COMMIT` | `trims_t` | —，异步写入 |
| `64 RES_START` | 空/00 自动保存，01 只测不写 | —，异步整板谐振扫频，会发射 |
| `65 RES_STATUS` | — | `resonance_t` 32 B |

`DESCRIBE` 字节 12 的 u32 是当前生效的整板载波 Hz，未标定时为 40000。连接、代数变化后先读它，再计算波长、相位、测距和采样率。扫频期间仍报告作业前的工作频率。旧 FPGA 不支持调频时禁止启动发射。旧 MCU 对 64/65 返回 UNSUPPORTED。

扫频须停采、停发，SYNC_SET 为 0，反射板与发射面平行且静止，建议约 100 mm。先测距离，逐个启用阵元以电平 8 发送反相对，扣除早窗基线并按 PDM 积分时间归一。对所有接收路的差分复幅取功率和，在阵元之间取均值再开根号。只求一个峰，不改相位表。36–44 kHz 每 250 Hz 粗扫，峰值附近 ±250 Hz 每 25 Hz 正反扫，独立复测 40 kHz 和候选峰。无回波、峰落在边缘、重复性不足、有效 RX 少于两路或覆盖少于 70 道时不写。ESTOP 可取消探测；进入写入阶段后等待提交完成。成功时恢复工作状态并回读 DESCRIBE；只测、失败或数值不变不增加代数。

`RES_STATUS`：`state, progress, quality, receivers` 四个 u8；`saved_hz, test_hz, best_hz` 三个 u32；`score, peak, nominal, distance_mm` 四个 f32。saved_hz 为 EEPROM 值，0 表示未标定。test_hz 和 score 是最近完成的点，best_hz 和 peak 是候选频率和幅度，nominal 是 40 kHz 的幅度，均为相对回波，不是 SPL。receivers 低四位标示当前有效 RX。状态序号同 CAL_STATUS，2 粗扫、3 细扫、4 复测、5 成功、6 失败、7 写入。quality 位 1–7 依次为接收覆盖、峰位、EEPROM、信号、几何、复测、采集或取消。STATUS.mode=4 表示校准中，具体结果轮询对应的状态接口。

校准或提交前先停发并停采。校准使用独占租约，将硬件斜坡增量设为 16，探测电平上限为 16，忽略用户发射增益。作业结束后恢复用户护栏。应答表示任务已接收，查询状态并确认 generation 更新后再使用新记录。状态为 `state, progress, quality, dead` 四个 u8，`distance_mm, rms_deg, gain_db` 三个 f32，`amplitude[84]` 以 128 表示中值，`bad[11]` 每字节低位在前，第 i 道在 `bad[i/8]` 的第 `i%8` 位，最后一个字节 `receivers` 的位 7 表示已完成接收路初筛，置位时位 0–3 分别表示 RX0–RX3 通过初筛（至少 10 个有效配对）。位 7 为零表示未提供此信息，不能解读为零路。初筛通过不代表最终质量合格。state 0–7 依次为空闲、等待、测量、求解、验证、成功、失败、手工写入。quality 位 0、1、2、4、5、6、7 分别表示覆盖或耦合不足、麦克风不足、残差过大、坏道过多、几何异常、聚焦验证失败、采集失败。

`trims_t` 依次为 84 组 `phase,gain,enabled` 三个 u8、`rgb_gain:rgb_t` 和保留零字节。enabled 为 0 或 1。写入 AT24C16 的记录为 `magic:u32=0x52484D55, generation:u32, trims_t, saved_hz:u32, crc:u32, commit:u32=0xA55A38C3`。副本起点 0 和 1024。CRC-32/ISO-HDLC 覆盖前 268 B。兼容读取旧 0x38484D55 记录（无 saved_hz，CRC 覆盖 264 B），下次提交时迁移。设备管理代数与提交标记，主机只提交 trims_t。

## 内部 SPI1

Mode 0，42.5 MHz，MSB first，CS 低覆盖整笔事务，事务间保留至少 8 个 64 MHz 周期。命令为 `op:u8, flags:u8, seq:u16`，数据从字节 4 起，短帧补零到 12 B。MISO 起始 12 B 为 `08, link, fill_lo, fill_hi, ready, accepted:u16, time_us:u32, pads`。fill 使用 11 位以区分 0 与 1024，fill_hi 位 3 为上次帧格式错误，位 4 为看门狗超时锁存，位 5 为预建完成。`MIC_READ` 用 `origin_us` 代替 `time_us`，其他命令返回实时计数。超时后只有完整硬停 `TX_STOP(flags=0)` 可以重新建立会话，旧帧、心跳和其他命令均不能解锁。MCU 在失联后清空输出缓存并停止采集，须由主机重新启动。accepted 是前次已接纳的命令序号。pads 低两位只读保留焊盘电平。link 位 0–7 依次为构建信用、运行、公共电平模式、PLL LOCK、麦克风唤醒、麦克风溢出、门控完成、包络欠载。

| op | flags | MOSI 数据 |
|---|---|---|
| `00 STATUS` | 0 | — |
| `01 TX_FULL` | 位 0 附 GRB，位 1 仅暂存固定孔径，位 2 预建并等待 | 84 对中心相位与电平，可追加 3 B GRB |
| `02 TX_PHASE` | 0 或位 1（固定孔径） | 84 个中心相位 |
| `03 TX_RGB` | 0 | 3 B GRB |
| `04 TX_STOP` | 0 硬停，1 淡出 | 清灯，停发后清电平 FIFO |
| `05 MOD_CTRL` | 位 0 使能、1 高速、2 预建并等待 | 相位偏置 u8 |
| `06 MOD_FEED` | 有效字节数，0 表示全部 | 标量电平 |
| `07 MIC_CTRL` | 位 0 启用、1 连续、2 基带、3 等待触发 | start、step−width 各 u16，width、count 各 u8 |
| `08 MIC_READ` | 门控起始索引，连续时忽略 | 字节 4 为帧数，MISO 从字节 12 起返回数据，连续模式仅在帧数与实际长度匹配的事务结束时出队 |
| `09 SET_RAMP` | 脉宽增量 4–64，越界取 16 | — |
| `0A FIRE` | 0 | —，释放预建表与等待的采集 |
| `0B SET_CARRIER` | 0 | Hz:u16，36000–44000，仅空闲时；下一事务确认 accepted |

首字在引导字节期间预读，后续字在移出当前字时预取。发射孔径指令在 CS 上升沿提交，事件表仅在载波边界切换。`MOD_FEED` 按收到的有效字节入队。
