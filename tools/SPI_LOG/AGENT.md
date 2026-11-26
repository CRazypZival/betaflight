# ASCENT：SOC 黑盒子开发记录（agent 交接文档）

更新：2026-11-19。以下历史记录有过期结论，以本节、当前需求和代码为准。

## 当前实现：ASCENT诊断与debug模式隔离（2026-11-19）

- ASCENT驱动不再读写公共 `debug[]`；`blackboxUpdate()` 不再覆盖槽4/5。
  黑盒子按原来的 `debug_mode` 和字段开关采集debug数据。
- 发送、丢弃、超长帧和重试复用已有stats；新增 `status`、`blackboxState`、`blackboxMode`，
  CLI `ascent` 可查看，`ascent reset` 保留这些状态。旧SWD脚本应改读stats，不能再依赖debug槽。
- status沿用原诊断数字：0未初始化、1初始化中、2 CS不可用、3 SPI不可用、4配置中、7就绪、
  8 DMA超时、9 DMA不可用、10头溢出、11包界错误。blackbox状态/模式编号保持原枚举。
- 驱动/ESP参考端ASan/UBSan回归通过；blackbox 13项、blackbox-ascent 14项通过，
  1项可选导出测试跳过。覆盖debug槽不被覆盖、独立诊断计数和清计数后保留故障状态。
- CADDXNEXUS编译通过，固件 `obj/betaflight_2026.6.2_STM32G474_CADDXNEXUS.hex`，SHA256：
  `bd8375f91daefa5ae52a28cd2a4da7a7e027918aa7b7c57995bc804bf104e6e2`。本轮未烧录硬件。

## 当前实现：低PID下保留P帧（2026-11-17）

- 固定4ms封包会早于低PID频率下的下一条P帧，导致DATA包只有I帧。现在封包等待为
  `max(4ms, P帧周期)`，最长16ms；P帧关闭时等4ms。周期按 `targetPidLooptime × P间隔`计算。
- 包达到247字节、下一帧放不下或记录结束时立即封包；帧不拆分。队列暂时为空不会封包，
  也不会单独触发I帧。当前包封口并提交发送队列后，下一包从I开始。
- CADDXNEXUS已编译、经CMSIS-DAP/SWD烧录并校验，SHA256：
  `4adb3946f0be1f34aa8b2368c7ed52f8c3a0a8ba29954ca75b8e9816d8475dfd`。
- 驱动ASan/UBSan回归通过；Blackbox Ascent 13项通过、1项可选导出测试跳过。
  Explorer解码回归120组、11377包、38634个采样通过，含低频P帧、帧边界和丢包后解码检查。
- 实机分频9–16均持续发送DATA，ACK=1、丢包=0、DMA超时=0，等待值4.5–8ms；较高频分频也确认可发送。
  测试后已恢复 `blackbox_mode=NORMAL`、`pid_process_denom=4`、`blackbox_sample_rate=1/4` 并退出CLI。
- 本轮未生成新的VRX `.bbl` 文件，实机录制文件仍需验证P帧解码。

## 当前实现：ACK 超时与逐字节编码路径（2026-11-12 晚）

本轮按用户决定：默认包间隔 1000→**100us**（运行时可调），SPI 时钟保持 BF 规则不动
（`ASCENT_SPI_SPEED_HZ` 仍为 8000000）。

1. **ACK 超时 200ms → 100ms**。实测头 ACK 往返约 2ms（1ms 间隔 + 一次 DMA 事务），
   100ms 仍有 50 倍余量。此前的 349ms 级 `gap_max` 就是多次 200ms 超时叠加的结果
   （实机 `ack_fail=14`、`retry=14`，最坏 14×200ms≈2.8s 纯等待）。
2. **逐字节编码快速路径**。`blackboxWrite()` 每字节一次，1kHz 记录下约 3 万次/秒。
   新增 `ascentWriteByte()`（由 `ascent.h` 的 inline 改为外部函数），并在
   `ascentBeginFrame()` 预计算 `frameWritePtr/frameWriteEnd`，字节写入变为
   "判空 + 边界比较 + 存字节 + 长度++"，不再每字节重复设备就绪/帧打开/丢弃三连判断。
   `ascentEndFrame()`、`ascentCancelLog()` 与超长帧分支都会清空这两个指针。
   批量 `ascentWrite()` 也走同一缓存，超出边界时回退到检查路径保留原有超长帧语义。
3. SPI 分频未改。G4 的 `spiCalculateDivider()` 以 `SystemCoreClock/2`=84MHz 为基准，
   而 SPI 实际由 168MHz PCLK 驱动，故请求 8MHz 实得 **5.25MHz**（168/32）。
   实测 `dmaMax` 64us（20B 轮询）/ 400us（256B 包）互相印证。VTX 暂不支持更高速率，
   故保持现状。若将来放开：请求 10500000 会得到真正的 10.5MHz（divisor 16）。

### 实测数据（42688P 板，SWD 直读）

- 采样率换算（同字段集，I≈58.6B、P≈32.3B、平均 37.6B/帧）：
  1/16≈18.8kB/s，1/8≈37.6kB/s（实测 37.3，零丢包），1/4≈75kB/s（实测送达 68–70，丢 11%），
  1/2≈150kB/s，1/1≈301kB/s。**当前链路天花板约 68–70kB/s，等效最高约 1.7–1.8kHz。**
- bbl 解码：G0004（1/8）36.1s/35764 主帧/991Hz/37.3kB/s；G0003 984Hz/38.1kB/s；
  G0002（1/4，饱和）1410Hz/51.9kB/s。1/4 时环形缓冲打满 4095/4096、丢 3323 主帧。
- ASCENT 任务本身不是瓶颈：SWD 读到周期 126us、`maxExecutionTime` 36us、
  `lateCount` 11159/4211172（0.26%）。
- 仍待查：`log_overruns`（8kHz 下编码最坏 217us > PID 125us 预算）会推高 `late`，
  进而触发 OSD 的 `ARMING_DISABLED_LOAD`。

### 验证

- 固件 Nov 12 2026 构建，HEX SHA256 `895877464b7d2407bd68dc7eddfae8331b0974470ed1fc5cf870397fccfebd42`。
- `make test` 68 个套件全 PASS，0 失败。
- 驱动独立测试 18 项全 PASS（含改后的 ACK 100ms 断言）。
- 120 组编码器/驱动 packet 回归产物已生成（`/tmp/ascent-packets-opt2`，120 个非空 .packets）。
  标准 Explorer 解码本轮未跑：本地无打包版 `flightlog_parser.js`，需另行提供后复测。
- **本轮未实机烧录验证**（用户设备已断开），ACK/编码两项待 42688P 板接回 SWD 后复测
  `gap_max`、`retry`、`log_max`、`log_overruns`。

## 包间隔实测与实飞前整理（2026-11-13）

默认包间隔 1000→**100us**。间隔做成运行时可调（`static uint16_t frameGapUs` +
`ascentSetFrameGap()`/`ascentGetFrameGap()`），CLI `ascent gap <us>` 可现场改，
`ascent reset` 清计数。钳位下限 50us。默认值同时是编译期默认（ASCENT_FRAME_GAP_US）。

### 间隔扫描结果（重要：必须看非饱和态）

1/8（1kHz，不丢包）下扫描，3 轮重复，方差极小：

| 包间隔 | 实发包率 | 送达 | 字节/包 | 丢包 |
|---|---|---|---|---|
| 50us | 903–935 pkt/s | 52.0–52.6 kB/s | 56–58 B | 0 |
| 80us | 901 pkt/s | 53.1 kB/s | 59 B | 0 |
| 120us | 728 pkt/s | 49.7 kB/s | 68 B | 0 |
| 300us | 563 pkt/s | 45.7 kB/s | 81 B | 0 |
| 1000us | 462–465 pkt/s | 42.0 kB/s | 91 B | 0 |

**拐点在 80–120us**：50 与 80 几乎相同，说明此时限制已不是间隔而是每包固定
DMA(400us)。收益是包率翻倍(462→903)但字节率只 +24%(42.0→52.1kB/s)，因为包变小、
包头开销占比上升。等效采样率约 1.1→1.4kHz。

**1/4（饱和）下扫间隔完全无效**：50us 到 2500us 都是 240pkt/s / 56.6kB/s / 丢16-17%。
环形缓冲始终满，瓶颈不在发送节拍。

### 测量陷阱（务必记住）

- CLI 模式（`cliMode`）会让 `blackboxUpdate` 整个跳过，期间不记录，计数全 0。
- `ascent gap` 后执行 `exit` 会触发重启，RAM 里的 `frameGapUs` 复位回默认值。
  必须用 SWD `mwh` 直接写 RAM（符号 `frameGapUs`）并读回确认，不要停在 CLI。
- `mdw` 多行输出要按地址逐行解析，只匹配首行会漏字导致误判 read-fail。

### 实飞前整理

- `blackbox_io.c` 删除了 `blackboxWrite` ASCENT 分支里的 `debug[1]++`。它会冲掉
  `DEBUG_SCHEDULER_DETERMINISM` 槽 1（任务号），此前读到的 3227 等假任务号即源于此。
- `tasks.c` 移除了误加的 `blackbox/blackbox.h`（回退编码任务改动后的残留）。
- `ascent_test.c` 中硬编码的 1000us 断言改为读取 `ascentGetFrameGap()`，改默认值不再
  导致测试失效。
- 任务 ID 审计：`TASK_ASCENT` 插入使 `TASK_MAIN` 之后所有枚举后移 1，但全部由编译器
  解析；唯一持久化为数字的是 `scheduler_debug_task`（默认 0 = TASK_SYSTEM，不受影响）。

### 验证

- 固件编译零警告，FLASH1 444047/507904，RAM 103104/126976。
- `make test` 68 套件全 PASS。
- 驱动独立测试 18 项 PASS（含改用 `ascentGetFrameGap()` 的间隔断言）。
- 120 组 packet 回归 + 标准 Explorer 解码：11628 包、38645 采样、685 包含多 I，
  丢包后 I/P 字段全部一致。

## 前版：实机（CADDXNEXUS + VTX/VRX）吞吐定位（2026-11-12）

- 环境升级为实机：VTX/VRX固件已支持ASCENT黑盒子，不再是F405Wing+ESP32参考端。
  SWD(CMSIS-DAP HID后端) + USB VCP 已接入，完成烧录与实机测试。
- **板上配置踩坑**：保存的 resource 里 `SPI_SCK/SDI/SDO 2 = NONE`，覆盖了 config.h 的
  PB13/PB14/PB15，`spiPinConfigure` 不给 SPI2 绑引脚，`spiSetBusInstance()` 失败，
  `debug[0]=3`，驱动整个从未启动。用 `resource SPI_SCK 2 B13` 等三条命令修复。
  这是“SPI发不出数据”的第一层原因，与吞吐无关。
- **35kB/s 不是SPI上限，是1/4采样率下编码器产出**。SPI侧证据：`idleStarved` 与
  数据包数近似相等（说明发送任务每次去取包，环形缓冲都是空的），`drop=0`、`dma_timeout=0`、
  完成时间 `dmaMax` 约0.4ms、`gapMax` 常在1~2.6ms，总线明显空闲。
  实测 1/4 采样率稳定 35.7kB/s / 406包每秒，改 1/1 采样率后到 110kB/s / 522包每秒，
  此时 `idleStarved` 仍约等于包数，说明再往上就受编码器限制。
- 本轮驱动/调度改动两项（均已实机验证）：
  1. CRC8 DVB-S2 改查表（256项，poly 0xD5）。每包组帧和校验各算一次CRC，逐位循环是
     组包最坏耗时的主因。结果：`update_max` 227us→85~120us，`log_max` 同步下降。
     表与原逐位算法在2万组随机数据上逐一比对一致，协议不变。
  2. 发送状态机从 `TASK_MAIN`（1kHz）移到独立 `TASK_ASCENT`（gyro周期，即3200Hz，
     优先级MEDIUM）。原任务周期1.25ms，而“DMA(~0.3ms)+完成后1ms间隔”约1.26ms，
     每个包都要再多等一个tick，实测只有约285包每秒。移出后1/1采样率下提升到约522包每秒。
  3. 顺带：`TASK_MAIN` 不再承担ASCENT，SD/flash 清理与组包耗时解耦。
- OSD 上的 `CPU OVERLOAD` 来自 `getCpuPercentageLate() > cpu_late_limit_permille`
  （默认10‰），命中即置 `ARMING_DISABLED_LOAD`，后果是**无法解锁**，不只是提示。
  1/4采样率实测 `lateTaskPercentage` 为 0~3‰，已低于阈值；1/1 采样率长跑时约 5~9‰，
  逼近上限。用户默认的 1/4 配置留有余量。若后续提高采样率，需重测该项。
- 实机验证数据（CADDXNEXUS，SWD统计直读 `stats.lto_priv.0`，避免16位回绕）：
  1/4：35.4~35.7kB/s、406包/s、丢包0、DMA超时0、队形错误0、`late` 0~3‰；
  1/1：108~110kB/s、459~522包/s、丢包0，但 `latePermille` 可达 11‰。
  HEADER：`ack_ok=1`、`ack_fail=9~10`、`retries=10` 后稳定，头最终被VRX确认，
  之后不再重传。头阶段的重试属预期，不是故障。
- 编译：Nov 12 2026，RAM 103072/126976，FLASH1 443323/507904。
  单测 `make test` 全绿（68个套件PASS，0失败）。
- 板上当前配置（飞行测试前）：`blackbox_device=ASCENT`、`blackbox_mode=NORMAL`、
  `blackbox_sample_rate=1/4`、`debug_mode=NONE`，SPI2 引脚已恢复。
  出厂配置备份 `/tmp/nexus-test/config-before.txt`。

## 前版实现：1ms间隔与两端计数（2026-11-11 下午）

- 用户已关闭部分日志字段，本轮不改板上配置、不烧录。目标仍为CADDXNEXUS。
- 包间隔3000→1000us；SPI段完成回调在CS释放后记录时间。发送任务从该时间算间隔和
  HEADER结束后的200ms ACK等待，到期可在处理完成的同一次调度发送下一包。
  不再把“下一次任务发现DMA完成”的延迟叠加进间隔；保留异步DMA和100ms故障保护。
- CLI新增 `ascent`，32位累计计数自启动保留：DATA/HEADER完成发送包数及日志字节、
  排队包数/字节、缓冲高水位、满环丢包/主帧、单独丢弃状态帧、超长编码尝试、
  头重传/有效ACK/接收校验错误/DMA超时/包界异常。数据发送数在DMA完成后处理时更新。
  gap_min/max包括空闲；update_gap_max包括调度延迟；log_overruns仅统计blackboxLogIteration
  耗时超过targetPidLooptime，不等于整个PID任务超时。CLI进入后影响调度，不作为实时带宽测试。
- 驱动只扫描最多247字节寻找包界；损坏时debug[0]=11停用，避免重复全环扫描。
  完成中断已发生但任务延后、或总线被别的设备占用，不误报本事务DMA超时。
  真实DMA超时计一次，保留缓冲供迟到中断使用。时间戳32位回绕回归通过。
- ESP参考端：接收DATA/HEADER和成功写入DATA分别统计；新增CRC/长度/截断、序号缺口/
  重复、拒收、满存储、写入/长度保存失败、ACK生成、处理/写入最大耗时及超过1ms次数。
  先排队接收缓冲，再每秒串口打印RX。等待事务1秒超时只记数，继续等原事务，不重复排队。
  仍是同步flash参考实现，每16次保存长度可能阻塞；本轮未改存储架构，不代表真实VTX/VRX实现。
  seq缺口为模256推算，包含HEADER；不能精确推断重启、乱序或长串丢包。
- 验证：传输两侧33项ASan/UBSan通过；blackbox12、encoding4、OSD25通过。
  实际编码器/驱动120组标准Explorer回归：11628包、38645主帧、685包有多个I；
  所有字段与输入一致，逐包独立/单包丢失/连续3包丢失后剩余I/P字段一致。
  模拟DMA时序只用于回归，不当作实板吞吐。证据 `/tmp/ascent-1ms-{tests,unit,decode}.log`。
- CADDXNEXUS编译通过：Nov 11 2026 14:37:27，RAM102944/126976、FLASH1 442871/507904。
  HEX SHA256 `5fdf1715b8572b3ce3f9e8de53a3875fa4947c02fc41393e6559353026478d5c`。
  ESP32-S3/IDF5.4.3编译通过；激活脚本复用既有环境，构建需用该环境的 `python`，
  `python3`路径与已有CMake缓存不同会被IDF拒绝。证据 `/tmp/ascent-1ms-{build,esp-build}.log`。
  packs固件、协议、增量源码同步；此次1ms版本未进行实板验证。

## 前版实现：每包I起头，保留原定时I（2026-11-11 上午）

- 本轮目标 CADDXNEXUS。按最新需求恢复原版约32ms定时I、原采样点和低速回退；
  包首P改编码为I，包内原定时I保留，不重置定时周期，不固定每包P数。
- 编码帧先进入247字节暂存区。封包时整包提交环形缓冲，驱动只按已确定包界发送。
  P装不下则当前采样重编码为I；新I重置两级预测历史，失败编码不推进历史。
- 保留包尾最后一个采样点，状态帧溢出时把这个尚未发送的采样改成I、连同尾部状态
  移入下一包，不重复采样。结束事件也走此路径。仍装不下则整帧丢弃，下次主帧强制I。
  环形缓冲满丢整包，下一包仍自带I；CRC、8bit、256字节事务、3ms间隔和头协议不变。
- 主机回归：blackbox 12项、encoding 4项、OSD 25项通过；驱动/ESP共25项通过ASan/UBSan。
  实际C编码器+驱动生成120组日志（125..4000us循环、五档采样率、三种字段/变化配置），
  标准Explorer解码7869包、32359个主帧；655包包含多个I，覆盖I/P/S/G/H/E和结束事件。
  每包独立解码、逐一丢单包/连续3包后，剩余I/P全部字段与完整流一致；采样点、时间、
  原定时I、包界、最大247字节通过。高速满缓冲场景确有丢包，不承诺无损。
- 复测：`python3 src/test/unit/ascent_packet_test.py --output /tmp/ascent-packets`。
  标准解码使用 `src/test/unit/ascent_packet_decode.mjs`，传入输出目录及打包后的原版
  Explorer `flightlog_parser.js`。本轮Explorer提交 `e179902df4e38f24d4b61f114bf856a196c995be`。
  证据 `/tmp/ascent-packet-{build,decode}.log`、`/tmp/ascent-driver-tests.log`、
  `/tmp/ascent-nexus-{build,final-tests}.log`；临时文件可能被系统清理。
- CADDXNEXUS固件时间 Nov 11 2026 12:07:29，SHA256：
  `5fea87ee2817c686157f71a56660cfa5f7756b12560973356847efe6536a2975`。
  RAM 102816/126976，CCM 2520/4096，FLASH1 441729/507904字节。
- 仅USB实板：`/dev/cu.usbmodem2074319F59461`，已DFU烧录并回读新版本。
  dfu-util写入完成，leave阶段返回get_status错误，但设备已正常启动。
  原配置 blackbox_device=NONE、SPI2引脚NONE。临时启用PB13/PB14/PB15、ASCENT、ALWAYS，
  全程未解锁；无接收端时保持WAIT_HEADER=16，debug[0]=7，重传计数持续增加，
  30秒USB查询无超时，未出现DMA故障。不代表SPI接收、DATA实机或VRX落盘已验证。
  原始完整配置及512KB Flash备份：`/tmp/nexus-before-packet-20261111.{txt,bin}`；
  USB证据 `/tmp/nexus-packet-usb-20261111.{log,json}`。测试后恢复原配置。
- 交付固件位于 `packs/AIO/betaflight_2026.6.2_STM32G474_CADDXNEXUS_bbt.hex`；
  两侧相关源码及测试位于 `packs/CADDXNEXUS-source.tar.gz`，说明见 `packs/AIO/CADDXNEXUS-bbt.txt`。
  G473/F405本轮未编译、未烧录；用户删除的分析脚本不恢复。

## CADDXNEXUS 上锁后无MSP回复（2026-11-09）

- UART4经CMSIS-DAP双向连接电脑，替代VTX；USB同时查询MSP_STATUS/STATUS_EX。
  USB `/dev/cu.usbmodem2074319F59461`，UART4 `/dev/cu.usbmodem11201`，115200。
  UART4配置131073（MSP+VTX_MSP）；实机blackbox_device=ASCENT、osd_stat_bitmask=14124。
- 原固件Nov 9 2026 17:39:55：解锁两端ARM=1，上锁时USB回复和UART4 OSD同时停止。
  不是仅VTX识别失败。未接SWD，未取得Fault寄存器现场。
- 定位：`osdGetBlackboxStatusString()` 未处理ASCENT容量，设备就绪时除以0。
  原ELF的`osdRenderStatsContinue`在0x08048612生成UDF #255，触发异常。
  关闭OSD可正常上锁；恢复OSD、仅清除黑盒子统计bit12（14124→10028）也正常。
- 修复`src/main/osd/osd.c`：无本地容量的设备显示OK/FAULT；容量为0时禁止除法。
  FLASH/SD有有效容量时保留百分比。没有改变UART MSP的ARM状态格式。
- OSD单测25项通过，含ASCENT就绪/不可用的上锁统计；CADDXNEXUS编译通过。
  固件`obj/betaflight_2026.6.2_STM32G474_CADDXNEXUS.hex`，Nov 9 2026 18:00:20，
  SHA256 `c38aa65cdfc96e37df6c6b820947b5abfcc651460cd5e62243a8a81040637aaf`。
- 原配置 `/tmp/nexus-config-before-20261109.txt`；抓包
  `/tmp/nexus-uart4-{arm-test,osd-off,blackbox-stat-off}-20261109.jsonl`。
  本轮针对CADDXNEXUS；旧packs中的G473固件及参考包尚未同步此OSD修复。
- 修复固件已DFU烧入CADDXNEXUS，回读版本18:00:20；DFU写满后退出阶段返回
  get_status错误，设备已正常启动到新版本。已恢复OSD及原统计掩码14124。
- 修复后用户操作两轮解锁/上锁，USB/UART4的101、150回复均为0→1→0→1→0。
  第二次上锁后继续观察约49秒，两端持续响应；每端每类状态包372个，CRC错误0，
  UART4收到3105个DisplayPort包，黑盒子统计出现OK。未连接真实VTX，不代表录像端已复测。
  证据 `/tmp/nexus-uart4-fixed-20261109.jsonl`；最终配置
  `/tmp/nexus-final-config-20261109.txt`。用户手动控制解锁，全程脚本仅查询状态。

## 历史实现：ASCENT I帧频率约2.5倍（2026-11-04）

- 需求见 `ASCENT_SPI-MSP通信.md` 的“I帧频率”。仅 ASCENT 改 I 周期：
  原循环数乘2/5，取最近的完整采样点，至少一个采样点；P换成I、不额外插帧。
  低速原版仅I帧的回退保持不变。不是固定10%占比，也不叠加原32ms I帧。
- `blackboxSetLoggingIntervals()` 同时用于初始化和预发头；头中I/P间隔与正文一致。
  S间隔仍按原32ms×256；GPS另保留原循环计数。编码、预测、其他存储设备不改。
  分包/ACK/异步DMA/8bit/256字节/3ms/4字节补齐规则均不改。
- 回归：blackbox 12项、encoding 4项、传输两侧28项（ASan/UBSan）通过。
  覆盖多循环频率/采样率、采样点不增加、低速边界、非ASCENT和GPS原计时。
  F405、G473及正式ESP工程编译通过；构建与测试日志 `/tmp/ascent-rate-*.log`。
- F405 + ESP32-S3，312us PID循环，ALWAYS、未解锁电机；RAM抓包结束后写临时
  flash尾部再用esptool读取，避开串口文本导出的异常字节。前两份无v2抓包不作为证据。

  | 配置 | 头I/P间隔 | 连续I间隔 | 正文包数 | 标准解码I/P/S | 不可读循环 |
  | --- | --- | --- | ---: | --- | ---: |
  | 1/4 | 40/4 | 12.480ms | 714 | 286/2572/1 | 0 |
  | 1/2 | 40/2 | 12.480ms | 426 | 165/3119/1 | 0 |
  | 1/1 | 41/1 | 12.792ms | 422 | 76/1638/1 | 1651 |

- 前两档实际采样801.28/1602.57Hz，I约80.13Hz，占10%/5%；主帧迭代间隔均匀4/2。
  1/1目标I约78.17Hz、占1/41；吞吐丢帧后标准解码有效主帧约694Hz，不能声称无损。
  标准完整字段解码器比快速Python时序分析更严格；3200Hz以标准解码失步结果为准。
- 三档最大事务256字节，MSP CRC/长度错误、seq缺口和成功解码帧跨包数均0。
  头5778字节；故意丢首片、丢一次成功ACK，验证失败立即重传、200ms超时重传及正文门控。
  G/H/E未由实板生成；失步后的帧不在成功解码边界统计中。
- 持续回读：800Hz约35秒缓冲丢弃0；1600Hz约25秒丢弃1364→3102；
  3200Hz约30秒大量丢弃且int16回绕。三档DMA正常、超长帧0，USB保持响应。
  既有3ms间隔/吞吐限制仍在，本轮不改变正文编码或发送带宽。
- 证据 `/tmp/ascent-rate-{800,1600,3200}-v2.{raw,bbl,decode,summary.json,timing.json}`；
  调试回读 `/tmp/ascent-rate-{800,1600,3200}-debug.log`。临时文件可能被系统清理。
- 交付 `packs/betaflight_2026.6.2_STM32G474_CADDXG473-bbt.hex`，
  内嵌时间 Nov 4 2026 11:48:46，SHA256：
  `3c7befb1b3bbd979abec8363044c1baee9ab45998ca1f537be621ebf7c7f47d5`。
  G473仅编译，未烧录/实测；RAM 102080/126976，CCM 2520/4096，FLASH1 441237/507904。
  F405实测HEX时间11:48:03，SHA256：
  `b29dce87fd3c4b55a92fe090771af9d91355f0fde2a8356bdb09422191e179b6`。
- `packs/` 同步固件、BF源码、协议及两侧说明；临时抓取工程不进入交付包。
  已恢复正式ESP固件并清理flash尾部测试区；正式接收代码没有改动。
  本次配置备份 `/tmp/ascent-rate-config-before.txt`，不覆盖历史备份。
- 正式ESP恢复后，800Hz连续回读15秒：RUNNING、DMA正常、两项整帧丢弃0。
  重启后持久化长度3329831→4546412，只证明接收落盘，不代表无损。
  已恢复NORMAL、1/4、LED_STRIP和原4个LED配置；完整配置与本轮备份一致。
  证据 `/tmp/ascent-rate-production{,-debug,-final}.log`、`/tmp/ascent-rate-final-readback.log`。

## BBL 快速分析（2026-11-04）

- `analyze_bbl.py`：独立单文件，纯 Python 3.9+、只用标准库，只读检查 BBL。
  从固定版 Explorer 移植帧解码和时间/迭代号连续性规则，无 Node/npm/联网依赖。
  命令、错误码及限制见 `analyze_bbl.txt`；支持多文件、多日志、JSON 和异常字节偏移。
- `AscentG0016.bbl`：14 个前导 P；offset=6774 时间向前跳 44.130334 秒。
  Explorer 仅接受 18 个主帧、时长 0.021040 秒，计算 855.513Hz，复现显示 856Hz。
- `AscentG0017.bbl`：4 个前导 P；offset=10080 的 I 帧时间倒退 13.296841 秒、
  迭代号倒退 40306；10964 个主帧失步，offset=349112 才恢复。
  文件本身不能确定故障来自 FC、VTX 还是 VRX，优先对照缓存、顺序和会话边界。
- 两份原文件未修改。正常实板抓包 `/tmp/ascent-bench-capture.bbl` 检查无上述异常。
  `python3 -m unittest discover -s tools/SPI_LOG -p test_analyze_bbl.py -v`：13 项通过，
  涵盖回退、跳变、多日志、暂停续录、截断、缺头、32 位回绕、编码组、事件及 CLI。
  两份原文件、两份恢复副本和正常抓包共 5 份与 Explorer 结果一致；
  只重建时间/迭代号，不做各传感器数值的合理性校验。旧 Node 入口已移除。
  单文件复制到临时目录、`python3 -I -S` 隔离运行通过，无外部模块或安装依赖。
  脚本、测试、许可证和说明同步 `packs/bbl-analyzer/`；分享时只需 `analyze_bbl.py`。

## 历史实现：头确认/重传与未解锁预发（2026-11-03）

- 当前需求：`ASCENT_SPI-MSP通信.md`，线上格式见 `packs/spi-msp.txt`。
- DATA=0x5A10，HEADER=0x5A11，REQ=0x5A12，ACK=0x5A13；两方向均为 `$X<`。
- 保持 SPI 8bit、mode 0、异步 DMA、3ms 事务间隔及 CRC 后 4 字节补齐。
  CS 事务最多 256 字节，MSP payload 最多 247；正文每包 1..n 完整 I/P/S/G/H/E 帧。
- 黑盒子头单独缓存、分片，缓存上限 16384 字节，超出则停用设备（debug[0]=10）。
  HEADER 的 session/total/offset/CRC32 占 12 字节，单片最多 235 字节头数据。
  结束包头数据为空、offset=total、MSP N=12、事务长 24 字节；不是 N=0。
- ACK N=9：session u32 + 预期完整头 CRC32 u32 + status u8（0 成功，1 失败）。
  结束包 DMA 完成后开始计时 200ms；失败 ACK 立即重传，超时重传全部缓存头。
  成功 ACK 才放行正文；正文不 ACK、不重发，头与正文不混包。
  重复失败 ACK 不打断重传，成功确认后忽略迟到失败 ACK。
- REQ N=4、u32=0，仅未解锁时提前请求下一次记录的头。重复 REQ 复用会话，
  配置改变废弃旧确认、换新会话；解锁本身复用已准备的会话。
  未解锁时可通过 MSP 修改预发阶段的黑盒子配置；每 100ms 及放行正文前检查配置。
- SPI 主机必须提供时钟：空闲/等 ACK 时发 20 字节 0xFF，MISO 第 0 字节接 REQ/ACK。
  没有 MSP 查询指令；这类事务是“一次 CS 一个 MSP 包”的例外。
- blackbox 增加 WAIT_HEADER=16、HEADER_PREPARED=17；记录前不推进正文预测状态，
  放行后从完整 I 帧开始。保留原有编码、I/P 预测和采样规则。
  debug[7] 为头重传次数；其余 debug 含义见下面的历史分包记录。
- 两侧测试 `python3 src/test/unit/ascent_test.py`：28 项通过，ASan/UBSan；
  `make test_blackbox_unittest test_blackbox_encoding_unittest -j4`：8+4 项通过。
- F405 + ESP32-S3 实板：故意丢首片，结束后 ACK=1 立即重传；再丢一次成功 ACK，
  200ms 超时重传，最终成功 ACK 后才收到 DATA，飞控保持响应。
  临时 RAM 抓取 807 次事务，最大 256 字节；头 5779 字节，正文 727 包/85861 字节。
  MSP CRC/长度错误和 seq 缺口均为 0；blackbox-tools 解码 I=115、P=2852、S=1，
  无无效帧或跨包帧。G/H/E 本次未由实板生成；不代表高采样率无损。
  证据：`/tmp/ascent-bench-capture.{serial,bbl,decode,summary.json}`。
- 未解锁预发后用 MSP 将采样率 1/4→1/2→1/4，配置回读正确、三次不同会话，
  状态均为 17；复位 ESP 再 REQ，沿用最后会话。ESP 保持复位 3 秒，
  USB 响应 4..21ms、debug[0]=7；未解锁电机。证据：`/tmp/ascent-config-test.log`。
- 本机串口：ESP `/dev/cu.usbserial-A5069RR4`，F405 `/dev/cu.usbmodem0x80000001`；
  烧录 ESP 复用 460800。F405 PB3/PB4/PB5/PC14 → ESP GPIO12/11/10/13，共地 3.3V。
- 交付目标已更名 CADDXG473-bbt；不烧录、不实测 G473，由接收方测试。
  固件 `packs/betaflight_2026.6.2_STM32G474_CADDXG473-bbt.hex`，内嵌时间 Nov 3 2026 15:46:15，
  SHA256：`38cedcf68a6084e6066125d2a1ace22f1f52f8f8a59c758031e19c6f00299fbe`。
  G473 RAM 102048/126976、CCM 2520/4096、FLASH1 441165/507904 字节。
  F405 实测 BIN SHA256：`87326d38a9c123920caa9b89fe70a21b4519a2980f1710925afe0f657c676933`。
- `packs/` 同步两侧正式源码；临时故障注入/RAM 抓取工程只在 `/tmp/ascent-esp-bench`。
  ESP 参考实现本地模拟 VTX+VRX；正式 VTX 只能转发 VRX 的 ACK。
  参考实现的阻塞 flash 写入仍可能漏收；成功 ACK 表示头收齐且 CRC 正确，不保证介质写入成功。
- 已恢复正式 ESP 固件；ALWAYS、1/4 下连续回读 16 秒，状态 RUNNING、DMA 正常，
  两项整帧丢弃计数为 0，USB 响应约 3..22ms。ESP 重启后持久化长度 2852552，
  起始为 1661712 字节；只证明接收落盘，不保证完整无损。
  证据：`/tmp/ascent-production{.log,-debug.log,-restored.log}`。
- 原配置备份 `/tmp/ascent-f405-config-before.txt`；最终已保存并回读 NORMAL、1/4、
  LED_STRIP 与原 4 个 LED 配置，飞控状态 17（正式 ESP 的启动 REQ 预发头），DMA 正常。
  回读 `/tmp/ascent-final-readback.log`；全程未解锁电机。临时路径可能被系统清理。

## 历史规则：256 字节事务、完整日志帧分包（2026-10-29）

- 用户要求仅修改分包，保留 blackbox 编码、I/P 预测、I 帧周期和采样规则。
- 一次 SPI CS 事务 = 一个 MSP DATA 包；数据阶段每个包含 1..n 个完整 I/P/S/G/H/E 帧。
  日志头仍可分段，已有 CACHE_FLUSH 保证日志头发完后才进入数据阶段。
- SPI 保持 8bit。单次 CS 事务最多 256 字节，包含 MSP 头、CRC 和现有补齐；
  payload 上限 247 字节，ESP 接收缓冲同步为 256。编码、预测和采样规则不改。
- 驱动使用帧边界位图和提交指针；帧未结束不发布，发送可跨物理环形回绕，不能跨逻辑帧。
  帧超过 247 字节或缓冲不足时回滚整帧，不泄漏部分字节，不增加自定义日志编码。
- 异步 DMA、常驻段表/缓冲、3ms 间隔、CRC、命令号和现有 4 字节补齐均保留。
  之前讨论的不补齐/ESP 禁用 DMA 未实施，本轮也不改。
- debug[0] 7 就绪/8 DMA 超时/9 无 DMA；debug[2] 提交包数；debug[3] 缓冲不足；
  debug[4] blackbox 状态、debug[5] 模式（原有）；debug[6] 超长帧丢弃数。
- 无线丢包后 P 帧仍依赖历史预测；完整帧分包不承诺“只损失一帧”，不修改 I 帧频率。
- 实板使用 CADDXF405WING-balckboxtest + ESP32-S3；交付 CADDXG473-balckboxtest，G473 不做实板测试。
- 本机 ESP 已改用原生 USB 串口 /dev/cu.usbmodem114201，旧 usbserial 口不适用。
- 回归：ascent_test.py 两侧 20 项通过（ASan/UBSan、延迟 DMA）；blackbox 8 项、encoding 4 项通过。
- 两款飞控与 ESP-IDF 5.4.3 工程编译通过。G473 未烧板、未实测。
- 当前交付固件为 `packs/betaflight_2026.6.2_STM32G474_CADDXG473-balckboxtest.hex`，SHA256：
  `70116b0e236ef7e76cd30a5fb63c2c3a3113a74addf5e26504e1b942c8bf4b73`。
  构建时间戳为 `Oct 29 2026 11:46:00`，G473 未烧板。
  旧的无 `-balckboxtest` 后缀固件已从交接包移除。

### F405 实测：256 字节事务（2026-10-29）

- ALWAYS 1/4（约 800Hz）运行 50 秒，USB MSP 全程响应，RUNNING、debug[0]=7，
  debug[3]=0、debug[6]=0；1/2（约 1600Hz）运行 50 秒同样响应，DMA 正常，
  debug[6]=0，但 debug[3] 增长至 1205（45 秒采样），存在整帧丢弃。
  1/1（约 3200Hz）同样运行 50 秒，USB 全程响应、DMA 正常、debug[6]=0，
  debug[3] 大量增长且 int16 回绕，不能把负值当成零丢弃。
- ESP 临时固件仅在 `/tmp/spi-esp-capture`，先 RAM 保存前 128KiB CS 事务再导出，
  绕开正式 ESP 阻塞 flash 写入。每次事务验证长度、MSP、CRC、补齐和序号。
  用 blackbox-tools `d89f96b983d0f5c8f053acf003ee2998b02b5b0f` 解码并比较包/帧边界：

  | 配置 | 连续包数 | payload 字节 | 解码日志帧数 | 跨包帧 | 每包最多帧 |
  | --- | ---: | ---: | ---: | ---: | ---: |
  | 1/4（约 800Hz） | 988 | 117754 | 3868 | 0 | 5 |
  | 1/2（约 1600Hz） | 545 | 123808 | 4119 | 0 | 8 |
  | 1/1（约 3200Hz） | 547 | 123459 | 3406 | 0 | 9 |

  上述抓取最大事务均为 256 字节，CRC/长度错误 0、序号缺口 0，只有 I/P/S 帧。
  1600Hz 抓取为开始阶段，不能代替持续 50 秒的缓冲丢弃计数；不保证该档无损。
  3200Hz 解码主帧约 1371Hz，解码器报告 763 次循环不可读，存在预测失步；
  表中边界只统计成功解码帧，不代表全量日志可解码或全部采样均有输出。
  G/H/E 未在本次实板生成，编码入口的边界封装沿用原实现。
  解码器的未记录迭代包含降采样，不能直接当成 SPI 丢包数。
- 原始证据 `/tmp/spi256-1-{4,2,1}.serial/.bbl/.ends/.decode/.json/.summary`；
  备份配置 `/tmp/spi256-f405-before.txt`。临时路径可能被系统清理。
- F405 实测固件 `obj/betaflight_CADDXF405WING-balckboxtest.bin` SHA256：
  `3c4760e1ae048c4da2c971c16fdd73b9d42dbd7a2c0faf52e9c70e3dfc81c9ec`。
- 已恢复正式 ESP 固件并在 1/4 档记录 15 秒：飞控 RUNNING、DMA 正常，
  两项丢弃计数为 0；storage 持久化长度从 611763 增至 864881 字节。
  这只证明接收落盘，不证明参考实现无损。证据 `/tmp/spi256-production.*`、
  `/tmp/spi256-storage-{before,after}.bin`。
- 最终已保存 NORMAL、1/4 和原 LED 配置，回读见 `/tmp/spi256-final.restored`；
  全程未解锁电机。协议、两侧参考源码和上述 G473 hex 已同步 `packs/`。

### 历史 F405 实测：480 字节 payload（2026-10-27，不代表当前 256 字节事务）

- 三档分别 ALWAYS 运行 50 秒，USB MSP 全程响应，状态 RUNNING，debug[0]=7、debug[6]=0。
  800/1600Hz 档 debug[3]=0；3200Hz 档缓冲不足计数增长，现有发送调度/3ms 间隔不能保证无损。
  debug 为 int16，计数会回绕，不能把负数当成零丢弃。
- ESP 临时固件将前 128KiB CS 事务存入 RAM，再导出，绕开参考实现阻塞 flash 写入。
  每个 CS 事务校验 MSP 长度、命令、CRC 和补齐；拼接后用 blackbox-tools 解码并比较包/帧边界：
  | 配置 | 连续包数 | payload 字节 | 解码日志帧数 | 跨包帧 | 每包最多帧 |
  | --- | ---: | ---: | ---: | ---: | ---: |
  | 1/4（约 800Hz） | 965 | 118012 | 3881 | 0 | 5 |
  | 1/2（约 1600Hz） | 532 | 123897 | 4148 | 0 | 9 |
  | 1/1（约 3200Hz） | 271 | 127819 | 3585 | 0 | 17 |
  三份抓取均 CRC/长度错误 0、seq 缺口 0，只有 I/P/S 帧；G/H/E 未在本次实板生成，已检查编码入口成对边界。
  3200Hz 解码主帧约 2118Hz，并有迭代缺失；只能证明完整帧分包，不能证明全量或预测连续。
- 原始结果位于本机 `/tmp/spi-bench-1-{4,2,1}.serial/.bbl/.ends/.decode`。
  解码器对 1/4、1/2 报告的未记录迭代包含正常降采样，不等同于 SPI 丢包。
- 临时抓取工程仅在 `/tmp/spi-esp-capture`，禁止进入交接包；完成后恢复正式 ESP 固件。
- 已恢复正式 ESP 固件并再次记录 1/4 档 15 秒，飞控 RUNNING、DMA 正常、两项丢弃计数 0。
  通过 esptool 读取 storage 头验证持久化长度由 361130 增至 611763 字节；这只证明接收落盘，不证明无损。
  飞控最终保存 NORMAL、1/4，并恢复原 LED 配置；未解锁电机。
- F405 实测固件 `obj/betaflight_CADDXF405WING-balckboxtest.bin` SHA256：
  `ea95a4aeac24e6865da2979697e10c4885e06b6ded98d9930159710528a3b8cb`。
- 正式 ESP 的阻塞落盘仍可能漏收，完整帧分包不解决接收排队及无线丢包后的 P 帧预测依赖。

以下为历史记录。

## 当前修复：开始记录时崩溃（2026-10-21）

- 接手时实际 `ascent.c` 的 `busSegment_t segments[2]` 仍在 `ascentUpdate()` 栈上，
  与下文“栈段已修复”记录不符。异步 DMA 中断在函数返回后继续访问失效段表。
- 将测试 SPI 后端改为保留段表指针、下一 tick 才完成 DMA；ASan 稳定报
  `stack-use-after-return`，定位 `ascentUpdate` 的 segments，修复前失败、修复后通过。
- 段表改文件级 static；发送前检查总线忙和 TX DMA 可用性；DMA 超时 100ms 后
  停用本次启动的记录设备，并保留段表/缓冲供迟到中断使用。没有改成阻塞轮询。
- 修正 blackbox flush/working/reserve 入口错误依赖 USE_FLASHFS，恢复原 FLASH reserve 分支。
- `debug[0]`：7 已初始化，8 DMA 超时，9 DMA 不可用；`debug[2]` 为发送提交计数。
- 主机测试模拟异步段表生命周期、共享总线忙、无 DMA、迟到中断；两侧共 14 项通过。
- F405 和 G473 构建通过；F405 修复固件已用 DFU 烧录并验证。
- ALWAYS、1/4 采样率连续观察 60 秒：状态持续为 RUNNING (11)，
  发送计数从 453 增至 12833，缓冲溢出计数 0，MSP 响应约 7..22ms。
  ESP 重启后读取持久化 offset=942712，证明已收到并保存日志。
- 另一次 ALWAYS 测试中连续 3 次将 ESP 保持复位约 1.5 秒，飞控仍为 RUNNING，
  MSP 响应约 7..24ms，无驱动停用或缓冲溢出。此测试验证掉线不挂飞控，不保证掉线期间日志完整。
- 已恢复并保存 NORMAL、1/4。未解锁电机，未做试飞及本轮日志完整解码。
- F405 固件：`obj/betaflight_CADDXF405WING-balckboxtest.bin`，SHA256
  `79231d2d47647811e97c0e36a0f7562968a0a93fb6daa9c10f23e4d7ec643164`。
  上述 SHA 为板端回归所用固件。交接包随后按提交 aaae51a54 重新构建并更新双目标固件，
  已替换旧 G473 hex；包内准确校验值见 `packs/SHA256SUMS.txt`，本次更新包未再次烧板。
- 旧诊断进程可能永久卡在 USB 写入；已结束本次发现的占用进程，后续串口必须独占。
- 下文 v1 的 flashfs/export/擦除记录只作历史参考，不适用于当前单向流。

## 零、需求 v2（2026-10-20，覆盖此前所有设计目标）

- 不再伪装 flash 块设备。log 数据能传出来即可，内容 = UART-blackbox 的原始流
- VTX（SOC）自管存储/丢弃/导出；不用 Configurator 导出；不用管空间，满了 VTX 自己抛
- 协议收敛为 PING(0x5A01) / DATA(0x5A10, log 块→ACK) / STATUS(0x5A07,可选)；
  GEOMETRY/READ/WRITE/ERASE_* 作废；传输节奏（物理层+事务+CRC）沿用已验证的 v1
- 完整定义见 `ASCENT_需求.txt`（v2）

**v2 已实现（2026-10-20 下午）：**
1. ascent.c/h 重写为流式驱动：PING(0x5A01) 探活 + DATA(0x5A10) 流式推送 + 序列号去重；
   4KB 环形缓冲、满则丢弃、超时丢块不锁死、惰性初始化（taskMain 首圈探活，2s 窗口）
2. blackbox_io.c：7 处 ASCENT case 改流式语义（write/writeString/flushForce/open/
   working/headerBudget/reserve），其余 5 处堆叠已摘除
3. flash.c v1 挂接已移除（该文件已回原样，提交在 HEAD 的挂接是编辑删除的）
4. init/msp/usb_msc/cms/cli/flashfs 的 v1 挂接全部 git checkout 还原
5. config：balckboxtest + G473 已去掉 USE_FLASH_CHIP/USE_FLASHFS/USE_ASCENT_SPI，
   仅需 USE_ASCENT + ASCENT_SPI_CS_PIN + ASCENT_SPI_INSTANCE + DEFAULT_BLACKBOX_DEVICE
6. ESP32 从机 v2：PING/DATA/STATUS 三命令，分区追加存储（头扇区持久化长度，
   每 16 块落一次），满则丢弃仍 ACK；已构建+烧录验证（selftest PASS）
7. 单测重写：`python3 src/test/unit/ascent_test.py` 12/12 PASS（驱动 7 + 从机 5，ASan/UBSan）
8. 双目标构建通过：CADDXF405WING-balckboxtest + CADDXG473
9. 外发包 `tools/SPI_LOG/packs/` 已按 v2 整理（协议/ESP32工程/BF驱动源码），
   旧 data/ 目录已删除；packs 里的 G473 hex 是用户自放的旧产物，注意甄别

**v2.1 单向流已实现（2026-10-20 晚，按用户需求再简化）：**
- 需求变更：不需要 SOC ACK——BF 只管把 log 流推上 SPI，VTX 检测到数据就收，
  满了自行丢弃，导出 VTX 自理，不经 Configurator
- ascent.c 收敛为 ~200 行单向流驱动：DATA(0x5A10) 唯一必需命令；
  PING/STATUS 降级为可选诊断（BF 不使用）；删光应答扫描/重试/超时/探活
- 帧间隔 ASCENT_FRAME_GAP_US=3ms（SOC 落盘节奏，可调大换可靠）
- 单测 11/11 PASS（含 SOC 挂死不阻塞场景）
- 双目标构建通过；ESP32 现有 v2 从机线上完全兼容，无需重刷
- packs/ 已刷新为 v2.1 协议 + 最新两侧源码；ESP32参考实现/README 说明导出方法
- **待用户**：✅ 已手动刷入 v2.1 固件（17:47 构建）。注意：我此前一次 DFU 烧录烧进了坏构建
  （开机即崩，MSP 全死），用户重刷 17:47 构建后正常——发版前务必自测 MSP 响应
- 注意：刷机会重置配置，`blackbox_device` 默认即 ASCENT，但 `blackbox_mode` 默认 NORMAL
  （解锁才记录）。bench 验证可临时 `set blackbox_mode = ALWAYS`，测完恢复 NORMAL
- **已知问题：F405 的 VCP 在脚本反复 open/close + reboot 后会楔死**（端口在、MSP/CLI 全哑），
  拔插 USB 或 Configurator 重连可恢复。远程调试脚本应最小化开关口次数。
  bench 验证推荐全程用 Configurator 的 CLI 操作（稳定），ESP offset 验证由脚本读独立串口

**2026-10-21 较早现场记录：ALWAYS 死机（已由顶部修复替代）**
- 时间线：栈段修复构建刷入 → CLI 设 ALWAYS+save 成功 → 20s 内 MSP 全死，
  90s 采样无自愈；**ESP offset=0（独立证据：死机发生在第一帧到达 SOC 之前）**
- 已确认事实：① 死机与首帧 DMA 同时发生；② ALWAYS 已持久化 → 每次上电复现；
  ③ Configurator 重刷（配置重置回 NORMAL）即复活——用户两次以此解救
- **定位决策：改轮询 SPI 发送**（spiReadWriteBuf 阻塞式，单帧 ≤0.5ms 有界），
  完全绕开 DMA 异步层。轮询版不挂 = DMA 问题实锤且直接绕过；轮询版也挂 = 更深层问题
- **本轮按用户指示不动代码**：轮询版改动已实施后又回滚，当前树保持 DMA 版
  （与板上 17:47 固件同源）。下次继续时的实施方案已明确：
  删 SENDING 态与 spiSequence/segments，改 `spiReadWriteBuf` 轮询直发（帧长 ≤268B，约 0.5ms），
  单测后端从 spiSequence 桩换 spiReadWriteBuf 桩，场景去掉丢请求/重试相关项
- FC 死机时的恢复流程：按 BOOT → DFU → Configurator 重刷（配置重置 NORMAL）→ 复活

## 一、项目目标

MCU(BF) = SPI 主机 ↔ SOC(ESP32-S3) = SPI 从机，链路承载 MSP v2 帧。
blackbox 新增 `BLACKBOX_DEVICE_ASCENT`，SOC 对 BF 呈现为"逻辑 flash 驱动"，
上层 flashfs / configurator / MSC 全复用，configurator 零改动。
最终效果：飞行记录 log 落 SOC，事后可读出。

历史：伪装 SPI FLASH / 伪装 SPI SD 两方案已否决（协议层零等待时序不可行），
文档源码包也已删除。需求见同目录 `ASCENT_需求.txt`，
ESP 测试固件见 `ESP32blackboxtest/`（README.txt 是 SPI 事务契约 + 命令集权威）。

## 二、硬件接线（实测可用，勿动）

| F405 | ESP32-S3 | 信号 |
|------|----------|------|
| PB3 (SPI3_SCK)  | GPIO12 | SCK |
| PB4 (SPI3_SDI)  | GPIO11 | MISO（ESP→BF）|
| PB5 (SPI3_SDO)  | GPIO10 | MOSI（BF→ESP）|
| PC14 (ASCENT_SPI_CS) | GPIO13 | CS |

ESP 固件引脚宏：MOSI=10 / MISO=11 / SCK=12 / CS=13。1MB SPI 起频（`ASCENT_SPI_SPEED_HZ`），链路通后再上调。

## 三、BF 侧改动清单（全部只增不改）

- `src/config/configs/CADX/CADDXF405WING-balckboxtest/config.h`
  用户自建测试目标。关键行：`USE_FLASH_CHIP` + `USE_FLASHFS` + `USE_ASCENT` + `USE_ASCENT_SPI`、
  四个 `ASCENT_*_PIN`、`ASCENT_SPI_INSTANCE SPI3`、`DEFAULT_BLACKBOX_DEVICE BLACKBOX_DEVICE_ASCENT`
  （SDCARD 相关已删。注意：USE_FLASH_CHIP/USE_FLASHFS 曾被误删导致全程不通，见第四节）
- `src/main/blackbox/blackbox.h`：枚举加 `BLACKBOX_DEVICE_ASCENT = 4`，VIRTUAL 挪到 5（settings lookup 表顺序必须一致）
- `src/main/cli/settings.c`：lookupTableBlackboxDevice 加 `"ASCENT"`（SERIAL 之后）
- `src/main/drivers/ascent.c` / `ascent.h`（新）：核心驱动，见下
- `src/main/blackbox/blackbox_io.c`：全部 `case BLACKBOX_DEVICE_FLASH:` 前叠 `#ifdef USE_ASCENT case BLACKBOX_DEVICE_ASCENT`
- `src/main/blackbox/blackbox.c`：blackboxValidateConfig 同样叠 case
- `src/main/drivers/flash/flash.c`：flashDeviceInit 里 ASCENT 模式走 `ascentInit()`，绕过硬件探测；注意 UNUSED(flashConfig) 守卫不要加 USE_ASCENT 条件
- `src/main/drivers/resource.h|.c`：`OWNER_ASCENT` + ownerNames 表（必须同步，有 STATIC_ASSERT）
- `mk/source.mk`：FLASH_SRC 加 `drivers/ascent.c`（FLASH_SRC 无条件编译，文件内 `#ifdef USE_ASCENT` 自守卫）

ascent.c 设计：
- 同步事务模型：请求帧一次突发发完 → 等 ≥2ms → 512B 轮询突发找 `$X>` 应答帧（帧不跨 CS 突发）
- 命令 ID 0x5A01-0x5A06（PING/GEOMETRY/READ/WRITE/ERASE_SECTOR/ERASE_ALL），与 ESP 固件一致，改动须两侧同步
- 实现 flashVTable → flashfs 无感接入；读写 256B 分片；ERASE_ALL 为 fire-and-forget（ESP 后台擦）
- 跨任务锁（ascentBusy，500ms 超时）；SOC 缺席仅设备不可用，不阻塞调度（需求红线）
- 调试打点直写 `debug[0..2]`（init 步骤/PING 次数/PING 结果），MSP_DEBUG(254) 可读

## 四、已解决的问题（踩坑记录，按时间序）

### ESP 侧
1. **ESP32-S3 芯片修订 v0.2 不支持 octal PSRAM**：检测能过、一进调度就静默挂死 → RTC WDT 复位循环。
   已放弃 PSRAM，改用 ESP 自带 16MB flash 的 `storage` 分区（14.6MB，partitions.csv），
   `esp_partition_read/write/erase_range` 实现，天然 NOR 语义 + 断电数据保留
2. **sdkconfig.defaults 改动不生效**：必须 `rm sdkconfig` + `idf.py set-target esp32s3` 重新生成
3. **IDF 是 EIM 布局**：`export.sh` 不可靠，`IDF_PYTHON_ENV_PATH` 单独设也不够，
   工具链发现靠 `bash -c '. /Users/cr/.espressif/tools/activate_idf_v5.4.3.sh && idf.py ...'`
4. **xtensa 下 uint32_t = unsigned long**：日志 `%u` 直接 -Werror，参数加 `(unsigned)` 强转
5. **IDF 5.4 的 `spi_slave_transaction_t` 没有 `rxlength` 成员**
6. ESP 构建产物：`build/esp32blackboxtest.bin`，串口 `/dev/cu.usbserial-A5069RR4`（bridge 口，esptool 在此口）
7. 串口读日志：DTR/RTS 复位序列 + 预启动读线程；看到 `Multicore app` 后静默 = 启动即挂
   （当时即 PSRAM 问题）

### BF 侧
8. **config.h 丢 `USE_FLASH_CHIP`/`USE_FLASHFS`**（最大坑）：flash.c 整个文件包在
   `#ifdef USE_FLASH_CHIP` 里，宏一丢整个 flash 子系统不编译，ascentInit 永不执行，
   MSP_DEBUG 全零、dataflash ready=0。已补回。验证手段：用真实编译 flags 预处理探针文件
9. **ascent.c 把 `#ifdef USE_ASCENT` 放在 `#include "platform.h"` 之前**：config.h 由
   platform.h 引入，守卫先于宏定义 → 整个文件被剔空 → 链接期 `undefined reference to ascentInit`
10. ascent.h 必须先 `flash.h` 再 `flash_impl.h`（后者依赖前者类型）
11. `pageProgramContinue` 的 `bufferSizes` 是 `const uint32_t *`，不能原地推进，改用 bufIdx/bufOff 游标
12. **`SPI_CFG_TO_DEV(SPI3)` 是错的**：SPI3 是外设指针宏，不是编号。正确链路：
    `SPI_DEV_TO_CFG(spiDeviceByInstance((const spiResource_t *)ASCENT_SPI_INSTANCE))`
13. **MSP_DEBUG(254) 只回 `debug[0..3]`**，且 `DEBUG_SET` 受 `debug_mode` 设置门控（默认 NONE 全吞）。
    要远程可读：直写 `debug[]` 全局数组（extern int16_t debug[]），不走 DEBUG_SET
14. macOS 自带 nm/objdump 读不了 LTO 对象文件（报 plugin needed 或静默空输出），
    用 `arm-none-eabi-nm`；V=1 抓真实编译行做预处理探针是验证宏的最可靠手段
15. 首次构建过 ≠ 宏链路对：链接成功只说明符号齐，不说明 ascent 路径被执行
16. **CS 引脚宏名是 `ASCENT_SPI_CS_PIN`**（不是 ASCENT_CS_PIN）：ascent.c 只认这一个名字，
    宏名拼错报 `DEFIO_TAG__ASCENT_SPI_CS_PIN undeclared`。G473 接入时踩过（已修，
    `make CONFIG=CADDXG473`；G4 平台 target.h 默认已开 USE_SPI_DEVICE_3，无需补）
17. **致命坑：异步 spiSequence 的段数组不能放栈上**——DMA 完成前函数已返回，栈段失效
    → 硬错误死机，且按配置每上电必复现（ALWAYS 模式开机即发帧）。段表必须文件级 static
    （m25p16 同款注释："The segment list cannot be in automatic storage..."）。
    v2.1 重写时引入、已修复；此类死机特征：设 ALWAYS 后卡死、重启复现、拔插无效
18. **Configurator/DFU 刷机会重置配置**：blackbox_mode 回 NORMAL（device 回默认 ASCENT）。
    bench 验证用 ALWAYS 时，测完记得恢复；刷机后 offset/配置"丢失"先想到这一条
19. **isBlackboxDeviceFull / blackboxDeviceReserveBufferSpace 的 ASCENT 分支语义**：
    reserve 装得下必须返回 SUCCESS（曾误写永久 TEMPORARY → SEND_HEADER 永远卡死、
    零写入）；isFull 对流式设备必须返回 false（回 true 则 ALWAYS 永不开始）

### 烧录
16. F405 烧录路径：VCP 发 MSP_REBOOT 无效（见第五节#2）→ **按住 BOOT 键重插 USB** 进 ROM DFU，
    `dfu-util -a 0 -s 0x08000000:leave -D obj/betaflight_CADDXF405WING-balckboxtest.bin`
    （hex 不行，dfu-util 要 .bin；`arm-none-eabi-objcopy -O binary` 从 elf 生成）
17. F405 的 VCP 频繁 open/close 会抽风（MSP 时通时断），等 10s 左右自愈；脚本里保持端口打开、少折腾

## 五、未解决问题

1. **ALWAYS 模式死机已修复**：实际源码仍残留栈上 DMA 段表，已修为 static 并通过实板回归。
   保留异步 DMA，未采用此前讨论的阻塞轮询方案。证据与验证范围见顶部。
2. **MSP_REBOOT(248) payload=1 远程进 DFU 仍未验证成功**：注意手拼 MSP 帧 CRC 是
   `len^cmd^payload`，此前多次测试 CRC 算错导致结论不可信；重测须用 msp_tool 的
   MSP 类（自动算 CRC）。且**串口严格独占**：两个进程同时开 VCP 会互相打死
3. flashfs used-size 记账可能略超容量（实测超 122 字节），msp_tool 导出长度已做
   `min(used, capacity)` 钳制；根因未查（疑似写缓冲跨界记账），无功能影响
4. CLI 进去必须 `exit` 退出，否则挡 MSP

## 五点五、2026-10-20 会话新增（前一会话完成）

- ascent.c 重写为异步状态机（`ascentUpdate()` 挂 taskMain）：busSegment DMA、
  限时重试、STATUS(0x5A07) 轮询擦除进度、SOC 应答缓存重放安全；SPI 实测 5.25MHz
- flashfs：ASCENT 模式写缓冲 2048/自动冲刷 256B
- 全套挂接：init.c(MSC+emfat)、usb_msc、cli(flash_erase 可用性检查)、cms、
  msp(DATAFLASH_READ 播放门控)
- 单测：`python3 src/test/unit/ascent_test.py`（把生产 ascent.c + ascent_slave.c
  用 stub 后端编译跑 8 个场景，ASan/UBSan）——当前 8/8 PASS
- 工具：`tools/SPI_LOG/msp_tool.py`（summary/debug/导出 dataflash）；
  解码器 `tools/SPI_LOG/blackbox_decode`（源码构建：github betaflight/blackbox-tools，make）

## 六、当前状态（2026-10-20 11:10）——v1 块设备方案实测通过（已按 v2 转向，下列为历史基线）

- ESP32-S3：正常（storage 14.6MB，selftest PASS）
- F405：ASCENT ready（debug=(7,1,1) 首试 PING 成功）
- **`blackbox_mode = NORMAL`**（已从 ALWAYS 恢复默认：解锁才记录，save 并重启验证）
- **flash 已擦空**：`flash_erase` 完成，MSP used=0；flash_info 显示
  JEDEC 0x41534301 / 3567 扇区 / 14,610,432B
- msp_tool.py 增强：导出长度钳制、请求级重试（4 次）、**断点续传 + 端口被占自动等待**；
  曾修两个自身 bug（mkdir/exists 未判空）
- 解码验证存档：1.7MB 片段解码 59,991 帧（817Hz / 23.8KB/s，8MHz 相比 1MHz 提升约 3.4 倍），
  gyro/acc/vbat/baro/PID/motor 数据真实；解码器 `tools/SPI_LOG/blackbox_decode`
- 历史导出：用户曾手动全量导出并确认数据；机器自动全量导出因 14.6MB 耗时过长放弃，
  需要时可再跑 `msp_tool.py --export <path>`（支持断点续传）
- 剩余可做：
  1. **试飞验证**（RX 之前未接，bench 数据 gyro 平静属正常）
  2. MSP_REBOOT 进 DFU 重测（CRC 须用 msp_tool 的 MSP 类；此前手拼帧 CRC 算错污染结论）
  3. 满片回绕/长飞压力摸底
  4. flashfs used-size 记账可超容量 122 字节（已钳制，根因未查）

## 七、环境速查

**SOC 工程师交接包**：`tools/SPI_LOG/packs/`
（v2.1 单向流协议 SPI_MSP协议.txt + ESP32 参考工程 + BF 主机侧 ascent.c/h，
随实现同步更新）

```
# ESP 构建/烧录（必须走 activate 脚本）
cd tools/SPI_LOG/ESP32blackboxtest
bash -c '. /Users/cr/.espressif/tools/activate_idf_v5.4.3.sh >/dev/null 2>&1;
  idf.py set-target esp32s3 && idf.py build && idf.py -p /dev/cu.usbserial-A5069RR4 flash'

# BF 构建
cd /Users/cr/Works/betaflight
make CONFIG=CADDXF405WING-balckboxtest
arm-none-eabi-objcopy -O binary obj/main/betaflight_STM32F405_CADDXF405WING-balckboxtest.elf \
  obj/betaflight_CADDXF405WING-balckboxtest.bin

# F405 烧录：BOOT 键 + 重插 USB → DFU
dfu-util -a 0 -s 0x08000000:leave -D obj/betaflight_CADDXF405WING-balckboxtest.bin

# 串口
ESP32: /dev/cu.usbserial-A5069RR4 (115200, 有日志)
F405:  /dev/cu.usbmodem0x80000001 (VCP, MSP/CLI)
```

验证用 MSP：BLACKBOX_CONFIG(80)/SET(81)、DATAFLASH_SUMMARY(70)/READ(71)、DEBUG(254)。
CLI 可从 VCP 进（发 `\n#\n`），`flash_info`/`get blackbox_device` 可用。
