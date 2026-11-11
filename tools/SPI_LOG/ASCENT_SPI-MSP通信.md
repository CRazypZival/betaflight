ASCENT SPI 日志需求（2026-11-11，覆盖历史版本）
每包I帧起头已实现，标准解码回归通过；本轮目标 CADDXNEXUS，SPI链路实测由用户完成。

# 链路
FC -SPI-> ASCENT_VTX -wireless_radio-> ASCENT_VRX
1. BF 通过 SPI 发送原始 blackbox 字节；VTX 转发，VRX 保存到内存卡中的 .bbl 文件。
2. 不模拟 flash
3. 正文不 ACK、不重发；只有黑盒子头需要确认和重传。
4. 头收到成功ACK才发正文；等待和重传必须异步，接收端故障不得阻塞飞控。

# FC硬件
SPI 8bit

# ASCENT_SPI 通信规则
1次周期 = 1ms 调度 + 3ms 间隔
1次调度 = 1次CS事务 = 1个MSP包
空闲或等ACK时例外：FC发20字节0xFF，只提供SPI时钟，MISO接REQ/ACK；不算MSP包。
1次CS事务（最大256字节） = MSP头 + payload（最大247字节） + CRC + 补齐
正文包 payload = I + 后续原有日志帧（可含I/P/S/G/H/E，同一帧不跨包）
头包 payload = 分片信息 + 黑盒子头数据
黑盒子头和正文不放在同一个MSP包里（黑盒子头不是MSP头）

1. 保留原有blackbox编码、预测算法和日志采样率；每包重新建立I/P预测状态，不依赖上一包。
2. 一次 CS 低电平事务只发送一个完整 MSP v2 包，头用 HEADER，正文用 DATA。
   每个DATA的第一个日志帧必须是I，随后P帧只依赖本包；I/P/S/G/H/E均不允许跨包。
   S/G/H/E跟在I后面，不单独发不带I的正文包；结束事件也遵守此规则。
   日志头按字节分片，全部发完后发结束包，收到VRX的成功ACK才进入正文阶段。
   发头、重传头、等ACK期间都不发DATA，头和正文不交替发送。
3. 单帧超过上限或写入时环形缓冲不足，整帧丢弃；
   不发送该帧的任何前缀，不增加自定义分片头，不改变 blackbox 编码。
   丢帧后不继续发送依赖该帧的P，下一段从新的I开始；包首I放不下则整包不发。
4. 保持 SPI 8bit、原有日志编码、异步 SPI DMA、3ms 包间隔及现有 4 字节事务补齐。
   补齐位于 CRC 之后，不计入 MSP 长度和 CRC；本轮不改物理层和传输封装。
5. 序号用于识别传输缺口；丢一包只缺该包的数据，下一包I/P仍能正确解码。
   缺失的采样不会补回，PID和频谱分析仍需识别时间缺口。
6. NORMAL 解锁记录、停止后结束；测试可使用 ALWAYS，不解锁电机，测试后恢复 NORMAL。

# 每包I帧起头
只改 ASCENT；FLASH / SDCARD / UART黑盒子保持原程序。
1. 取消ASCENT的2.5倍I帧频率，恢复BF原始定时I规则，通常约32ms一个；低采样率也按原版处理。
2. 每个DATA必须以I起头。包首采样点原本是I就直接用，原本是P就改编码为I，不额外插入采样点。
3. 包内其余帧按BF原规则产生，定时I照常保留；包首转I不重置原来的定时I周期。一包可以有多个I。
4. P数量不写死，由采样率、实际帧长和发送时机决定；不按固定I/P比例重新排帧。
5. 每包最多247字节正文，包含I/P/S/G/H/E；放不下下一帧就封包，下一包仍从I开始，同一帧不跨包。

恢复的是原始定时I规则，不是限制实际I总数。包首P转I会增加I、减少P，总采样率不变。
S/G/H/E保留原有产生频率；分文件仍需补必要状态，头重传规则不变。
编码端包首预测状态须与标准解码器读到I后的状态一致，不能只改帧标记。
文件头及loopIteration/time须能被标准解码器正确读取；增加包首I不能让后续P的迭代号或时间解错。

# 黑盒子头重传
DATA       0x5A10：FC → VRX，正文，格式不变
HEADER     0x5A11：FC → VRX，会话ID u32 + 头总长度 u16 + 分片偏移 u16 + 完整头CRC32 u32 + 头数据
HEADER_REQ 0x5A12：ASCENT → FC，u32固定为0，未解锁时请求下一次记录的头
HEADER_ACK 0x5A13：VRX → FC，会话ID u32 + 完整头CRC32 u32 + 状态 u8（0成功，1失败），N=9

整数小端。HEADER 分片信息占12字节，每包最多235字节头数据。
FC完整头缓存上限16384字节，超出则停用日志，不发残缺头。
结束包仍用HEADER：头数据为0字节，MSP的N=12，不是N=0；分片偏移=完整头长度。
结束包保留本会话ID、头总长度和完整头CRC32。
每包仍校验MSP CRC8；完整头另算CRC-32/ISO-HDLC，只算黑盒子头数据。
失败ACK也回填结束包中的会话ID和预期CRC32，不填VRX算出的错误CRC。

```mermaid
sequenceDiagram
    participant FC as FC 飞控
    participant VTX as ASCENT VTX
    participant VRX as VRX 收头并校验
    opt 未解锁时提前请求头
        VTX->>FC: HEADER_REQ，payload为u32的0
        Note over FC,VTX: FC提供SPI时钟接收请求，无额外查询指令
    end
    Note over FC: 为下一次记录准备会话和完整头，不发DATA
    Note over FC: 未提前请求则在开始记录时准备头
    loop 未收到成功ACK，且本会话未取消
        FC->>VTX: 依次发送全部HEADER分片
        VTX->>VRX: 转发分片
        FC->>VTX: HEADER结束包，N=12
        Note over FC: 结束包SPI发完开始计时200ms
        VTX->>VRX: 转发结束包
        alt 收到结束包，头收齐且CRC32正确
            VRX->>VTX: HEADER_ACK，状态0成功（重复结束包也回）
            Note over VTX: 暂存ACK，等待SPI时钟
        else 收到结束包，但缺片或CRC32校验失败
            VRX->>VTX: 立即回HEADER_ACK，状态1失败
        else 结束包丢失或其MSP校验失败
            Note over VRX: 无法确认本轮结束，不回ACK
        end
        loop 等待期间，直到有效ACK或200ms超时
            Note over FC,VTX: FC等待ACK并提供SPI时钟，无查询指令
            VTX-->>FC: 有ACK时转回FC
        end
        alt FC收到有效的成功ACK
            Note over FC: 停止重传；未解锁则保留确认状态
        else FC收到有效的失败ACK
            Note over FC: 立即重发全部头分片和结束包，不等200ms
        else 200ms超时（包括ACK丢失）
            Note over FC: 重发全部头分片和结束包，仍不发DATA
        end
    end
    opt 本会话头已确认且已开始记录（NORMAL需解锁）
        FC->>VTX: DATA，每包从完整I帧开始，补必要状态帧
        VTX->>VRX: DATA，保存到BBL，不ACK、不重传
    end
```

补充规则：

- REQ仅用于未解锁时提前要头，不用于缺包重传；已解锁时忽略REQ。VRX发起的REQ由VTX转发。
- 重复REQ复用同一份待用头和会话ID，不反复新建会话；传头中合并请求，已确认则可重发缓存头并重新等ACK。
- 预发头必须与随后正文完全一致；配置或头内容改变，旧确认失效，换新会话ID重新发头。解锁本身不更换已准备的会话。
- 有效ACK：MSP校验正确、N=9、会话ID和CRC32匹配当前头，状态只能为0或1。
- 成功ACK才放行正文；失败ACK立即重传；无有效ACK才等200ms超时。重复失败ACK不打断正在进行的重传，成功确认后忽略迟到的失败ACK。
- VRX 按偏移拼头，重复片覆盖，不重复累计长度；同一会话的总长度和CRC32必须一致。
- FC 重传缓存原文，不重启blackbox；等待必须异步，正文有限缓存，满了丢整帧，不阻塞飞控。
- 记录结束或换会话，取消旧重传；每次记录使用新的非0会话ID，旧头和旧ACK不能混用。未解锁预发不算记录结束。
- 视频分文件时复制缓存头，不重传；新BBL从完整I帧开始并补必要状态帧，记录与视频切分点的时间差。

验收：
- BF原始定时I周期保留，包首P转I不改变其他采样点及S/G/H/E的产生时机，总采样率不变。
- 每包首帧为I，跨包无I/P预测依赖；覆盖各采样率、提前封包、状态帧及记录结束。
- 任意丢弃单包或连续多包，下一包I/P的时间、迭代号和各字段须与无丢包解码结果一致。
- 验证标准Explorer解码及文件头间隔；统计实际帧长、包数和吞吐，不以能打开文件代替验收。
- 主机测试覆盖合包、禁止半帧发布、超长整帧丢弃、缓冲不足回滚、环形回绕、DMA 生命周期。
- 新增缺片/校验失败立即回失败ACK、失败ACK立即重传、结束包丢失、ACK丢失、重复/迟到ACK及等待期间不发DATA的测试。
- 新增未解锁REQ、重复REQ、预发头失效、解锁后复用确认及已解锁忽略REQ的测试。
- 本轮编译 CADDXNEXUS；USB检查飞控响应，SPI接收、无线链路及VRX落盘由用户测试。
- 协议见 packs/spi-msp.txt；两侧源码和 CADDXNEXUS 固件同步交接包。
