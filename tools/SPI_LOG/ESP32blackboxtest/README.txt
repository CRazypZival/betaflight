ESP32-S3 ASCENT SPI 日志接收参考实现（2026-11-11）

接线：F405 PB3→GPIO12 SCK，PB4→GPIO11 MISO，PB5→GPIO10 MOSI，PC14→GPIO13 CS。
共地、3.3V、SPI 8bit、mode 0、MSB first。BF 配置上限 8MHz，F405 实际 5.25MHz。
本机串口：ESP /dev/cu.usbserial-A5069RR4；BF /dev/cu.usbmodem0x80000001。

构建/烧录：ESP-IDF 5.4.3，ESP32-S3，16MB flash，禁用 PSRAM。
    . /Users/cr/.espressif/tools/activate_idf_v5.4.3.sh
    idf.py set-target esp32s3
    idf.py build
    idf.py -p <串口> flash
启动应出现 selftest PASS、spi slave ready。

HEADER(0x5A11)按会话/偏移拼头，完整头上限16KiB；结束包N=12，检查收齐和CRC32。
HEADER_ACK(0x5A13)：状态0成功，1缺片/校验失败；重复结束包也回ACK，不重复保存头。
启动发HEADER_REQ(0x5A12)，未收到头则每250次事务重发；FC未解锁时准备下一次记录的头。
DATA(0x5A10)仅在头校验通过后保存，不回ACK；头和正文分包，正文帧不跨包。
本参考实现同时模拟VTX和VRX，没有无线链路；生产VTX只转发VRX的ACK，不代替VRX确认。

一次CS最多256字节，payload最多247；HEADER每片最多235字节头数据。
CRC后0..3字节0xFF补齐；空闲/等ACK时FC发20字节0xFF提供时钟，接收端忽略。
REQ/ACK提前放在MISO缓冲第0字节，后面补0xFF。两方向均为$X<，CRC8规则相同。
单帧超过247字节或FC缓冲不足时整帧丢弃；编码和预测不变。
FC每包I起头，保留原BF定时I；包首P换成I，总采样率不增加；接收端按原格式保存。
完整协议见交付包spi-msp.txt。PING/STATUS仅保留诊断，FC不使用。

本轮FC包间隔改为1ms，从DMA完成回调计时；SPI/存储实测仍需对照计数。
串口每秒RX输出：DATA/HEADER=包数/原始日志字节，stored=正文成功写入包数/字节。
gated=头未确认或DATA长度无效；drop=容量不足；io=写入失败；persist=长度保存失败。
crc/length/partial=校验/长度/事务截断错误；seq_gap=非连续次数；missing_mod256=8位序号推算缺口。
repeat=重复序号；seq包含头包，重启/乱序/连续丢256包时不能当精确正文丢包数，也不用于去重。
wait_timeout=1秒无事务完成；超时继续等待原事务，保留DMA缓冲，不能重复提交。
process_max_us/storage_max_us=最大处理/写入耗时；over_1ms=处理超过1ms次数。
统计从ESP启动累计，32位自然回绕；先提供接收缓冲，再打印统计。ACK计数为生成次数。
每16次同步擦写长度记录仍可能漏收，本轮只补统计，不更改存储架构。

storage 分区地址 0x210000，大小 14614528 字节。
首 4096 字节存 u32LE magic=0x42435341、u32LE length；末 4096 字节用于自检。
数据从绝对地址 0x211000 起追加，容量 14606336 字节。
导出读取 length 字节数据，不经过 BF MSP_DATAFLASH。
写入的是已校验完整头和DATA payload，不包含MSP及HEADER分片信息；多会话直接追加。

限制：每 16 包持久化长度；重启可能使用过期长度；没有掉电原子提交或数据自动擦除。
使用前须保证写入数据区已擦除。阻塞 flash 写入/元数据擦除会造成 SPI 漏收；
生产 VTX 应将持续接收与介质写入分离，本参考实现不保证无损或掉电安全。
成功ACK只代表完整头已收齐且CRC正确，不保证介质写入成功；不包含视频切分功能。

主机回归：python3 src/test/unit/ascent_test.py（仓库根目录运行）。
测试使用 ALWAYS，无需解锁电机；结束后恢复 NORMAL 和原采样率。
