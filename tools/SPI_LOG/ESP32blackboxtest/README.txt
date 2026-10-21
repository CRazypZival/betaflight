ESP32-S3 ASCENT SPI 日志接收参考实现（2026-10-27）

接线：F405 PB3→GPIO12 SCK，PB4→GPIO11 MISO，PB5→GPIO10 MOSI，PC14→GPIO13 CS。
共地、3.3V、SPI mode 0、MSB first。BF 配置上限 8MHz，F405 实际 5.25MHz。
本机串口：ESP /dev/cu.usbmodem114201；BF /dev/cu.usbmodem0x80000001。

构建/烧录：ESP-IDF 5.4.3，ESP32-S3，16MB flash，禁用 PSRAM。
    . /Users/cr/.espressif/tools/activate_idf_v5.4.3.sh
    idf.py set-target esp32s3
    idf.py build
    idf.py -p <串口> flash
启动应出现 selftest PASS、spi slave ready。

BF 只发送 DATA(0x5A10)，不读应答。一次 CS 一个 MSP 包，payload 1..480 字节；
数据阶段只含完整日志帧。日志头可分段；接收端按序拼接 payload 得到 .bbl。
CRC 后保留 0..3 字节 0xFF 补齐，不写入日志；具体格式见 ../packs/spi-msp.txt。
PING/STATUS 和 DATA ACK 仅兼容诊断，BF 不依赖。

storage 分区地址 0x210000，大小 14614528 字节。
首 4096 字节存 u32LE magic=0x42435341、u32LE length；末 4096 字节用于自检。
数据从绝对地址 0x211000 起追加，容量 14606336 字节。
导出读取 length 字节数据，不经过 BF MSP_DATAFLASH。

限制：每 16 包持久化长度；重启可能使用过期长度；没有掉电原子提交或数据自动擦除。
使用前须保证写入数据区已擦除。阻塞 flash 写入/元数据擦除会造成 SPI 漏收；
生产 VTX 应将持续接收与介质写入分离，本参考实现不保证无损或掉电安全。

主机回归：python3 src/test/unit/ascent_test.py（仓库根目录运行）。
测试使用 ALWAYS，无需解锁电机；结束后恢复 NORMAL 和原采样率。
