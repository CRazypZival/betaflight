#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_slave.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"

#define PIN_MOSI 10
#define PIN_MISO 11
#define PIN_SCK  12
#define PIN_CS   13

#define TRANS_BYTES     256
#define FLASH_SECTOR    4096
#define MSP_MAX_PAYLOAD 247
#define DATA_MAX        (TRANS_BYTES - 9)
#define HEADER_SIZE     FLASH_SECTOR
#define HDR_MAGIC       0x42435341u

#define ASCENT_PING   0x5A01
#define ASCENT_DATA   0x5A10
#define ASCENT_STATUS 0x5A07
#define ASCENT_HEADER 0x5A11
#define ASCENT_HEADER_REQ 0x5A12
#define ASCENT_HEADER_ACK 0x5A13
#define HEADER_CAPACITY 16384
#define HEADER_META 12

static const char *TAG = "ascent";

static const esp_partition_t *store;
static uint32_t capacity;
static uint32_t written;
static bool storageFull;

// DMA buffers must remain in internal RAM.
DMA_ATTR static uint8_t rxbuf[TRANS_BYTES];
DMA_ATTR static uint8_t txbuf[TRANS_BYTES];

static uint8_t pendingChunks;
static struct {
    uint32_t transactions, wireBytes, dataPackets, dataBytes, headerPackets, headerBytes;
    uint32_t storedPackets, storedBytes, gatedPackets, storageDrops, storageErrors, persistErrors;
    uint32_t crcErrors, lengthErrors, partialPackets, sequenceGaps, sequenceMissing, sequenceRepeats;
    uint32_t waitTimeouts, ackSuccess, ackFailure, processMaxUs, storageMaxUs, processOverruns;
} stats;
static bool haveSequence;
static uint8_t lastSequence;
static int64_t lastReportUs;

static void report_stats(void)
{
    const int64_t now = esp_timer_get_time();
    if (now - lastReportUs < 1000000) return;
    lastReportUs = now;
    ESP_LOGI(TAG, "RX txn=%lu wire=%lu DATA=%lu/%lu HEADER=%lu/%lu stored=%lu/%lu gated=%lu drop=%lu io=%lu persist=%lu",
        (unsigned long)stats.transactions, (unsigned long)stats.wireBytes,
        (unsigned long)stats.dataPackets, (unsigned long)stats.dataBytes,
        (unsigned long)stats.headerPackets, (unsigned long)stats.headerBytes,
        (unsigned long)stats.storedPackets, (unsigned long)stats.storedBytes,
        (unsigned long)stats.gatedPackets, (unsigned long)stats.storageDrops,
        (unsigned long)stats.storageErrors, (unsigned long)stats.persistErrors);
    ESP_LOGI(TAG, "RX crc=%lu length=%lu partial=%lu seq_gap=%lu missing_mod256=%lu repeat=%lu wait_timeout=%lu ACK=%lu/%lu process_max_us=%lu storage_max_us=%lu over_1ms=%lu",
        (unsigned long)stats.crcErrors, (unsigned long)stats.lengthErrors, (unsigned long)stats.partialPackets,
        (unsigned long)stats.sequenceGaps, (unsigned long)stats.sequenceMissing, (unsigned long)stats.sequenceRepeats,
        (unsigned long)stats.waitTimeouts, (unsigned long)stats.ackSuccess, (unsigned long)stats.ackFailure,
        (unsigned long)stats.processMaxUs, (unsigned long)stats.storageMaxUs, (unsigned long)stats.processOverruns);
}

static bool storage_load(void)
{
    struct { uint32_t magic, length; } hdr;
    if (esp_partition_read(store, 0, &hdr, sizeof(hdr)) != ESP_OK)
        return false;
    if (hdr.magic == HDR_MAGIC && hdr.length <= capacity) {
        written = hdr.length;
        return true;
    }
    esp_partition_erase_range(store, 0, HEADER_SIZE);
    const uint32_t init[2] = { HDR_MAGIC, 0 };
    if (esp_partition_write(store, 0, init, sizeof(init)) != ESP_OK)
        return false;
    written = 0;
    return true;
}

static void storage_persist_length(void)
{
    if (esp_partition_erase_range(store, 0, HEADER_SIZE) != ESP_OK) {
        stats.persistErrors++;
        return;
    }
    const uint32_t hdr[2] = { HDR_MAGIC, written };
    if (esp_partition_write(store, 0, hdr, sizeof(hdr)) != ESP_OK) stats.persistErrors++;
}

static bool storage_append(const uint8_t *data, uint16_t n)
{
    const int64_t start = esp_timer_get_time();
    if (storageFull || written + n > capacity) {
        storageFull = true;
        stats.storageDrops++;
        return false;
    }
    if (esp_partition_write(store, HEADER_SIZE + written, data, n) != ESP_OK) {
        stats.storageErrors++;
        return false;
    }
    written += n;
    if (++pendingChunks >= 16) {
        pendingChunks = 0;
        storage_persist_length();
    }
    const uint32_t elapsed = esp_timer_get_time() - start;
    if (elapsed > stats.storageMaxUs) stats.storageMaxUs = elapsed;
    return true;
}

static uint8_t crc8_dvb_s2(uint8_t crc, const uint8_t *data, int len)
{
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
    return crc;
}

static uint8_t respbuf[TRANS_BYTES];
static int resp_len;

static int msp_build(uint8_t *out, uint8_t flag, uint16_t cmd, const uint8_t *payload, uint16_t len)
{
    out[0] = '$'; out[1] = 'X'; out[2] = '<'; out[3] = flag;
    out[4] = cmd & 0xFF; out[5] = cmd >> 8;
    out[6] = len & 0xFF; out[7] = len >> 8;
    if (len)
        memcpy(&out[8], payload, len);
    out[8 + len] = crc8_dvb_s2(0, &out[3], 5 + len);
    return 9 + len;
}

static struct {
    int state;
    uint8_t crc, flag;
    uint16_t cmd, len, got;
    uint8_t payload[MSP_MAX_PAYLOAD];
} msp;

static struct {
    uint32_t session, crc;
    uint16_t length;
    bool valid;
    uint8_t data[HEADER_CAPACITY];
    uint8_t received[HEADER_CAPACITY / 8];
} header;
static uint8_t outboundSequence;

static uint32_t read_le(const uint8_t *p, unsigned size)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < size; i++) value |= (uint32_t)p[i] << (i * 8);
    return value;
}

static uint32_t header_crc32(const uint8_t *p, unsigned size)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (unsigned i = 0; i < size; i++) {
        crc ^= p[i];
        for (unsigned bit = 0; bit < 8; bit++) crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320U : 0);
    }
    return crc ^ 0xFFFFFFFFU;
}

static int receive_header(const uint8_t *p, uint16_t len, uint8_t *resp)
{
    if (len < HEADER_META || len > DATA_MAX) return 0;
    const uint32_t session = read_le(p, 4), crc = read_le(p + 8, 4);
    const unsigned total = read_le(p + 4, 2), offset = read_le(p + 6, 2), count = len - HEADER_META;
    if (!session || !total || total > HEADER_CAPACITY || offset > total || count > total - offset) return 0;
    if (session != header.session) {
        memset(&header, 0, sizeof(header));
        header.session = session;
        header.length = total;
        header.crc = crc;
        ESP_LOGI(TAG, "HEADER session=%lu length=%u crc=%08lx", (unsigned long)session, total, (unsigned long)crc);
    }
    if (total != header.length || crc != header.crc) return 0;
    if (count) {
        if (!header.valid) {
            memcpy(header.data + offset, p + HEADER_META, count);
            for (unsigned i = offset; i < offset + count; i++) header.received[i / 8] |= 1U << (i % 8);
        }
        return 0;
    }
    if (offset != total) return 0;
    bool complete = true;
    for (unsigned i = 0; i < total; i++) complete &= !!(header.received[i / 8] & (1U << (i % 8)));
    const bool valid = header.valid || (complete && header_crc32(header.data, total) == crc);
    if (valid && !header.valid) {
        storage_append(header.data, total);
        storage_persist_length();
        header.valid = true;
    }
    uint8_t ack[9];
    memcpy(ack, p, 4);
    memcpy(ack + 4, p + 8, 4);
    ack[8] = valid ? 0 : 1;
    if (valid) stats.ackSuccess++;
    else stats.ackFailure++;
    ESP_LOGI(TAG, "HEADER_ACK session=%lu status=%u stored=%lu", (unsigned long)session, ack[8], (unsigned long)written);
    return msp_build(resp, ++outboundSequence, ASCENT_HEADER_ACK, ack, sizeof(ack));
}

static int handle_cmd(uint16_t cmd, const uint8_t *p, uint16_t len, uint8_t *resp)
{
    switch (cmd) {
    case ASCENT_HEADER:
        stats.headerPackets++;
        if (len >= HEADER_META) stats.headerBytes += len - HEADER_META;
        return receive_header(p, len, resp);
    case ASCENT_PING:
        if (len)
            return 0;
        ESP_LOGI(TAG, "PING written=%u%s", (unsigned)written, storageFull ? " (FULL)" : "");
        return msp_build(resp, msp.flag, cmd, (const uint8_t *)"ASCENT01", 8);

    case ASCENT_DATA:
        stats.dataPackets++;
        stats.dataBytes += len;
        if (!header.valid || len < 1 || len > DATA_MAX) {
            stats.gatedPackets++;
            return 0;
        }
        if (storage_append(p, len)) {
            stats.storedPackets++;
            stats.storedBytes += len;
        }
        return 0;

    case ASCENT_STATUS:
        if (len)
            return 0;
        return msp_build(resp, msp.flag, cmd, (const uint8_t[]){ storageFull ? 1 : 0 }, 1);

    default:
        ESP_LOGW(TAG, "unknown cmd 0x%04x", cmd);
        return 0;
    }
}

enum { P_IDLE, P_MAGIC, P_MAGIC2, P_DIR, P_FLAG, P_CMD_LO, P_CMD_HI,
       P_LEN_LO, P_LEN_HI, P_PAYLOAD, P_CRC };

static void msp_feed(uint8_t b)
{
    switch (msp.state) {
    case P_IDLE:
        if (b == '$') { msp.state = P_MAGIC; msp.crc = 0; }
        break;
    case P_MAGIC:
        msp.state = (b == 'X') ? P_MAGIC2 : P_IDLE;
        break;
    case P_MAGIC2:
        msp.state = (b == '<') ? P_FLAG : P_IDLE;
        break;
    case P_FLAG:
        msp.flag = b;
        msp.crc = crc8_dvb_s2(msp.crc, &b, 1);
        msp.state = P_CMD_LO;
        break;
    case P_CMD_LO:
        msp.cmd = b;
        msp.crc = crc8_dvb_s2(msp.crc, &b, 1);
        msp.state = P_CMD_HI;
        break;
    case P_CMD_HI:
        msp.cmd |= b << 8;
        msp.crc = crc8_dvb_s2(msp.crc, &b, 1);
        msp.state = P_LEN_LO;
        break;
    case P_LEN_LO:
        msp.len = b;
        msp.crc = crc8_dvb_s2(msp.crc, &b, 1);
        msp.state = P_LEN_HI;
        break;
    case P_LEN_HI:
        msp.len |= b << 8;
        msp.crc = crc8_dvb_s2(msp.crc, &b, 1);
        if (msp.len > MSP_MAX_PAYLOAD) {
            stats.lengthErrors++;
            msp.state = P_IDLE;
        } else {
            msp.got = 0;
            msp.state = msp.len ? P_PAYLOAD : P_CRC;
        }
        break;
    case P_PAYLOAD:
        msp.payload[msp.got++] = b;
        msp.crc = crc8_dvb_s2(msp.crc, &b, 1);
        if (msp.got == msp.len)
            msp.state = P_CRC;
        break;
    case P_CRC:
        if (b == msp.crc) {
            if (haveSequence) {
                const uint8_t delta = msp.flag - lastSequence;
                if (!delta) stats.sequenceRepeats++;
                else if (delta != 1) {
                    stats.sequenceGaps++;
                    stats.sequenceMissing += delta - 1;
                }
            }
            haveSequence = true;
            lastSequence = msp.flag;
            resp_len = handle_cmd(msp.cmd, msp.payload, msp.len, respbuf);
        } else {
            stats.crcErrors++;
        }
        msp.state = P_IDLE;
        break;
    }
}

static void receive_transaction(unsigned bits)
{
    stats.transactions++;
    stats.wireBytes += bits / 8;
    if (bits > TRANS_BYTES * 8 || bits % 8) {
        stats.lengthErrors++;
        return;
    }
    msp.state = P_IDLE;
    for (unsigned i = 0; i < bits / 8; i++) msp_feed(rxbuf[i]);
    if (msp.state != P_IDLE) stats.partialPackets++;
    msp.state = P_IDLE;
}

static void wait_transaction(spi_slave_transaction_t **result)
{
    esp_err_t error;
    do {
        error = spi_slave_get_trans_result(SPI2_HOST, result, pdMS_TO_TICKS(1000));
        if (error == ESP_ERR_TIMEOUT) {
            stats.waitTimeouts++;
            report_stats();
        }
        // A timed-out wait still owns this transaction and its DMA buffers.
    } while (error == ESP_ERR_TIMEOUT);
    ESP_ERROR_CHECK(error);
}

static bool selftest(void)
{
    const uint32_t addr = store->size - FLASH_SECTOR;
    static uint8_t sec[FLASH_SECTOR];
    static uint8_t cmp[FLASH_SECTOR];

    if (esp_partition_erase_range(store, addr, FLASH_SECTOR) != ESP_OK)
        return false;
    if (esp_partition_read(store, addr, sec, FLASH_SECTOR) != ESP_OK)
        return false;
    for (uint32_t i = 0; i < FLASH_SECTOR; i++)
        if (sec[i] != 0xFF)
            return false;

    for (uint32_t i = 0; i < FLASH_SECTOR; i++)
        sec[i] = (uint8_t)(i * 7);
    if (esp_partition_write(store, addr, sec, FLASH_SECTOR) != ESP_OK)
        return false;
    if (esp_partition_read(store, addr, cmp, FLASH_SECTOR) != ESP_OK)
        return false;
    if (memcmp(sec, cmp, FLASH_SECTOR) != 0)
        return false;

    esp_partition_erase_range(store, addr, FLASH_SECTOR);
    return true;
}

void app_main(void)
{
    store = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_type_t)0x40, "storage");
    if (!store) {
        ESP_LOGE(TAG, "storage partition not found");
        return;
    }
    ESP_LOGI(TAG, "storage: %s @0x%lx size=%u", store->label, (unsigned long)store->address, (unsigned)store->size);
    // Reserve the final sector for the startup self-test.
    capacity = store->size - HEADER_SIZE - FLASH_SECTOR;

    if (!storage_load()) {
        ESP_LOGE(TAG, "storage header init fail");
        return;
    }
    if (!selftest()) {
        ESP_LOGE(TAG, "selftest FAIL");
        return;
    }
    ESP_LOGI(TAG, "selftest PASS, resuming at offset=%u, capacity=%u", (unsigned)written, (unsigned)capacity);

    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    spi_slave_interface_config_t slvcfg = {
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_slave_initialize(SPI2_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO));
    ESP_LOGI(TAG, "spi slave ready: MOSI=%d MISO=%d SCK=%d CS=%d",
             PIN_MOSI, PIN_MISO, PIN_SCK, PIN_CS);

    spi_slave_transaction_t t = {0}, *ret;
    resp_len = msp_build(respbuf, ++outboundSequence, ASCENT_HEADER_REQ, (const uint8_t[4]){0}, 4);
    unsigned requestTicks = 0;

    for (;;) {
        memset(txbuf, 0xFF, TRANS_BYTES);
        if (resp_len > 0) {
            int n = resp_len < TRANS_BYTES ? resp_len : TRANS_BYTES;
            memcpy(txbuf, respbuf, n);
            resp_len = 0;
        }

        memset(rxbuf, 0, TRANS_BYTES);
        t.length = TRANS_BYTES * 8;
        t.tx_buffer = txbuf;
        t.rx_buffer = rxbuf;
        t.user = NULL;

        ESP_ERROR_CHECK(spi_slave_queue_trans(SPI2_HOST, &t, portMAX_DELAY));
        report_stats();
        wait_transaction(&ret);

        const int64_t start = esp_timer_get_time();
        receive_transaction(ret->trans_len);
        if (!header.session && ++requestTicks >= 250 && !resp_len) {
            requestTicks = 0;
            resp_len = msp_build(respbuf, ++outboundSequence, ASCENT_HEADER_REQ, (const uint8_t[4]){0}, 4);
        }
        const uint32_t elapsed = esp_timer_get_time() - start;
        if (elapsed > stats.processMaxUs) stats.processMaxUs = elapsed;
        if (elapsed > 1000) stats.processOverruns++;
    }
}
