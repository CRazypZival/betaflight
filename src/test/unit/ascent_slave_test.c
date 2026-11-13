#include <assert.h>
#include "../../../tools/SPI_LOG/ESP32blackboxtest/main/ascent_slave.c"

static uint8_t media[32768];
static esp_partition_t partition = { .size = sizeof(media) };
static unsigned writes;
static bool failWrite, failErase;
static unsigned waitCalls, queueCalls, timeoutsRemaining;
static spi_slave_transaction_t waitedTransaction;
int64_t esp_timer_get_time(void) { static int64_t now; return ++now; }
esp_err_t esp_partition_read(const esp_partition_t *p, uint32_t a, void *d, uint32_t n)
{ assert(a <= p->size && n <= p->size - a); memcpy(d, media + a, n); return ESP_OK; }
esp_err_t esp_partition_write(const esp_partition_t *p, uint32_t a, const void *d, uint32_t n)
{ assert(a <= p->size && n <= p->size - a); if (failWrite) return -1; memcpy(media + a, d, n); writes++; return ESP_OK; }
esp_err_t esp_partition_erase_range(const esp_partition_t *p, uint32_t a, uint32_t n)
{ assert(a <= p->size && n <= p->size - a); if (failErase) return -1; memset(media + a, 0xFF, n); return ESP_OK; }
const esp_partition_t *esp_partition_find_first(int t, esp_partition_type_t st, const char *n)
{ (void)t; (void)st; (void)n; return &partition; }
const char *esp_err_to_name(esp_err_t e) { (void)e; return "OK"; }
void vTaskDelete(void *p) { (void)p; }
void vTaskDelay(unsigned n) { (void)n; }
int xTaskCreate(void (*f)(void *), const char *n, unsigned s, void *p, unsigned pri, void *h)
{ (void)f; (void)n; (void)s; (void)p; (void)pri; (void)h; return pdPASS; }
int spi_slave_initialize(int h, const spi_bus_config_t *b, const spi_slave_interface_config_t *s, int d)
{ (void)h; (void)b; (void)s; (void)d; return 0; }
int spi_slave_queue_trans(int h, spi_slave_transaction_t *t, int d)
{ (void)h; (void)t; (void)d; queueCalls++; return 0; }
int spi_slave_get_trans_result(int h, spi_slave_transaction_t **t, int d)
{ (void)h; (void)d; waitCalls++; if (timeoutsRemaining) { timeoutsRemaining--; return ESP_ERR_TIMEOUT; } *t = &waitedTransaction; return 0; }

static void request(uint8_t seq, uint16_t cmd, const uint8_t *p, uint16_t n)
{
    uint8_t frame[512];
    int length = msp_build(frame, seq, cmd, p, n);
    resp_len = 0;
    msp.state = P_IDLE;
    for (int i = 0; i < length; i++) msp_feed(frame[i]);
    if (resp_len) {
        assert(!memcmp(respbuf, "$X<", 3));
        assert(crc8_dvb_s2(0, respbuf + 3, resp_len - 4) == respbuf[resp_len - 1]);
    }
}

static void put_le(uint8_t *p, uint32_t v, unsigned n)
{ for (unsigned i = 0; i < n; i++) p[i] = v >> (8 * i); }

static uint8_t rawHeader[600];
static uint32_t expectedCRC;
static uint8_t seq;
static void fragment(uint32_t session, unsigned offset, unsigned count)
{
    uint8_t p[DATA_MAX];
    put_le(p, session, 4);
    put_le(p + 4, sizeof(rawHeader), 2);
    put_le(p + 6, offset, 2);
    put_le(p + 8, expectedCRC, 4);
    memcpy(p + 12, rawHeader + offset, count);
    request(++seq, ASCENT_HEADER, p, count + 12);
}

static void assertAck(uint32_t session, unsigned status)
{
    assert(resp_len == 18 && read_le(respbuf + 4, 2) == ASCENT_HEADER_ACK);
    assert(read_le(respbuf + 8, 4) == session && read_le(respbuf + 12, 4) == expectedCRC);
    assert(respbuf[16] == status);
}

int main(void)
{
    store = &partition;
    capacity = sizeof(media) - HEADER_SIZE - FLASH_SECTOR;
    memset(media, 0xA5, sizeof(media));
    assert(storage_load() && !written && ((uint32_t *)media)[0] == HDR_MAGIC);
    puts("PASS storage header initialised");

    uint8_t data[DATA_MAX + 1];
    memset(data, 0x57, sizeof(data));
    request(1, ASCENT_DATA, data, 20);
    assert(!written && !resp_len);
    for (unsigned i = 0; i < sizeof(rawHeader); i++) rawHeader[i] = i * 7;
    assert(header_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926U);
    expectedCRC = header_crc32(rawHeader, sizeof(rawHeader));
    fragment(100, 0, 235); assert(!resp_len);
    fragment(100, 470, 130); assert(!resp_len);
    fragment(100, 600, 0); assertAck(100, 1);
    assert(!header.valid && !written);
    puts("PASS missing fragment causes immediate failure ACK with expected CRC; DATA gated");

    fragment(100, 235, 235);
    header.data[4] ^= 1;
    fragment(100, 600, 0); assertAck(100, 1);
    assert(!header.valid && !written);
    fragment(100, 0, 235);
    fragment(100, 600, 0); assertAck(100, 0);
    assert(header.valid && written == sizeof(rawHeader));
    assert(!memcmp(media + HEADER_SIZE, rawHeader, sizeof(rawHeader)));
    puts("PASS corrupt complete header fails CRC; retransmission repairs and appends raw header");

    unsigned beforeWrites = writes;
    fragment(100, 0, 235);
    fragment(100, 600, 0); assertAck(100, 0);
    fragment(100, 600, 0); assertAck(100, 0);
    assert(writes == beforeWrites && written == sizeof(rawHeader));
    puts("PASS repeated fragments and end packets ACK again without duplicating file header");

    request(8, ASCENT_DATA, data, DATA_MAX);
    assert(!resp_len && written == sizeof(rawHeader) + DATA_MAX);
    assert(!memcmp(media + HEADER_SIZE + sizeof(rawHeader), data, DATA_MAX));
    request(9, ASCENT_DATA, data, DATA_MAX + 1);
    assert(!resp_len && written == sizeof(rawHeader) + DATA_MAX);
    storageFull = true;
    request(10, ASCENT_DATA, data, 20);
    assert(!resp_len && written == sizeof(rawHeader) + DATA_MAX);
    storageFull = false;
    puts("PASS DATA is never ACKed; maximum accepted, oversized and full storage dropped");

    fragment(101, 600, 0); assertAck(101, 1);
    assert(!header.valid);
    request(11, ASCENT_DATA, data, 20);
    assert(written == sizeof(rawHeader) + DATA_MAX);
    fragment(101, 470, 130);
    fragment(101, 235, 235);
    fragment(101, 0, 235);
    fragment(101, 600, 0); assertAck(101, 0);
    assert(written == 2 * sizeof(rawHeader) + DATA_MAX);
    puts("PASS new session resets reassembly, accepts out-of-order fragments, gates DATA again");

    uint8_t p[13] = {0};
    put_le(p, 101, 4); put_le(p + 4, 600, 2); put_le(p + 6, 600, 2); put_le(p + 8, expectedCRC, 4);
    request(12, ASCENT_HEADER, p, 13); assert(!resp_len);
    put_le(p + 6, 0, 2); put_le(p + 8, expectedCRC ^ 1, 4);
    request(13, ASCENT_HEADER, p, 13); assert(!resp_len);
    puts("PASS inconsistent metadata and out-of-range fragments rejected");
    storage_persist_length();
    uint32_t hdr[2];
    esp_partition_read(store, 0, hdr, sizeof(hdr));
    assert(hdr[0] == HDR_MAGIC && hdr[1] == written);
    puts("PASS length persisted to header sector");

    memset(&stats, 0, sizeof(stats)); haveSequence = false;
    request(254, ASCENT_DATA, data, 20);
    request(255, ASCENT_DATA, data, 20);
    request(0, ASCENT_DATA, data, 20);
    request(3, ASCENT_DATA, data, 20);
    request(3, ASCENT_DATA, data, 20);
    assert(stats.dataPackets == 5 && stats.dataBytes == 100);
    assert(stats.storedPackets == 5 && stats.storedBytes == 100);
    assert(stats.sequenceGaps == 1 && stats.sequenceMissing == 2 && stats.sequenceRepeats == 1);
    failWrite = true; request(4, ASCENT_DATA, data, 20); failWrite = false;
    assert(stats.dataPackets == 6 && stats.storedPackets == 5 && stats.storageErrors == 1);
    storageFull = true; request(5, ASCENT_DATA, data, 20); storageFull = false;
    assert(stats.storageDrops == 1 && stats.storedPackets == 5);
    header.valid = false; request(6, ASCENT_DATA, data, 20);
    assert(stats.gatedPackets == 1 && stats.dataPackets == 8);
    failErase = true; storage_persist_length(); failErase = false;
    failWrite = true; storage_persist_length(); failWrite = false;
    assert(stats.persistErrors == 2);
    puts("PASS receive/store/drop counters, sequence rollover/gaps/repeats, flash failures");

    int length = msp_build(rxbuf, 7, ASCENT_DATA, data, 20);
    rxbuf[length - 1] ^= 1;
    receive_transaction(length * 8);
    assert(stats.crcErrors == 1);
    receive_transaction(8 * 8);
    assert(stats.partialPackets == 1);
    receive_transaction(TRANS_BYTES * 8 + 8);
    receive_transaction(7);
    assert(stats.lengthErrors == 2 && stats.transactions == 4);
    puts("PASS CRC, partial and oversized transaction counters with bounded receive loop");

    const unsigned queued = queueCalls;
    memset(txbuf, 0xA5, sizeof(txbuf));
    spi_slave_transaction_t *result = NULL;
    timeoutsRemaining = 2;
    wait_transaction(&result);
    assert(waitCalls == 3 && stats.waitTimeouts == 2 && queueCalls == queued);
    assert(result == &waitedTransaction);
    for (unsigned i = 0; i < sizeof(txbuf); i++) assert(txbuf[i] == 0xA5);
    puts("PASS wait timeout retains queued transaction and DMA buffers without requeue");
    return 0;
}
