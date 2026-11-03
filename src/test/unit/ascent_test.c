#include <assert.h>
#include <stdio.h>
#include "../../main/drivers/ascent.c"

uint8_t armingFlags, systemState;
int16_t debug[8];
static uint32_t clockUs, dmaUntil;
static unsigned frames;
static uint8_t stream[16384];
static uint32_t writePtr;
static uint8_t lastSeq;
static uint16_t packetEnds[512];
static busSegment_t *pendingSegments;
static bool dmaEnabled = true;
static uint32_t sharedBusyUntil;
static uint8_t reply[256], receivedHeader[ASCENT_HEADER_CAPACITY];
static unsigned headerPackets, headerEnds, polls, replyLength;

uint32_t micros(void) { return clockUs++; }
uint32_t millis(void) { return clockUs / 1000; }
void delay(unsigned ms) { clockUs += ms * 1000; }
bool spiIsBusy(const extDevice_t *dev) { UNUSED(dev); return pendingSegments || cmp32(clockUs, sharedBusyUntil) < 0; }
bool spiUseSDO_DMA(const extDevice_t *dev) { UNUSED(dev); return dmaEnabled; }
bool spiUseDMA(const extDevice_t *dev) { UNUSED(dev); return dmaEnabled; }

void spiSequence(const extDevice_t *dev, busSegment_t *s)
{
    UNUSED(dev);
    assert(!spiIsBusy(dev));
    pendingSegments = s;
    dmaUntil = clockUs + 100;
}

static void completeDMA(void)
{
    busSegment_t *s = pendingSegments;
    pendingSegments = NULL;
    assert(s[0].negateCS && !s[1].len && !s[1].negateCS);
    uint8_t *tx = s[0].u.buffers.txData;
    assert(s[0].u.buffers.rxData);
    if (replyLength) {
        assert(replyLength <= (unsigned)s[0].len);
        memcpy(s[0].u.buffers.rxData, reply, replyLength);
        replyLength = 0;
    }
    assert(s[0].len % 4 == 0);
    assert(s[0].len <= 256);
    if (tx[0] == 0xFF) {
        assert(s[0].len == ASCENT_POLL_BYTES);
        for (int i = 0; i < s[0].len; i++) assert(tx[i] == 0xFF);
        polls++;
        return;
    }
    assert(tx[0] == '$' && tx[1] == 'X' && tx[2] == '<');
    assert(tx[3] != lastSeq);
    lastSeq = tx[3];
    const uint16_t cmd = tx[4] | tx[5] << 8;
    const uint16_t len = tx[6] | tx[7] << 8;
    assert(len <= ASCENT_CHUNK);
    assert(s[0].len == ((len + 12) & ~3));
    for (int i = len + 9; i < s[0].len; i++) assert(tx[i] == 0xFF);
    assert(crc8_dvb_s2(0, tx + 3, len + 5) == tx[len + 8]);
    if (cmd == ASCENT_MSP_HEADER) {
        const unsigned offset = readLE(tx + 14, 2);
        if (readLE(tx + 8, 4) != header.session) return;
        assert(readLE(tx + 12, 2) == header.length);
        assert(readLE(tx + 16, 4) == header.crc);
        assert(len >= 12 && offset + len - 12 <= sizeof(receivedHeader));
        memcpy(receivedHeader + offset, tx + 20, len - 12);
        headerPackets++;
        if (len == 12) {
            assert(offset == header.length);
            headerEnds++;
        }
        return;
    }
    assert(cmd == ASCENT_MSP_DATA && header.state == HEADER_READY && header.recording);
    memcpy(stream + writePtr, tx + 8, len);
    writePtr += len;
    assert(frames < sizeof(packetEnds) / sizeof(packetEnds[0]));
    packetEnds[frames] = writePtr;
    frames++;
}

static void tick(void)
{
    clockUs += 1000;
    if (pendingSegments && cmp32(clockUs, dmaUntil) >= 0) {
        completeDMA();
    }
    ascentUpdate();
}
static void drain(unsigned ticks)
{
    for (unsigned i = 0; i < ticks; i++) tick();
}
static void reset(void)
{
    clockUs = dmaUntil = 0;
    pendingSegments = NULL; sharedBusyUntil = 0; dmaEnabled = true;
    armingFlags = 0; systemState = SYSTEM_STATE_READY;
    frames = 0; writePtr = 0; lastSeq = 0;
    headerPackets = headerEnds = polls = replyLength = 0;
    memset(receivedHeader, 0, sizeof(receivedHeader));
    memset(stream, 0, sizeof(stream));
    ringHead = ringTail = 0;
    committedHead = frameStart = 0;
    writingFrame = droppingFrame = false;
    memset(frameEnds, 0, sizeof(frameEnds));
    memset(debug, 0, sizeof(debug));
    transaction.sequence = 0;
    ascentAvailable = false;
    transaction.state = ASCENT_IDLE;
    transaction.nextFrameUs = 0;
    ascentInit();
    assert(ascentIsAvailable());
    header.state = HEADER_READY;
    ascentSetRecording(true);
}

static void queueAck(uint32_t session, uint32_t crc, uint8_t status)
{
    uint8_t payload[9];
    writeLE(payload, session, 4);
    writeLE(payload + 4, crc, 4);
    payload[8] = status;
    replyLength = buildFrame(reply, 78, ASCENT_MSP_HEADER_ACK, payload, sizeof(payload));
}

static void waitHeader(void)
{
    for (unsigned i = 0; i < 1000 && header.state != HEADER_WAIT_ACK; i++) tick();
    assert(header.state == HEADER_WAIT_ACK);
}

static void deliverReply(void)
{
    for (unsigned i = 0; i < 20 && replyLength; i++) tick();
    assert(!replyLength);
}

int main(void)
{
    uint8_t data[600];
    for (unsigned i = 0; i < sizeof(data); i++) data[i] = i * 7;

    puts("PASS init enables device");

    reset();
    ascentWrite(data, sizeof(data));
    assert(!ascentFlushed());
    drain(2000);
    assert(ascentFlushed() && frames == 3 && writePtr == sizeof(data));
    assert(memcmp(stream, data, sizeof(data)) == 0);
    puts("PASS streamed bytes arrive in order across chunked DATA frames");

    reset();
    ascentWrite(data, ASCENT_CHUNK);
    drain(100);
    assert(frames == 1);
    puts("PASS frame pacing honours gap");

    reset();
    uint8_t big[5000];
    memset(big, 0x5A, sizeof(big));
    ascentWrite(big, sizeof(big));
    assert(ascentWriteFree() == 0);
    drain(60000);
    assert(writePtr == ASCENT_RING_SIZE - 1);
    assert(memcmp(stream, big, writePtr) == 0);
    puts("PASS ring overflow drops newest bytes and preserves enqueued prefix");

    reset();
    ascentWrite(data, 256);
    tick();
    assert(transaction.state == ASCENT_SENDING);
    dmaUntil = clockUs + 1000000000;
    ascentWrite(data, 10);
    for (int i = 0; i < 50; i++) tick();
    assert(writePtr == 0);
    dmaUntil = clockUs - 1;
    for (int i = 0; i < 100 && writePtr != 266; i++) tick();
    assert(writePtr == 266);
    puts("PASS delayed DMA completion keeps buffers alive and does not block");

    reset();
    sharedBusyUntil = clockUs + 10000;
    ascentWrite(data, 256);
    for (int i = 0; i < 5; i++) tick();
    assert(!pendingSegments && ringTail == 0);
    drain(100);
    assert(writePtr == 256 && memcmp(stream, data, 256) == 0);
    puts("PASS shared SPI bus remains untouched while busy");

    reset(); dmaEnabled = false;
    ascentWrite(data, 256); tick();
    assert(!ascentIsAvailable() && !pendingSegments && frames == 0);
    assert(ascentFlushed() && ascentWriteFree() == 0);
    puts("PASS missing DMA stops logging without a blocking fallback");

    reset();
    ascentWrite(data, 256); tick();
    busSegment_t *inFlight = pendingSegments;
    uint8_t savedFrame[sizeof(frameBuf)];
    memcpy(savedFrame, frameBuf, sizeof(savedFrame));
    dmaUntil = clockUs + 1000000000;
    for (int i = 0; i < 110; i++) tick();
    assert(!ascentIsAvailable() && ascentFlushed());
    ascentWrite(data, 256); tick();
    assert(pendingSegments == inFlight && memcmp(frameBuf, savedFrame, sizeof(savedFrame)) == 0);
    dmaUntil = clockUs - 1; tick();
    assert(frames == 1 && !ascentIsAvailable());
    puts("PASS DMA timeout disables logging and preserves buffers for a late ISR");

    reset();
    for (int i = 0; i < 10; i++) {
        ascentWrite(data, 100);
        assert((int)ascentWriteFree() == ASCENT_RING_SIZE - 1 - 100 * (i + 1));
    }
    puts("PASS write free space accounting");

    reset();
    ascentBeginFrame();
    ascentWrite(data, 100);
    drain(10);
    assert(frames == 0 && !ascentFlushed());
    ascentWrite(data + 100, 100);
    ascentEndFrame();
    drain(100);
    assert(frames == 1 && writePtr == 200 && memcmp(stream, data, 200) == 0);
    puts("PASS incomplete frame cannot be transmitted");

    reset();
    const uint16_t sizes[] = { 50, 100, 97, 1, 246, 150, 150, 50 };
    uint8_t expected[2048];
    uint16_t ends[sizeof(sizes) / sizeof(sizes[0])];
    unsigned total = 0;
    for (unsigned i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        ascentBeginFrame();
        ascentWrite(data, sizes[i]);
        ascentEndFrame();
        memcpy(expected + total, data, sizes[i]);
        total += sizes[i];
        ends[i] = total;
    }
    drain(200);
    assert(writePtr == total && memcmp(stream, expected, total) == 0);
    assert(frames == 4 && packetEnds[0] == 247 && packetEnds[1] == 494);
    for (unsigned i = 0; i < frames; i++) {
        bool found = false;
        for (unsigned j = 0; j < sizeof(ends) / sizeof(ends[0]); j++) {
            found |= packetEnds[i] == ends[j];
        }
        assert(found);
    }
    puts("PASS packets contain only complete frames and coalesce multiple frames");

    reset();
    ascentBeginFrame(); ascentWrite(data, ASCENT_CHUNK); ascentEndFrame();
    ascentBeginFrame(); ascentWrite(data, ASCENT_CHUNK + 1); ascentEndFrame();
    ascentBeginFrame(); ascentWrite(data, 10); ascentEndFrame();
    drain(100);
    assert(debug[6] == 1 && debug[3] == 0 && frames == 2);
    assert(writePtr == ASCENT_CHUNK + 10 && packetEnds[0] == ASCENT_CHUNK);
    assert(memcmp(stream, data, ASCENT_CHUNK) == 0);
    assert(memcmp(stream + ASCENT_CHUNK, data, 10) == 0);
    puts("PASS exact maximum frame accepted, oversized frame dropped whole, next frame intact");

    reset();
    for (unsigned i = 0; i < 16; i++) {
        ascentBeginFrame(); ascentWrite(data, ASCENT_CHUNK); ascentEndFrame();
    }
    ascentBeginFrame(); ascentWrite(data, 200); ascentEndFrame();
    assert(debug[3] == 1 && ringHead == 3952 && committedHead == 3952);
    drain(200);
    assert(writePtr == 3952 && frames == 16);
    ascentBeginFrame(); ascentWrite(data, 200); ascentEndFrame();
    drain(100);
    assert(frames == 17 && writePtr == 4152 && packetEnds[16] == 4152);
    assert(memcmp(stream + 3952, data, 200) == 0);
    puts("PASS ring full rolls back whole frame; frame across ring wrap remains one packet");

    reset();
    for (unsigned i = 0; i < 260; i++) {
        ascentBeginFrame(); ascentWrite(data, 2); ascentEndFrame();
        drain(10);
    }
    assert(frames == 260 && lastSeq == 4 && writePtr == 520);
    puts("PASS sequence wrap preserves frame delivery");

    reset(); ascentCancelLog();
    replyLength = buildFrame(reply, 9, ASCENT_MSP_HEADER_REQ, (const uint8_t[4]){0}, 4);
    deliverReply();
    assert(ascentTakeHeaderRequest() && !ascentTakeHeaderRequest() && polls);
    armingFlags = ARMED;
    replyLength = buildFrame(reply, 10, ASCENT_MSP_HEADER_REQ, (const uint8_t[4]){0}, 4);
    deliverReply();
    assert(!ascentTakeHeaderRequest());
    armingFlags = 0;
    puts("PASS idle clocks receive preflight REQ; armed REQ ignored");

    ascentBeginHeader();
    ascentWrite((const uint8_t *)"123456789", 9);
    ascentEndHeader();
    assert(header.crc == 0xCBF43926U);
    waitHeader();
    assert(headerPackets == 2 && headerEnds == 1 && !frames);
    assert(!memcmp(receivedHeader, "123456789", 9));
    queueAck(header.session + 1, header.crc, 0); deliverReply();
    assert(!ascentHeaderReady());
    queueAck(header.session, header.crc ^ 1, 0); deliverReply();
    assert(!ascentHeaderReady());
    queueAck(header.session, header.crc, 2); deliverReply();
    assert(!ascentHeaderReady());
    queueAck(header.session, header.crc, 0); reply[17] ^= 1; deliverReply();
    assert(!ascentHeaderReady());
    queueAck(header.session, header.crc, 0); deliverReply();
    assert(ascentHeaderReady() && !header.recording && !frames);
    puts("PASS CRC32 known vector, explicit end packet, ACK validation and preflight gating");

    const uint32_t oldSession = header.session, oldCRC = header.crc;
    replyLength = buildFrame(reply, 11, ASCENT_MSP_HEADER_REQ, (const uint8_t[4]){0}, 4);
    deliverReply();
    assert(header.session == oldSession && !ascentHeaderReady());
    waitHeader();
    queueAck(header.session, header.crc, 0); deliverReply();
    assert(ascentHeaderReady());
    puts("PASS repeated preflight REQ reuses the cached session and header");

    ascentBeginHeader(); ascentWrite(data, sizeof(data)); ascentEndHeader();
    const unsigned previousPackets = headerPackets;
    queueAck(oldSession, oldCRC, 0); deliverReply();
    assert(!ascentHeaderReady() && header.session != oldSession);
    ascentSetRecording(true);
    ascentBeginFrame(); ascentWrite(data, 10); ascentEndFrame();
    waitHeader();
    assert(headerPackets == previousPackets + 4 && !frames && ringHead == ringTail);
    assert(!memcmp(receivedHeader, data, sizeof(data)));
    const uint32_t timeout = header.ackDeadline;
    queueAck(header.session, header.crc, 1); deliverReply();
    assert(header.state == HEADER_SENDING && cmp32(clockUs, timeout) < 0 && debug[7] == 1);
    queueAck(header.session, header.crc, 1); deliverReply();
    assert(debug[7] == 1 && header.offset);
    waitHeader();
    const unsigned headerEndCount = headerEnds;
    for (unsigned i = 0; i < 250 && headerEnds == headerEndCount; i++) tick();
    assert(headerEnds == headerEndCount + 1 && debug[7] == 2 && !frames);
    waitHeader(); queueAck(header.session, header.crc, 0); deliverReply();
    queueAck(header.session, header.crc, 1); deliverReply();
    assert(ascentHeaderReady() && debug[7] == 2);
    ascentBeginFrame(); ascentWrite(data, 20); ascentEndFrame(); drain(50);
    assert(frames == 1 && writePtr == 20);
    puts("PASS segmented header retry, immediate failure, duplicate failure, ACK loss timeout and DATA release");

    reset(); ascentBeginHeader(); ascentWrite(data, 40); ascentEndHeader();
    for (unsigned i = 0; i < 20 && !transaction.headerEnd; i++) tick();
    assert(pendingSegments && transaction.headerEnd);
    dmaUntil = clockUs + 50000;
    for (unsigned i = 0; i < 20; i++) tick();
    assert(header.state == HEADER_SENDING && !header.sent);
    dmaUntil = clockUs; tick();
    assert(header.state == HEADER_WAIT_ACK && cmp32(header.ackDeadline, clockUs) > 199000);
    puts("PASS ACK timeout starts only after end-packet DMA completion");

    reset(); ascentBeginHeader(); ascentWrite(data, 40); ascentEndHeader(); tick();
    assert(pendingSegments);
    memcpy(savedFrame, frameBuf, sizeof(savedFrame));
    ascentCancelLog(); ascentBeginHeader(); ascentWrite(data, 10);
    assert(!memcmp(frameBuf, savedFrame, sizeof(savedFrame)));
    tick();
    assert(header.state == HEADER_BUILDING && !header.sent);
    ascentWrite(big, sizeof(big)); ascentWrite(big, sizeof(big)); ascentWrite(big, sizeof(big));
    ascentWrite(big, sizeof(big));
    assert(!ascentIsAvailable() && debug[0] == 10);
    puts("PASS cancellation preserves in-flight DMA; oversized header disables device without overflow");
    return 0;
}
