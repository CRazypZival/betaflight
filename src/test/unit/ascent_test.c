#include <assert.h>
#include <stdio.h>
#include "../../main/drivers/ascent.c"

uint8_t armingFlags, systemState;
int16_t debug[8] = {101, -202, 303, -404, 505, -606, 707, -808};
static const int16_t expectedDebug[8] = {101, -202, 303, -404, 505, -606, 707, -808};
static uint32_t clockUs, dmaUntil;
static unsigned frames;
static uint8_t stream[16384];
static uint32_t writePtr;
static uint8_t lastSeq;
static uint16_t receivedPacketEnds[512];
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
    assert(s[0].callback(0) == BUS_READY);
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
    assert(len && tx[8] == 'I');
    memcpy(stream + writePtr, tx + 8, len);
    writePtr += len;
    assert(frames < sizeof(receivedPacketEnds) / sizeof(receivedPacketEnds[0]));
    receivedPacketEnds[frames] = writePtr;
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
    assert(!memcmp(debug, expectedDebug, sizeof(debug)));
    clockUs = dmaUntil = 0;
    pendingSegments = NULL; sharedBusyUntil = 0; dmaEnabled = true;
    armingFlags = 0; systemState = SYSTEM_STATE_READY;
    frames = 0; writePtr = 0; lastSeq = 0;
    headerPackets = headerEnds = polls = replyLength = 0;
    ascentSetPacketHoldUs(ASCENT_PACKET_HOLD_MIN_US);
    memset(receivedHeader, 0, sizeof(receivedHeader));
    memset(stream, 0, sizeof(stream));
    ringHead = ringTail = 0;
    committedHead = 0;
    writingFrame = droppingFrame = false;
    memset(packetEnds, 0, sizeof(packetEnds));
    transaction.sequence = 0;
    ascentAvailable = false;
    transaction.state = ASCENT_IDLE;
    transaction.nextFrameUs = 0;
    ascentInit();
    assert(ascentIsAvailable());
    assert(ascentGetStats()->status == ASCENT_STATUS_READY);
    assert(!memcmp(debug, expectedDebug, sizeof(debug)));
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

static bool putFrame(uint8_t kind, unsigned length)
{
    uint8_t data[ASCENT_CHUNK + 1];
    memset(data, 0x21, sizeof(data));
    data[0] = kind;
    ascentBeginFrame();
    ascentWrite(data, length);
    return ascentEndFrame();
}

static void holdPacket(void)
{
    transaction.nextFrameUs = clockUs + 1000000;
}

int main(void)
{
    uint8_t data[600], big[5000], savedFrame[sizeof(frameBuf)];
    for (unsigned i = 0; i < sizeof(data); i++) data[i] = i * 7;
    memset(big, 0x5A, sizeof(big));

    reset(); holdPacket();
    assert(putFrame('I', 80));
    assert(putFrame('P', 50));
    assert(putFrame('I', 80));
    assert(putFrame('P', 37));
    assert(packet.length == 0 && stats.queuedPackets == 1);
    assert(!putFrame('P', 1));
    assert(putFrame('I', 80));
    ascentFlushPacket();
    transaction.nextFrameUs = clockUs;
    drain(100);
    assert(frames == 2 && receivedPacketEnds[0] == 247 && writePtr == 327);
    assert(stream[0] == 'I' && stream[130] == 'I' && stream[247] == 'I');
    puts("PASS whole frames, exact limit, periodic I inside packet, P overflow retries as I");

    reset(); holdPacket();
    ascentBeginFrame();
    ascentWrite((const uint8_t *)"I", 1);
    drain(10);
    assert(!frames && !ascentFlushed());
    ascentWrite(data, 99);
    assert(ascentEndFrame());
    transaction.nextFrameUs = clockUs;
    drain(2);
    assert(!frames && packet.length == 100);
    ascentFlushPacket(); drain(30);
    assert(frames == 1 && writePtr == 100);
    puts("PASS incomplete frame and editable packet tail cannot reach DMA");

    reset();
    assert(ascentGetPacketHoldUs() == ASCENT_PACKET_HOLD_MIN_US);
    assert(putFrame('I', 40));
    assert(putFrame('P', 20));
    drain(3);
    assert(!frames && packet.length == 60 && !ascentNeedsIFrame());
    assert(stats.idleStarved == 0);
    assert(putFrame('P', 20));
    assert(packet.length == 80 && !ascentNeedsIFrame());
    clockUs = packet.startedUs + 3999;
    ascentUpdate();
    assert(packet.length == 80 && !pendingSegments);
    clockUs = packet.startedUs + 4000;
    ascentUpdate();
    assert(packet.length == 0 && pendingSegments && transaction.command == ASCENT_MSP_DATA);
    assert(ascentNeedsIFrame());
    clockUs = dmaUntil;
    completeDMA();
    assert(frames == 1 && receivedPacketEnds[0] == 80 && stream[40] == 'P');
    puts("PASS empty SPI queue holds I/P frames together until the 4 ms deadline");

    reset();
    clockUs = UINT32_MAX - 2000;
    holdPacket();
    assert(putFrame('I', 40));
    const uint32_t wrappedPacketStart = packet.startedUs;
    clockUs = wrappedPacketStart + 3999;
    ascentUpdate();
    assert(packet.length == 40 && !pendingSegments);
    clockUs = wrappedPacketStart + 4000;
    ascentUpdate();
    assert(packet.length == 0 && stats.queuedPackets == 1);
    puts("PASS packet hold deadline handles micros wraparound");

    reset();
    ascentSetPacketHoldUs(ASCENT_PACKET_HOLD_MAX_US + 1);
    assert(ascentGetPacketHoldUs() == ASCENT_PACKET_HOLD_MAX_US);
    puts("PASS packet hold deadline is capped at 16 ms");

    reset(); holdPacket();
    assert(putFrame('I', 100));
    assert(putFrame('P', 100));
    assert(putFrame('S', 10));
    assert(!putFrame('E', 40));
    assert(ascentBeginRebase());
    assert(putFrame('I', 110));
    assert(packet.length == 160 && packet.mainCount == 1);
    assert(packet.data[0] == 'I' && packet.data[110] == 'S' && packet.data[120] == 'E');
    assert(putFrame('P', 30));
    ascentFlushPacket(); transaction.nextFrameUs = clockUs; drain(100);
    assert(frames == 2 && receivedPacketEnds[0] == 100 && writePtr == 290);
    puts("PASS auxiliary overflow rebases the unsent last sample and retains its trailing frames");

    reset(); holdPacket();
    assert(putFrame('I', 100));
    assert(putFrame('P', 100));
    assert(!putFrame('G', 100));
    assert(ascentBeginRebase());
    assert(!putFrame('I', 200));
    assert(packet.length == 200 && ascentNeedsIFrame());
    assert(!putFrame('P', 10));
    assert(putFrame('I', 70));
    ascentFlushPacket(); transaction.nextFrameUs = clockUs; drain(100);
    assert(frames == 2 && receivedPacketEnds[0] == 200 && writePtr == 270);
    puts("PASS impossible auxiliary rebase leaves the original packet intact and forces I recovery");

    reset(); holdPacket();
    assert(!putFrame('S', 10));
    assert(!putFrame('P', 10));
    assert(!putFrame('I', ASCENT_CHUNK + 1));
    assert(!putFrame('P', 10));
    assert(putFrame('I', ASCENT_CHUNK));
    ascentFlushPacket(); transaction.nextFrameUs = clockUs; drain(100);
    assert(frames == 1 && writePtr == ASCENT_CHUNK && stats.oversizedFrames == 1);
    puts("PASS no auxiliary-only packets, no oversized prefix, no dependent P after a drop");

    reset(); holdPacket();
    for (unsigned i = 0; i < 17; i++) {
        assert(putFrame('I', 247));
        ascentFlushPacket();
    }
    assert(stats.droppedMainFrames == 1 && ringHead == 3952 && committedHead == 3952);
    transaction.nextFrameUs = clockUs; drain(200);
    assert(frames == 16 && writePtr == 3952);
    holdPacket(); assert(putFrame('I', 200)); ascentFlushPacket();
    transaction.nextFrameUs = clockUs; drain(100);
    assert(frames == 17 && writePtr == 4152);
    puts("PASS full ring drops complete packets; wrapped packet remains intact");

    reset(); holdPacket(); assert(putFrame('I', 100)); ascentFlushPacket();
    transaction.nextFrameUs = clockUs; tick();
    assert(transaction.state == ASCENT_SENDING);
    dmaUntil = clockUs + 50000;
    assert(putFrame('I', 100)); ascentFlushPacket();
    drain(20); assert(writePtr == 0);
    drain(100); assert(writePtr == 200 && ascentFlushed());
    puts("PASS delayed asynchronous DMA retains buffers and ordered packet boundaries");

    reset(); assert(putFrame('I', 100)); ascentFlushPacket();
    sharedBusyUntil = clockUs + 10000;
    drain(5); assert(!pendingSegments && ringTail == 0);
    drain(100); assert(writePtr == 100);
    puts("PASS shared SPI bus is respected");

    reset(); dmaEnabled = false;
    assert(putFrame('I', 100)); ascentFlushPacket(); tick();
    assert(!ascentIsAvailable() && !pendingSegments && ascentFlushed() && !ascentWriteFree());
    assert(ascentGetStats()->status == ASCENT_STATUS_DMA_UNAVAILABLE);
    puts("PASS missing DMA disables logging without blocking");

    reset(); assert(putFrame('I', 100)); ascentFlushPacket(); tick();
    busSegment_t *inFlight = pendingSegments;
    memcpy(savedFrame, frameBuf, sizeof(savedFrame));
    dmaUntil = clockUs + 1000000000;
    drain(110);
    assert(!ascentIsAvailable() && ascentFlushed());
    assert(ascentGetStats()->status == ASCENT_STATUS_DMA_TIMEOUT);
    putFrame('I', 100); tick();
    assert(pendingSegments == inFlight && !memcmp(frameBuf, savedFrame, sizeof(savedFrame)));
    dmaUntil = clockUs - 1; tick();
    assert(frames == 1);
    puts("PASS DMA timeout preserves storage for late interrupt");

    reset();
    for (unsigned i = 0; i < 260; i++) {
        assert(putFrame('I', 2)); ascentFlushPacket(); drain(10);
    }
    assert(frames == 260 && lastSeq == 4 && writePtr == 520);
    puts("PASS sequence rollover and packet delivery");

    reset();
    assert(putFrame('I', 100)); ascentFlushPacket(); tick();
    clockUs = dmaUntil; completeDMA();
    const uint32_t completedAt = transaction.completedUs;
    // The default inter-packet gap is a tunable; assert against the configured
    // value rather than a literal so changing the default cannot silently
    // invalidate this test.
    const uint32_t defaultGap = ascentGetFrameGap();
    clockUs = completedAt + defaultGap - 100;
    ascentUpdate();
    assert(!pendingSegments && transaction.nextFrameUs == completedAt + defaultGap);
    assert(stats.dataPackets == 1 && stats.dataBytes == 100 && stats.dmaMaxUs >= 100);
    assert(putFrame('I', 100)); ascentFlushPacket();
    clockUs = completedAt + defaultGap;
    ascentUpdate();
    assert(pendingSegments && stats.gapMinUs >= defaultGap && stats.gapMinUs < defaultGap + 10);
    puts("PASS gap starts in DMA callback, completed DATA counted once, no extra scheduling turn");

    reset(); assert(putFrame('I', 100)); ascentFlushPacket(); tick();
    clockUs = dmaUntil; completeDMA();
    sharedBusyUntil = clockUs + 300000;
    clockUs += 150000; ascentUpdate();
    assert(stats.dataPackets == 1 && !stats.dmaTimeouts && ascentIsAvailable());
    puts("PASS delayed task and another SPI user do not cause false DMA timeout");

    reset(); clockUs = UINT32_MAX - 400;
    sharedBusyUntil = clockUs;
    assert(putFrame('I', 100)); ascentFlushPacket();
    transaction.nextFrameUs = clockUs;
    ascentUpdate(); clockUs = dmaUntil; completeDMA();
    const uint32_t wrapEnd = transaction.completedUs;
    clockUs = wrapEnd + 1001; ascentUpdate();
    assert(pendingSegments && !stats.dmaTimeouts);
    puts("PASS gap and completion timestamps wrap safely");

    reset(); assert(putFrame('I', 100)); ascentFlushPacket(); tick();
    dmaUntil = clockUs + 200000; drain(110);
    assert(stats.dmaTimeouts == 1 && !stats.dataPackets);
    drain(20); assert(stats.dmaTimeouts == 1);
    ascentRecordLogTime(600, 312); ascentRecordLogTime(100, 312);
    assert(stats.logMaxUs == 600 && stats.logOverruns == 1);
    puts("PASS DMA timeout counted once and encoder loop overrun measured");

    reset(); assert(putFrame('I', 100)); ascentFlushPacket();
    memset(packetEnds, 0, sizeof(packetEnds)); tick();
    assert(stats.queueErrors == 1 && !ascentIsAvailable() && !pendingSegments);
    puts("PASS corrupted packet boundary stops bounded scan without looping forever");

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
    assert(header.state == HEADER_SENDING && cmp32(clockUs, timeout) < 0 && stats.retries == 1);
    queueAck(header.session, header.crc, 1); deliverReply();
    assert(stats.retries == 1 && header.offset);
    waitHeader();
    const unsigned headerEndCount = headerEnds;
    for (unsigned i = 0; i < 250 && headerEnds == headerEndCount; i++) tick();
    assert(headerEnds == headerEndCount + 1 && stats.retries == 2 && !frames);
    waitHeader(); queueAck(header.session, header.crc, 0); deliverReply();
    queueAck(header.session, header.crc, 1); deliverReply();
    assert(ascentHeaderReady() && stats.retries == 2);
    assert(putFrame('I', 20)); ascentFlushPacket(); drain(50);
    assert(frames == 1 && writePtr == 20);
    puts("PASS segmented header retry, immediate failure, duplicate failure, ACK loss timeout and DATA release");

    reset(); ascentBeginHeader(); ascentWrite(data, 40); ascentEndHeader();
    for (unsigned i = 0; i < 20 && !transaction.headerEnd; i++) tick();
    assert(pendingSegments && transaction.headerEnd);
    dmaUntil = clockUs + 50000;
    for (unsigned i = 0; i < 20; i++) tick();
    assert(header.state == HEADER_SENDING && !header.sent);
    dmaUntil = clockUs; tick();
    assert(header.state == HEADER_WAIT_ACK && cmp32(header.ackDeadline, clockUs) > 99000);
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
    assert(!ascentIsAvailable() && ascentGetStats()->status == ASCENT_STATUS_HEADER_OVERFLOW);
    puts("PASS cancellation preserves in-flight DMA; oversized header disables device without overflow");

    ascentRecordBlackboxState(16, 1);
    ascentRecordLogTime(200, 100);
    ascentResetStats();
    assert(ascentGetStats()->status == ASCENT_STATUS_HEADER_OVERFLOW);
    assert(ascentGetStats()->blackboxState == 16 && ascentGetStats()->blackboxMode == 1);
    assert(!ascentIsAvailable() && !stats.logMaxUs && !stats.logOverruns);
    assert(!stats.headerPackets && !stats.headerBytes && !stats.polls);
    assert(!memcmp(debug, expectedDebug, sizeof(debug)));
    puts("PASS diagnostics use private stats, counter reset preserves status, public debug stays unchanged");
    return 0;
}
