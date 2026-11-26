/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <string.h>

#include "platform.h"

#ifdef USE_ASCENT

#include "common/maths.h"
#include "drivers/ascent.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "pg/bus_spi.h"

#define ASCENT_SPI_SPEED_HZ      8000000
#define ASCENT_FRAME_GAP_US      100
// Runtime-overridable inter-packet gap. The default is the value agreed with the
// receiver; `ascent gap <us>` lets a bench sweep find where the link saturates
// without reflashing for every candidate.
static uint16_t frameGapUs = ASCENT_FRAME_GAP_US;
static uint16_t packetHoldUs = ASCENT_PACKET_HOLD_MIN_US;

void ascentSetFrameGap(uint16_t us)
{
    // Below one DMA transaction the gap stops being the limiter, so clamp to a
    // floor that still keeps CS deasserted between frames.
    frameGapUs = us < 50 ? 50 : us;
}

uint16_t ascentGetFrameGap(void)
{
    return frameGapUs;
}

void ascentSetPacketHoldUs(uint16_t us)
{
    packetHoldUs = MIN(us, ASCENT_PACKET_HOLD_MAX_US);
}

uint16_t ascentGetPacketHoldUs(void)
{
    return packetHoldUs;
}
#define ASCENT_DMA_TIMEOUT_US    100000
#define ASCENT_RING_MASK         (ASCENT_RING_SIZE - 1)

#define MSP_V2_HDR               9
// A header ACK round trip measures ~2 ms (one 1 ms gap plus one DMA
// transaction), so a 100 ms deadline leaves two orders of magnitude of margin
// while bounding how long a silent receiver can stall the header phase.
#define ASCENT_ACK_TIMEOUT_US    100000
#define ASCENT_POLL_BYTES        20
#define ASCENT_HEADER_META       12

static extDevice_t ascentDevInstance;
static extDevice_t *ascentDev;
static bool ascentAvailable;

typedef enum {
    ASCENT_IDLE,
    ASCENT_SENDING,
} ascentState_e;

static struct {
    ascentState_e state;
    uint16_t frameLength;
    uint8_t sequence;
    uint32_t nextFrameUs;
    uint32_t deadlineUs;
    uint32_t startedUs;
    volatile uint32_t completedUs;
    volatile bool completed;
    bool haveCompletion;
    uint16_t command, payloadLength;
    bool headerEnd;
    uint32_t session;
} transaction;

STATIC_DMA_DATA_AUTO uint8_t frameBuf[ASCENT_TRANSACTION_MAX];
STATIC_DMA_DATA_AUTO uint8_t receiveBuf[ASCENT_TRANSACTION_MAX];
// The DMA ISR retains this list after ascentUpdate returns.
static busSegment_t segments[2];
static uint8_t chunkBuf[ASCENT_CHUNK];

static uint8_t ringBuf[ASCENT_RING_SIZE];
static volatile uint16_t ringHead;
static volatile uint16_t ringTail;
static uint16_t committedHead;
static uint8_t packetEnds[ASCENT_RING_SIZE / 8];
static struct {
    uint8_t data[ASCENT_CHUNK];
    uint16_t length, mainCount, lastMainStart, lastMainLength;
    uint32_t startedUs, lastMainUs;
} packet;
static uint8_t encodedFrame[ASCENT_CHUNK], rebaseFrame[ASCENT_CHUNK];
static uint16_t encodedLength, rebaseLength;
static bool writingFrame;
static bool droppingFrame;
static bool forceIFrame, rebasing, rebaseForceIFrame;
// Direct target for the per-byte encoder path. blackboxWrite() emits one byte at
// a time, ~30k calls/s at 1 kHz logging, so the fast path must not repeat the
// full "is the device ready / is a frame open / is it dropped" condition chain
// on every byte. Both pointers are refreshed by ascentBeginFrame() and cleared
// when the frame is abandoned.
static uint8_t *frameWritePtr;
static uint8_t *frameWriteEnd;

typedef enum {
    HEADER_NONE,
    HEADER_BUILDING,
    HEADER_SENDING,
    HEADER_WAIT_ACK,
    HEADER_READY,
} ascentHeaderState_e;

static struct {
    ascentHeaderState_e state;
    uint32_t session, crc, ackDeadline;
    uint16_t length, offset;
    bool requested, recording, sent;
    uint8_t data[ASCENT_HEADER_CAPACITY];
} header;
static uint32_t nextSession;
static ascentStats_t stats;
static uint32_t lastUpdateUs;
static bool haveUpdate;

const ascentStats_t *ascentGetStats(void)
{
    return &stats;
}

void ascentResetStats(void)
{
    const ascentStatus_e status = stats.status;
    const uint8_t blackboxState = stats.blackboxState;
    const uint8_t blackboxMode = stats.blackboxMode;
    memset(&stats, 0, sizeof(stats));
    stats.status = status;
    stats.blackboxState = blackboxState;
    stats.blackboxMode = blackboxMode;
}

void ascentRecordBlackboxState(uint8_t state, uint8_t mode)
{
    stats.blackboxState = state;
    stats.blackboxMode = mode;
}

void ascentRecordLogTime(uint32_t elapsedUs, uint32_t budgetUs)
{
    if (elapsedUs > stats.logMaxUs) stats.logMaxUs = elapsedUs;
    if (elapsedUs > budgetUs) stats.logOverruns++;
}

static busStatus_e transactionComplete(uintptr_t arg)
{
    UNUSED(arg);
    transaction.completedUs = micros();
    transaction.completed = true;
    return BUS_READY;
}

static uint32_t readLE(const uint8_t *p, unsigned size)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < size; i++) value |= (uint32_t)p[i] << (8 * i);
    return value;
}

static void writeLE(uint8_t *p, uint32_t value, unsigned size)
{
    for (unsigned i = 0; i < size; i++) p[i] = value >> (8 * i);
}

static uint32_t headerCRC(uint32_t crc, uint8_t value)
{
    crc ^= value;
    for (unsigned i = 0; i < 8; i++) crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320U : 0);
    return crc;
}

void ascentCancelLog(void)
{
    header.state = HEADER_NONE;
    header.recording = header.requested = false;
    ringHead = ringTail = committedHead = 0;
    writingFrame = droppingFrame = false;
    frameWritePtr = frameWriteEnd = NULL;
    forceIFrame = rebasing = false;
    memset(&packet, 0, sizeof(packet));
    memset(packetEnds, 0, sizeof(packetEnds));
}

void ascentBeginHeader(void)
{
    ascentCancelLog();
    if (!nextSession) nextSession = micros();
    if (!++nextSession) ++nextSession;
    header.session = nextSession;
    header.sent = false;
    header.length = header.offset = 0;
    header.crc = 0xFFFFFFFFU;
    header.state = HEADER_BUILDING;
}

void ascentEndHeader(void)
{
    if (header.state != HEADER_BUILDING) return;
    header.crc ^= 0xFFFFFFFFU;
    header.state = header.length ? HEADER_SENDING : HEADER_NONE;
}

bool ascentTakeHeaderRequest(void)
{
    const bool requested = header.requested && !ARMING_FLAG(ARMED);
    header.requested = false;
    return requested;
}

bool ascentHeaderReady(void)
{
    return ascentAvailable && header.state == HEADER_READY;
}

void ascentSetRecording(bool recording)
{
    header.recording = recording;
}

static bool isPacketEnd(uint16_t pos)
{
    return packetEnds[pos / 8] & (1U << (pos % 8));
}

// Table-driven CRC8 DVB-S2 (poly 0xD5). Every packet is CRC'd twice - once when
// building the frame, once when validating the reply - so the bitwise loop cost
// shows up directly in the TX task's worst-case execution time.
static const uint8_t crc8DvbS2Table[256] = {
    0x00, 0xD5, 0x7F, 0xAA, 0xFE, 0x2B, 0x81, 0x54,
    0x29, 0xFC, 0x56, 0x83, 0xD7, 0x02, 0xA8, 0x7D,
    0x52, 0x87, 0x2D, 0xF8, 0xAC, 0x79, 0xD3, 0x06,
    0x7B, 0xAE, 0x04, 0xD1, 0x85, 0x50, 0xFA, 0x2F,
    0xA4, 0x71, 0xDB, 0x0E, 0x5A, 0x8F, 0x25, 0xF0,
    0x8D, 0x58, 0xF2, 0x27, 0x73, 0xA6, 0x0C, 0xD9,
    0xF6, 0x23, 0x89, 0x5C, 0x08, 0xDD, 0x77, 0xA2,
    0xDF, 0x0A, 0xA0, 0x75, 0x21, 0xF4, 0x5E, 0x8B,
    0x9D, 0x48, 0xE2, 0x37, 0x63, 0xB6, 0x1C, 0xC9,
    0xB4, 0x61, 0xCB, 0x1E, 0x4A, 0x9F, 0x35, 0xE0,
    0xCF, 0x1A, 0xB0, 0x65, 0x31, 0xE4, 0x4E, 0x9B,
    0xE6, 0x33, 0x99, 0x4C, 0x18, 0xCD, 0x67, 0xB2,
    0x39, 0xEC, 0x46, 0x93, 0xC7, 0x12, 0xB8, 0x6D,
    0x10, 0xC5, 0x6F, 0xBA, 0xEE, 0x3B, 0x91, 0x44,
    0x6B, 0xBE, 0x14, 0xC1, 0x95, 0x40, 0xEA, 0x3F,
    0x42, 0x97, 0x3D, 0xE8, 0xBC, 0x69, 0xC3, 0x16,
    0xEF, 0x3A, 0x90, 0x45, 0x11, 0xC4, 0x6E, 0xBB,
    0xC6, 0x13, 0xB9, 0x6C, 0x38, 0xED, 0x47, 0x92,
    0xBD, 0x68, 0xC2, 0x17, 0x43, 0x96, 0x3C, 0xE9,
    0x94, 0x41, 0xEB, 0x3E, 0x6A, 0xBF, 0x15, 0xC0,
    0x4B, 0x9E, 0x34, 0xE1, 0xB5, 0x60, 0xCA, 0x1F,
    0x62, 0xB7, 0x1D, 0xC8, 0x9C, 0x49, 0xE3, 0x36,
    0x19, 0xCC, 0x66, 0xB3, 0xE7, 0x32, 0x98, 0x4D,
    0x30, 0xE5, 0x4F, 0x9A, 0xCE, 0x1B, 0xB1, 0x64,
    0x72, 0xA7, 0x0D, 0xD8, 0x8C, 0x59, 0xF3, 0x26,
    0x5B, 0x8E, 0x24, 0xF1, 0xA5, 0x70, 0xDA, 0x0F,
    0x20, 0xF5, 0x5F, 0x8A, 0xDE, 0x0B, 0xA1, 0x74,
    0x09, 0xDC, 0x76, 0xA3, 0xF7, 0x22, 0x88, 0x5D,
    0xD6, 0x03, 0xA9, 0x7C, 0x28, 0xFD, 0x57, 0x82,
    0xFF, 0x2A, 0x80, 0x55, 0x01, 0xD4, 0x7E, 0xAB,
    0x84, 0x51, 0xFB, 0x2E, 0x7A, 0xAF, 0x05, 0xD0,
    0xAD, 0x78, 0xD2, 0x07, 0x53, 0x86, 0x2C, 0xF9,
};

static uint8_t crc8_dvb_s2(uint8_t crc, const uint8_t *data, int len)
{
    for (int i = 0; i < len; i++) {
        crc = crc8DvbS2Table[crc ^ data[i]];
    }
    return crc;
}

static int buildFrame(uint8_t *out, uint8_t sequence, uint16_t cmd, const uint8_t *payload, uint16_t len)
{
    out[0] = '$';
    out[1] = 'X';
    out[2] = '<';
    out[3] = sequence;
    out[4] = cmd & 0xFF;
    out[5] = cmd >> 8;
    out[6] = len & 0xFF;
    out[7] = len >> 8;
    if (len) {
        memcpy(&out[8], payload, len);
    }
    out[8 + len] = crc8_dvb_s2(0, &out[3], 5 + len);
    return MSP_V2_HDR + len;
}

static void receiveMessage(void)
{
    const uint8_t *p = receiveBuf;
    if (transaction.frameLength < 9 || memcmp(p, "$X<", 3)) return;
    const unsigned len = readLE(p + 6, 2);
    if (len + 9 > transaction.frameLength || crc8_dvb_s2(0, p + 3, len + 5) != p[len + 8]) {
        stats.rxErrors++;
        return;
    }
    const unsigned cmd = readLE(p + 4, 2);
    if (cmd == ASCENT_MSP_HEADER_REQ && len == 4 && readLE(p + 8, 4) == 0) {
        if (ARMING_FLAG(ARMED) || header.recording) return;
        if (header.state == HEADER_NONE) header.requested = true;
        if (header.state == HEADER_READY) {
            header.offset = 0;
            header.state = HEADER_SENDING;
        }
    } else if (cmd == ASCENT_MSP_HEADER_ACK && len == 9
        && readLE(p + 8, 4) == header.session && readLE(p + 12, 4) == header.crc) {
        if (!header.sent || (header.state != HEADER_WAIT_ACK && header.state != HEADER_SENDING)) return;
        if (p[16] == 0) {
            stats.ackSuccess++;
            header.state = HEADER_READY;
        } else if (p[16] == 1 && header.state == HEADER_WAIT_ACK) {
            header.offset = 0;
            header.state = HEADER_SENDING;
            stats.ackFailure++;
            stats.retries++;
        }
    }
}

static void ascentUpdateAt(uint32_t now)
{
    if (!ascentAvailable) {
        return;
    }

    if (transaction.state == ASCENT_SENDING) {
        if (transaction.completed) {
            transaction.state = ASCENT_IDLE;
            transaction.nextFrameUs = transaction.completedUs + frameGapUs;
            transaction.haveCompletion = true;
            const uint32_t elapsed = transaction.completedUs - transaction.startedUs;
            if (elapsed > stats.dmaMaxUs) stats.dmaMaxUs = elapsed;
            if (transaction.command == ASCENT_MSP_DATA) {
                stats.dataPackets++;
                stats.dataBytes += transaction.payloadLength;
            } else if (transaction.command == ASCENT_MSP_HEADER) {
                stats.headerPackets++;
                stats.headerBytes += transaction.payloadLength - ASCENT_HEADER_META;
            } else stats.polls++;
            if (transaction.headerEnd && transaction.session == header.session && header.state == HEADER_SENDING) {
                header.state = HEADER_WAIT_ACK;
                header.sent = true;
                header.ackDeadline = transaction.completedUs + ASCENT_ACK_TIMEOUT_US;
            }
            receiveMessage();
        } else if (cmp32(now, transaction.deadlineUs) >= 0) {
            // Leave the DMA buffers untouched; a late interrupt may still use them.
            ascentAvailable = false;
            stats.status = ASCENT_STATUS_DMA_TIMEOUT;
            stats.dmaTimeouts++;
            return;
        } else {
            return;
        }
    }

    if (header.state == HEADER_WAIT_ACK && cmp32(now, header.ackDeadline) >= 0) {
        header.offset = 0;
        header.state = HEADER_SENDING;
        stats.retries++;
    }

    if (header.state == HEADER_READY && header.recording && packet.length
        && cmp32(now, packet.startedUs + packetHoldUs) >= 0) {
        ascentFlushPacket();
    }

    if (cmp32(now, transaction.nextFrameUs) < 0 || spiIsBusy(ascentDev)) {
        if (header.state == HEADER_READY && header.recording && committedHead != ringTail) {
            stats.idleBlocked++;
        }
        return;
    }

    if (!spiUseDMA(ascentDev)) {
        ascentAvailable = false;
        stats.status = ASCENT_STATUS_DMA_UNAVAILABLE;
        return;
    }

    if (header.state == HEADER_READY && header.recording && committedHead == ringTail) {
        if (packet.length) return;
        stats.idleStarved++;
    }

    int length = ASCENT_POLL_BYTES;
    memset(frameBuf, 0xFF, ASCENT_POLL_BYTES);
    transaction.headerEnd = false;
    transaction.command = 0;
    transaction.payloadLength = 0;
    transaction.session = header.session;
    if (header.state == HEADER_SENDING) {
        const uint16_t take = MIN(header.length - header.offset, ASCENT_CHUNK - ASCENT_HEADER_META);
        writeLE(chunkBuf, header.session, 4);
        writeLE(chunkBuf + 4, header.length, 2);
        writeLE(chunkBuf + 6, header.offset, 2);
        writeLE(chunkBuf + 8, header.crc, 4);
        memcpy(chunkBuf + ASCENT_HEADER_META, header.data + header.offset, take);
        length = buildFrame(frameBuf, ++transaction.sequence, ASCENT_MSP_HEADER, chunkBuf, take + ASCENT_HEADER_META);
        header.offset += take;
        transaction.headerEnd = !take;
        transaction.command = ASCENT_MSP_HEADER;
        transaction.payloadLength = take + ASCENT_HEADER_META;
    } else if (header.state == HEADER_READY && header.recording && committedHead != ringTail) {
        const uint16_t used = (committedHead - ringTail) & ASCENT_RING_MASK;
        uint16_t take = 1;
        while (take < used && take < ASCENT_CHUNK && !isPacketEnd((ringTail + take - 1) & ASCENT_RING_MASK)) {
            take++;
        }
        if (take > ASCENT_CHUNK || !isPacketEnd((ringTail + take - 1) & ASCENT_RING_MASK)) {
            stats.queueErrors++;
            ascentAvailable = false;
            stats.status = ASCENT_STATUS_QUEUE_ERROR;
            return;
        }
        const uint16_t contiguous = MIN(take, (uint16_t)(ASCENT_RING_SIZE - ringTail));
        // Assemble straight into the DMA buffer: copying through chunkBuf first
        // doubles the memory traffic on the per-packet path, which matters at
        // 8 kHz where the whole scheduling slot is only 125 us.
        uint8_t *out = frameBuf;
        out[0] = '$';
        out[1] = 'X';
        out[2] = '<';
        out[3] = ++transaction.sequence;
        out[4] = ASCENT_MSP_DATA & 0xFF;
        out[5] = ASCENT_MSP_DATA >> 8;
        out[6] = take & 0xFF;
        out[7] = take >> 8;
        memcpy(&out[8], &ringBuf[ringTail], contiguous);
        memcpy(&out[8 + contiguous], ringBuf, take - contiguous);
        out[8 + take] = crc8_dvb_s2(0, &out[3], 5 + take);

        length = MSP_V2_HDR + take;
        ringTail = (ringTail + take) & ASCENT_RING_MASK;
        transaction.command = ASCENT_MSP_DATA;
        transaction.payloadLength = take;
    }
    transaction.frameLength = (length + 3) & ~3;
    memset(frameBuf + length, 0xFF, transaction.frameLength - length);
    // Only the bytes this transfer drives are read back; the rest is untouched.
    memset(receiveBuf, 0xFF, transaction.frameLength);

    segments[0] = (busSegment_t) {
        .u.buffers = { frameBuf, receiveBuf }, .len = transaction.frameLength, .negateCS = true,
        .callback = transactionComplete,
    };
    segments[1] = (busSegment_t) { .len = 0, .negateCS = false };
    transaction.state = ASCENT_SENDING;
    transaction.startedUs = micros();
    transaction.deadlineUs = transaction.startedUs + ASCENT_DMA_TIMEOUT_US;
    if (transaction.haveCompletion) {
        const uint32_t gap = transaction.startedUs - transaction.completedUs;
        if (!stats.gapMinUs || gap < stats.gapMinUs) stats.gapMinUs = gap;
        if (gap > stats.gapMaxUs) stats.gapMaxUs = gap;
    }
    transaction.completed = false;
    spiSequence(ascentDev, segments);
}

void ascentUpdate(void)
{
    const uint32_t start = micros();
    if (haveUpdate && start - lastUpdateUs > stats.updateGapMaxUs) stats.updateGapMaxUs = start - lastUpdateUs;
    lastUpdateUs = start;
    haveUpdate = true;
    ascentUpdateAt(start);
    const uint32_t elapsed = micros() - start;
    if (elapsed > stats.updateMaxUs) stats.updateMaxUs = elapsed;
}

bool ascentNeedsIFrame(void)
{
    return !packet.length || forceIFrame;
}

void ascentForceIFrame(void)
{
    forceIFrame = true;
}

static void publishPacket(unsigned length, unsigned mainCount)
{
    if (length > (unsigned)ascentWriteFree()) {
        stats.droppedPackets++;
        stats.droppedMainFrames += mainCount;
        // A long run of consecutive drops means the producer outruns the bus;
        // isolated ones are momentary bursts that a larger ring could absorb.
        stats.dropRuns++;
        if (stats.dropRuns > stats.dropRunMax) stats.dropRunMax = stats.dropRuns;
        return;
    }
    stats.dropRuns = 0;
    for (unsigned i = 0; i < length; i++) {
        packetEnds[ringHead / 8] &= ~(1U << (ringHead % 8));
        ringBuf[ringHead] = packet.data[i];
        ringHead = (ringHead + 1) & ASCENT_RING_MASK;
    }
    const uint16_t end = (ringHead - 1) & ASCENT_RING_MASK;
    packetEnds[end / 8] |= 1U << (end % 8);
    committedHead = ringHead;
    stats.queuedPackets++;
    stats.queuedBytes += length;
    const unsigned used = (ringHead - ringTail) & ASCENT_RING_MASK;
    if (used > stats.ringHighWater) stats.ringHighWater = used;
}

void ascentFlushPacket(void)
{
    if (packet.length) publishPacket(packet.length, packet.mainCount);
    packet.length = 0;
    packet.mainCount = 0;
    packet.startedUs = 0;
    packet.lastMainUs = 0;
}

bool ascentBeginRebase(void)
{
    if (droppingFrame || !encodedLength || !packet.lastMainStart || !packet.length
        || encodedFrame[0] == 'I' || encodedFrame[0] == 'P') {
        stats.droppedAuxFrames++;
        forceIFrame = true;
        return false;
    }
    rebaseForceIFrame = forceIFrame;
    rebasing = true;
    return true;
}

void ascentBeginFrame(void)
{
    if (rebasing) rebaseLength = 0;
    else encodedLength = 0;
    writingFrame = true;
    droppingFrame = !ascentHeaderReady() || !header.recording;
    if (droppingFrame) {
        frameWritePtr = frameWriteEnd = NULL;
    } else {
        uint16_t *length = rebasing ? &rebaseLength : &encodedLength;
        uint8_t *base = rebasing ? rebaseFrame : encodedFrame;
        frameWritePtr = base + *length;
        frameWriteEnd = base + ASCENT_CHUNK;
    }
}

bool ascentEndFrame(void)
{
    writingFrame = false;
    // The cached append target is only valid for the frame it was opened for.
    frameWritePtr = frameWriteEnd = NULL;
    if (rebasing) {
        rebasing = false;
        const unsigned tailStart = packet.lastMainStart + packet.lastMainLength;
        const unsigned tailLength = packet.length - tailStart;
        const uint32_t lastMainUs = packet.lastMainUs;
        if (droppingFrame || rebaseLength + tailLength + encodedLength > ASCENT_CHUNK) {
            stats.droppedAuxFrames++;
            forceIFrame = true;
            return false;
        }
        // Move the unsent last sample and its auxiliary frames to a new I-led packet.
        publishPacket(packet.lastMainStart, packet.mainCount - 1);
        memmove(packet.data + rebaseLength, packet.data + tailStart, tailLength);
        memcpy(packet.data, rebaseFrame, rebaseLength);
        memcpy(packet.data + rebaseLength + tailLength, encodedFrame, encodedLength);
        packet.length = rebaseLength + tailLength + encodedLength;
        packet.lastMainStart = 0;
        packet.lastMainLength = rebaseLength;
        packet.mainCount = 1;
        packet.startedUs = lastMainUs;
        packet.lastMainUs = lastMainUs;
        forceIFrame = rebaseForceIFrame;
        return true;
    }
    if (droppingFrame || !encodedLength) {
        if (encodedLength && encodedFrame[0] == 'I') stats.droppedMainFrames++;
        forceIFrame = true;
        return false;
    }
    const bool main = encodedFrame[0] == 'I' || encodedFrame[0] == 'P';
    if (encodedFrame[0] == 'I') {
        if (ascentNeedsIFrame() || packet.length + encodedLength > ASCENT_CHUNK) ascentFlushPacket();
        forceIFrame = false;
    } else if (encodedFrame[0] == 'P' && (ascentNeedsIFrame() || packet.length + encodedLength > ASCENT_CHUNK)) {
        ascentFlushPacket();
        return false;
    }
    if ((!main && !packet.length) || packet.length + encodedLength > ASCENT_CHUNK) {
        return false;
    }
    if (main) {
        const uint32_t frameUs = micros();
        if (!packet.length) packet.startedUs = frameUs;
        packet.lastMainStart = packet.length;
        packet.lastMainLength = encodedLength;
        packet.lastMainUs = frameUs;
        packet.mainCount++;
    }
    memcpy(packet.data + packet.length, encodedFrame, encodedLength);
    packet.length += encodedLength;
    if (packet.length == ASCENT_CHUNK) ascentFlushPacket();
    return true;
}

// Single-byte entry point for the encoder, which emits one byte at a time.
// This is the hottest path in the driver (~30k calls/s at 1 kHz logging), so it
// duplicates the common cases of ascentWrite() to avoid the call overhead and
// the generic length bookkeeping. Anything unusual falls back to ascentWrite().
void ascentWriteByte(uint8_t value)
{
    if (!ascentAvailable || droppingFrame) {
        return;
    }
    if (header.state == HEADER_BUILDING) {
        if (header.length >= ASCENT_HEADER_CAPACITY) {
            ascentAvailable = false;
            stats.status = ASCENT_STATUS_HEADER_OVERFLOW;
            return;
        }
        header.data[header.length++] = value;
        header.crc = headerCRC(header.crc, value);
        return;
    }
    if (!writingFrame) return;
    if (frameWritePtr && frameWritePtr < frameWriteEnd) {
        *frameWritePtr++ = value;
        if (rebasing) rebaseLength++;
        else encodedLength++;
        return;
    }
    ascentWrite(&value, 1);
}

void ascentWrite(const uint8_t *data, int len)
{
    if (!ascentAvailable || droppingFrame) {
        return;
    }
    if (header.state == HEADER_BUILDING) {
        if (len < 0 || len > ASCENT_HEADER_CAPACITY - header.length) {
            ascentAvailable = false;
            stats.status = ASCENT_STATUS_HEADER_OVERFLOW;
            return;
        }
        for (int i = 0; i < len; i++) {
            header.data[header.length++] = data[i];
            header.crc = headerCRC(header.crc, data[i]);
        }
        return;
    }
    if (!writingFrame) return;
    // Encoding phase: the frame target is already validated and bounded, so
    // append straight through the cached pointers.
    if (frameWritePtr && len >= 0 && len <= frameWriteEnd - frameWritePtr) {
        memcpy(frameWritePtr, data, len);
        frameWritePtr += len;
        if (rebasing) rebaseLength += len;
        else encodedLength += len;
        return;
    }
    // No cached target (frame not open for direct appends) or the write does
    // not fit: fall back to the checked path so the frame is handled as
    // oversized rather than silently truncated.
    if (!ascentHeaderReady() || !header.recording) return;
    uint16_t *length = rebasing ? &rebaseLength : &encodedLength;
    if (len < 0 || len > ASCENT_CHUNK - *length) {
        droppingFrame = true;
        frameWritePtr = frameWriteEnd = NULL;
        stats.oversizedFrames++;
        return;
    }
    memcpy((rebasing ? rebaseFrame : encodedFrame) + *length, data, len);
    *length += len;
}

int ascentWriteFree(void)
{
    if (ascentAvailable && header.state == HEADER_BUILDING) return ASCENT_HEADER_CAPACITY - header.length;
    return ascentAvailable ? (ringTail - ringHead - 1) & ASCENT_RING_MASK : 0;
}

bool ascentFlushed(void)
{
    return !ascentAvailable || header.state == HEADER_BUILDING
        || (!writingFrame && !packet.length && ringHead == ringTail && (transaction.state == ASCENT_IDLE || frameBuf[0] == 0xFF));
}

bool ascentIsAvailable(void)
{
    return ascentAvailable;
}

void ascentInit(void)
{
    memset(&stats, 0, sizeof(stats));
    haveUpdate = false;
    transaction.completed = transaction.haveCompletion = false;
    ascentDev = &ascentDevInstance;
    ascentDev->busType_u.spi.csnPin = IOGetByTag(IO_TAG(ASCENT_SPI_CS_PIN));

    stats.status = ASCENT_STATUS_INITIALIZING;
    if (!IOIsFreeOrPreinit(ascentDev->busType_u.spi.csnPin)) {
        stats.status = ASCENT_STATUS_CS_UNAVAILABLE;
        return;
    }

    const uint32_t spiDevice = SPI_DEV_TO_CFG(spiDeviceByInstance((const spiResource_t *)ASCENT_SPI_INSTANCE));
    if (!spiSetBusInstance(ascentDev, spiDevice)) {
        stats.status = ASCENT_STATUS_SPI_UNAVAILABLE;
        return;
    }
    stats.status = ASCENT_STATUS_CONFIGURING;

    IOInit(ascentDev->busType_u.spi.csnPin, OWNER_ASCENT, 0);
    IOConfigGPIO(ascentDev->busType_u.spi.csnPin, SPI_IO_CS_CFG);
    IOHi(ascentDev->busType_u.spi.csnPin);

    spiSetClkDivisor(ascentDev, spiCalculateDivider(ASCENT_SPI_SPEED_HZ));
    spiSetClkPhasePolarity(ascentDev, true);

    transaction.state = ASCENT_IDLE;
    transaction.nextFrameUs = micros();
    ascentCancelLog();
    ascentAvailable = true;
    stats.status = ASCENT_STATUS_READY;
}
#endif
