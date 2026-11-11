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

#include "build/debug.h"
#include "common/maths.h"
#include "drivers/ascent.h"
#include "drivers/bus_spi.h"
#include "drivers/io.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "pg/bus_spi.h"

extern int16_t debug[];

#define ASCENT_SPI_SPEED_HZ      8000000
#define ASCENT_FRAME_GAP_US      3000
#define ASCENT_DMA_TIMEOUT_US    100000
#define ASCENT_RING_MASK         (ASCENT_RING_SIZE - 1)

#define MSP_V2_HDR               9
#define ASCENT_ACK_TIMEOUT_US    200000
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
} packet;
static uint8_t encodedFrame[ASCENT_CHUNK], rebaseFrame[ASCENT_CHUNK];
static uint16_t encodedLength, rebaseLength;
static bool writingFrame;
static bool droppingFrame;
static bool forceIFrame, rebasing, rebaseForceIFrame, packetDue;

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
    forceIFrame = rebasing = packetDue = false;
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

static uint8_t crc8_dvb_s2(uint8_t crc, const uint8_t *data, int len)
{
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
        }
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
    if (len + 9 > transaction.frameLength || crc8_dvb_s2(0, p + 3, len + 5) != p[len + 8]) return;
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
            header.state = HEADER_READY;
        } else if (p[16] == 1 && header.state == HEADER_WAIT_ACK) {
            header.offset = 0;
            header.state = HEADER_SENDING;
            debug[7]++;
        }
    }
}

void ascentUpdate(void)
{
    if (!ascentAvailable) {
        return;
    }

    const uint32_t now = micros();

    if (transaction.state == ASCENT_SENDING) {
        if (!spiIsBusy(ascentDev)) {
            transaction.state = ASCENT_IDLE;
            transaction.nextFrameUs = now + ASCENT_FRAME_GAP_US;
            if (transaction.headerEnd && transaction.session == header.session && header.state == HEADER_SENDING) {
                header.state = HEADER_WAIT_ACK;
                header.sent = true;
                header.ackDeadline = now + ASCENT_ACK_TIMEOUT_US;
            }
            receiveMessage();
        } else if (cmp32(now, transaction.deadlineUs) >= 0) {
            // Leave the DMA buffers untouched; a late interrupt may still use them.
            ascentAvailable = false;
            debug[0] = 8;
        }
        return;
    }

    if (header.state == HEADER_WAIT_ACK && cmp32(now, header.ackDeadline) >= 0) {
        header.offset = 0;
        header.state = HEADER_SENDING;
        debug[7]++;
    }

    if (cmp32(now, transaction.nextFrameUs) < 0 || spiIsBusy(ascentDev)) {
        return;
    }

    if (!spiUseDMA(ascentDev)) {
        ascentAvailable = false;
        debug[0] = 9;
        return;
    }

    if (header.state == HEADER_READY && header.recording && committedHead == ringTail) {
        packetDue = true;
        // The encoder seals the editable tail at the next sample boundary.
        if (packet.length) return;
    }

    int length = ASCENT_POLL_BYTES;
    memset(frameBuf, 0xFF, sizeof(frameBuf));
    transaction.headerEnd = false;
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
        debug[2]++;
    } else if (header.state == HEADER_READY && header.recording && committedHead != ringTail) {
        const uint16_t used = (committedHead - ringTail) & ASCENT_RING_MASK;
        uint16_t take = 1;
        while (take < used && !isPacketEnd((ringTail + take - 1) & ASCENT_RING_MASK)) {
            take++;
        }
        if (take > ASCENT_CHUNK || !isPacketEnd((ringTail + take - 1) & ASCENT_RING_MASK)) {
            return;
        }
        uint16_t contiguous = MIN(take, (uint16_t)(ASCENT_RING_SIZE - ringTail));
        memcpy(chunkBuf, &ringBuf[ringTail], contiguous);
        memcpy(chunkBuf + contiguous, ringBuf, take - contiguous);

        length = buildFrame(frameBuf, ++transaction.sequence, ASCENT_MSP_DATA, chunkBuf, take);
        ringTail = (ringTail + take) & ASCENT_RING_MASK;
        debug[2]++;
    }
    transaction.frameLength = (length + 3) & ~3;
    memset(frameBuf + length, 0xFF, transaction.frameLength - length);
    memset(receiveBuf, 0xFF, sizeof(receiveBuf));

    segments[0] = (busSegment_t) {
        .u.buffers = { frameBuf, receiveBuf }, .len = transaction.frameLength, .negateCS = true,
    };
    segments[1] = (busSegment_t) { .len = 0, .negateCS = false };
    transaction.state = ASCENT_SENDING;
    transaction.deadlineUs = now + ASCENT_DMA_TIMEOUT_US;
    spiSequence(ascentDev, segments);
}

bool ascentNeedsIFrame(void)
{
    return !packet.length || forceIFrame || packetDue;
}

void ascentForceIFrame(void)
{
    forceIFrame = true;
}

static void publishPacket(unsigned length, unsigned mainCount)
{
    if (length > (unsigned)ascentWriteFree()) {
        debug[3] += mainCount;
        return;
    }
    for (unsigned i = 0; i < length; i++) {
        packetEnds[ringHead / 8] &= ~(1U << (ringHead % 8));
        ringBuf[ringHead] = packet.data[i];
        ringHead = (ringHead + 1) & ASCENT_RING_MASK;
    }
    const uint16_t end = (ringHead - 1) & ASCENT_RING_MASK;
    packetEnds[end / 8] |= 1U << (end % 8);
    committedHead = ringHead;
    debug[1] = ringHead;
}

void ascentFlushPacket(void)
{
    if (packet.length) publishPacket(packet.length, packet.mainCount);
    packet.length = packet.mainCount = 0;
    packetDue = false;
}

bool ascentBeginRebase(void)
{
    if (droppingFrame || !encodedLength || !packet.lastMainStart || !packet.length
        || encodedFrame[0] == 'I' || encodedFrame[0] == 'P') {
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
}

bool ascentEndFrame(void)
{
    writingFrame = false;
    if (rebasing) {
        rebasing = false;
        const unsigned tailStart = packet.lastMainStart + packet.lastMainLength;
        const unsigned tailLength = packet.length - tailStart;
        if (droppingFrame || rebaseLength + tailLength + encodedLength > ASCENT_CHUNK) {
            debug[3]++;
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
        forceIFrame = rebaseForceIFrame;
        return true;
    }
    if (droppingFrame || !encodedLength) {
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
        if (!packet.lastMainStart || !packet.length) debug[3]++;
        return false;
    }
    if (main) {
        packet.lastMainStart = packet.length;
        packet.lastMainLength = encodedLength;
        packet.mainCount++;
    }
    memcpy(packet.data + packet.length, encodedFrame, encodedLength);
    packet.length += encodedLength;
    return true;
}

void ascentWrite(const uint8_t *data, int len)
{
    if (!ascentAvailable || droppingFrame) {
        return;
    }
    if (header.state == HEADER_BUILDING) {
        if (len < 0 || len > ASCENT_HEADER_CAPACITY - header.length) {
            ascentAvailable = false;
            debug[0] = 10;
            return;
        }
        for (int i = 0; i < len; i++) {
            header.data[header.length++] = data[i];
            header.crc = headerCRC(header.crc, data[i]);
        }
        return;
    }
    if (!ascentHeaderReady() || !header.recording) return;
    if (!writingFrame) return;
    uint16_t *length = rebasing ? &rebaseLength : &encodedLength;
    if (len < 0 || len > ASCENT_CHUNK - *length) {
        droppingFrame = true;
        debug[6]++;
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
    ascentDev = &ascentDevInstance;
    ascentDev->busType_u.spi.csnPin = IOGetByTag(IO_TAG(ASCENT_SPI_CS_PIN));

    debug[0] = 1;
    if (!IOIsFreeOrPreinit(ascentDev->busType_u.spi.csnPin)) {
        debug[0] = 2;
        return;
    }

    const uint32_t spiDevice = SPI_DEV_TO_CFG(spiDeviceByInstance((const spiResource_t *)ASCENT_SPI_INSTANCE));
    if (!spiSetBusInstance(ascentDev, spiDevice)) {
        debug[0] = 3;
        return;
    }
    debug[0] = 4;

    IOInit(ascentDev->busType_u.spi.csnPin, OWNER_ASCENT, 0);
    IOConfigGPIO(ascentDev->busType_u.spi.csnPin, SPI_IO_CS_CFG);
    IOHi(ascentDev->busType_u.spi.csnPin);

    spiSetClkDivisor(ascentDev, spiCalculateDivider(ASCENT_SPI_SPEED_HZ));
    spiSetClkPhasePolarity(ascentDev, true);

    transaction.state = ASCENT_IDLE;
    transaction.nextFrameUs = micros();
    ascentCancelLog();
    ascentAvailable = true;
    debug[0] = 7;
}
#endif
