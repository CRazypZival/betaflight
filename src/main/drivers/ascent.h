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

#pragma once

#ifdef USE_ASCENT

#include <stdbool.h>
#include <stdint.h>

#define ASCENT_TRANSACTION_MAX 256
#define ASCENT_CHUNK (ASCENT_TRANSACTION_MAX - 9)
#define ASCENT_PACKET_HOLD_MIN_US 4000
#define ASCENT_PACKET_HOLD_MAX_US 16000
#define ASCENT_RING_SIZE 4096
#define ASCENT_HEADER_CAPACITY 16384
#define ASCENT_MSP_DATA 0x5A10
#define ASCENT_MSP_HEADER 0x5A11
#define ASCENT_MSP_HEADER_REQ 0x5A12
#define ASCENT_MSP_HEADER_ACK 0x5A13

typedef enum {
    ASCENT_STATUS_UNINITIALIZED = 0,
    ASCENT_STATUS_INITIALIZING = 1,
    ASCENT_STATUS_CS_UNAVAILABLE = 2,
    ASCENT_STATUS_SPI_UNAVAILABLE = 3,
    ASCENT_STATUS_CONFIGURING = 4,
    ASCENT_STATUS_READY = 7,
    ASCENT_STATUS_DMA_TIMEOUT = 8,
    ASCENT_STATUS_DMA_UNAVAILABLE = 9,
    ASCENT_STATUS_HEADER_OVERFLOW = 10,
    ASCENT_STATUS_QUEUE_ERROR = 11,
} ascentStatus_e;

typedef struct ascentStats_s {
    uint32_t dataPackets, dataBytes, headerPackets, headerBytes, polls;
    uint32_t queuedPackets, queuedBytes, droppedPackets, droppedMainFrames, droppedAuxFrames, oversizedFrames;
    uint32_t retries, ackSuccess, ackFailure, rxErrors, dmaTimeouts, queueErrors;
    uint32_t ringHighWater, dmaMaxUs, gapMinUs, gapMaxUs, updateMaxUs, updateGapMaxUs;
    uint32_t logMaxUs, logOverruns;
    // Why a scheduling slot produced no DATA: starved = ring empty or packet sealed,
    // blocked = SPI busy / gap not elapsed. Separates producer stalls from bus contention.
    uint32_t idleStarved, idleBlocked, dropRunMax, dropRuns;
    ascentStatus_e status;
    uint8_t blackboxState, blackboxMode;
} ascentStats_t;

const ascentStats_t *ascentGetStats(void);
void ascentResetStats(void);
void ascentSetFrameGap(uint16_t us);
uint16_t ascentGetFrameGap(void);
void ascentSetPacketHoldUs(uint16_t us);
uint16_t ascentGetPacketHoldUs(void);
void ascentRecordLogTime(uint32_t elapsedUs, uint32_t budgetUs);
void ascentRecordBlackboxState(uint8_t state, uint8_t mode);

void ascentInit(void);
void ascentUpdate(void);
void ascentBeginHeader(void);
void ascentEndHeader(void);
void ascentCancelLog(void);
bool ascentTakeHeaderRequest(void);
bool ascentHeaderReady(void);
void ascentSetRecording(bool recording);
bool ascentNeedsIFrame(void);
void ascentForceIFrame(void);
void ascentFlushPacket(void);
bool ascentBeginRebase(void);
void ascentBeginFrame(void);
bool ascentEndFrame(void);
// Framed writes are committed or dropped as a whole.
void ascentWrite(const uint8_t *data, int len);
int ascentWriteFree(void);
bool ascentFlushed(void);
bool ascentIsAvailable(void);

void ascentWriteByte(uint8_t value);
#endif
