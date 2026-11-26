#include <assert.h>
#include <stdio.h>
#include "../../main/drivers/ascent.c"

static uint32_t clockUs;
static busSegment_t *pending;
static FILE *capture;
static char statsPath[512];

uint32_t micros(void) { return clockUs; }
bool spiIsBusy(const extDevice_t *dev) { UNUSED(dev); return pending != NULL; }
bool spiUseDMA(const extDevice_t *dev) { UNUSED(dev); return true; }
void spiSequence(const extDevice_t *dev, busSegment_t *s) { UNUSED(dev); assert(!pending); pending = s; }

void ascentFixtureReset(void)
{
    clockUs = 0;
    pending = NULL;
    memset(&transaction, 0, sizeof(transaction));
    ascentInit();
}

void ascentFixtureStart(const char *headerPath, const char *packetPath)
{
    FILE *f = fopen(headerPath, "wb");
    assert(f && header.length);
    assert(fwrite(header.data, 1, header.length, f) == header.length);
    fclose(f);
    capture = fopen(packetPath, "wb");
    assert(capture);
    snprintf(statsPath, sizeof(statsPath), "%s.stats", packetPath);
    header.state = HEADER_READY;
    ascentSetRecording(true);
}

void ascentFixtureTick(unsigned us)
{
    clockUs = us;
    if (pending) {
        const uint8_t *p = pending[0].u.buffers.txData;
        const unsigned length = readLE(p + 6, 2);
        if (p[0] == '$' && readLE(p + 4, 2) == ASCENT_MSP_DATA) {
            assert(length <= ASCENT_CHUNK && p[8] == 'I');
            assert(crc8_dvb_s2(0, p + 3, length + 5) == p[length + 8]);
            assert(pending[0].len <= 256 && pending[0].len % 4 == 0);
            fputc(length & 255, capture);
            fputc(length >> 8, capture);
            assert(fwrite(p + 8, 1, length, capture) == length);
        }
        pending[0].callback(0);
        pending = NULL;
    }
    ascentUpdate();
}

void ascentFixtureClose(void)
{
    ascentFlushPacket();
    for (unsigned n = 0; n < 1000 && !ascentFlushed(); n++) ascentFixtureTick(clockUs + 1000);
    assert(ascentFlushed());
    fclose(capture);
    capture = NULL;
    FILE *statsFile = fopen(statsPath, "w");
    assert(statsFile);
    const ascentStats_t *s = ascentGetStats();
    fprintf(statsFile, "%u %u\n", s->droppedMainFrames + s->droppedAuxFrames, s->oversizedFrames);
    fclose(statsFile);
}
