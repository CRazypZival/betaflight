#include <cstdlib>
#include <string>
#include "blackbox_unittest.cc"

extern "C" {
#include "drivers/ascent.h"
}

extern "C" {
void blackboxAscentFixtureInit(unsigned, unsigned, bool);
void blackboxAscentFixtureLoop(unsigned, bool, bool);
void blackboxAscentFixtureFinish(void);
void ascentFixtureReset(void);
void ascentFixtureStart(const char *, const char *);
void ascentFixtureTick(unsigned);
void ascentFixtureClose(void);
}

TEST_F(BlackboxAscentTest, PacketHoldTracksNextPFrame)
{
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_ASCENT;
    blackboxConfigMutable()->sample_rate = 2;

    targetPidLooptime = 500;
    blackboxInit();
    EXPECT_EQ(4000, ascentGetPacketHoldUs());

    targetPidLooptime = 1000;
    blackboxInit();
    EXPECT_EQ(4000, ascentGetPacketHoldUs());

    targetPidLooptime = 2000;
    blackboxInit();
    EXPECT_EQ(8000, ascentGetPacketHoldUs());

    targetPidLooptime = 4000;
    blackboxInit();
    EXPECT_EQ(16000, ascentGetPacketHoldUs());

    blackboxConfigMutable()->sample_rate = 3;
    blackboxInit();
    EXPECT_EQ(4000, ascentGetPacketHoldUs());
}

TEST(BlackboxAscentIntegration, ExportActualEncoderPackets)
{
    const char *directory = std::getenv("ASCENT_TEST_OUTPUT");
    if (!directory) GTEST_SKIP() << "Set ASCENT_TEST_OUTPUT to export decoder fixtures";
    for (unsigned looptime : {125U, 250U, 312U, 500U, 625U, 1000U, 2000U, 4000U}) {
        for (unsigned rate : {0U, 1U, 2U, 3U, 4U}) {
            for (unsigned mode = 0; mode < 3; mode++) {
                const std::string name = std::string(directory) + "/" + std::to_string(looptime)
                    + "-" + std::to_string(rate) + "-" + std::to_string(mode);
                ascentFixtureReset();
                blackboxAscentFixtureInit(looptime, rate, mode == 1);
                ascentFixtureStart((name + ".header").c_str(), (name + ".packets").c_str());
                unsigned nextUpdate = 1000;
                const unsigned duration = 400000;
                for (unsigned time = 0, loop = 0; time < duration; time += looptime, loop++) {
                    blackboxAscentFixtureLoop(1000000 + time, loop % 31 == 1, mode == 2);
                    if (time >= nextUpdate) {
                        ascentFixtureTick(time);
                        nextUpdate = time + 1000;
                    }
                }
                blackboxAscentFixtureFinish();
                ascentFixtureClose();
            }
        }
    }
}
