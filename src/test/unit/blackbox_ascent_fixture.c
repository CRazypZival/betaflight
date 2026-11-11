#include "../../main/blackbox/blackbox.c"

static void fixtureFieldHeader(char main, char delta, const void *first, const void *second,
    unsigned count, const uint8_t *condition, const uint8_t *nextCondition)
{
    xmitState.headerIndex = 0;
    xmitState.u.fieldIndex = -1;
    do {
        blackboxHeaderBudget = 256;
    } while (sendFieldDefinition(main, delta, first, second, count, condition, nextCondition));
}

void blackboxAscentFixtureInit(unsigned looptime, unsigned rate, bool minimal)
{
    static pidProfile_t profile;
    currentPidProfile = &profile;
    for (unsigned i = 0; i < 3; i++) profile.pid[i].D = 1;
    targetPidLooptime = looptime;
    blackboxConfigMutable()->device = BLACKBOX_DEVICE_ASCENT;
    blackboxConfigMutable()->sample_rate = rate;
    blackboxConfigMutable()->fields_disabled_mask = minimal ? ~((1U << FIELD_SELECT(GYRO)) | (1U << FIELD_SELECT(GPS))) : 0;
    debugMode = DEBUG_BARO;
    blackboxInit();
    blackboxBuildConditionCache();
    if (!minimal) {
        blackboxConditionCache |= (1ULL << CONDITION(VBAT)) | (1ULL << CONDITION(AMPERAGE_ADC))
            | (1ULL << CONDITION(MAG)) | (1ULL << CONDITION(BARO)) | (1ULL << CONDITION(RSSI));
    }
    memset(blackboxHistoryRing, 0, sizeof(blackboxHistoryRing));
    memset(&slowHistory, 0, sizeof(slowHistory));
    memset(&gpsHistory, 0, sizeof(gpsHistory));
    for (unsigned i = 0; i < 3; i++) blackboxHistory[i] = &blackboxHistoryRing[i];
    vbatReference = 1600;
    ascentBeginHeader();
    blackboxWriteString("H Product:Blackbox flight data recorder by Nicholas Sherlock\nH Data version:2\nH Firmware type:Betaflight\nH Firmware revision:Betaflight 4.5.0\n");
    fixtureFieldHeader('I', 'P', blackboxMainFields, blackboxMainFields + 1, ARRAYLEN(blackboxMainFields),
        &blackboxMainFields[0].condition, &blackboxMainFields[1].condition);
    fixtureFieldHeader('S', 0, blackboxSlowFields, blackboxSlowFields + 1, ARRAYLEN(blackboxSlowFields), NULL, NULL);
    fixtureFieldHeader('H', 0, blackboxGpsHFields, blackboxGpsHFields + 1, ARRAYLEN(blackboxGpsHFields), NULL, NULL);
    fixtureFieldHeader('G', 0, blackboxGpsGFields, blackboxGpsGFields + 1, ARRAYLEN(blackboxGpsGFields),
        &blackboxGpsGFields[0].condition, &blackboxGpsGFields[1].condition);
    blackboxPrintf("H I interval:%d\nH P interval:%d\nH looptime:%d\nH pid_process_denom:1\nH vbatref:1600\nH motorOutput:0,2000\n", blackboxIInterval, blackboxPInterval, looptime);
    ascentEndHeader();
    blackboxState = BLACKBOX_STATE_RUNNING;
    ascentLogStarted = true;
}

void blackboxAscentFixtureLoop(unsigned time, bool auxiliary, bool noisy)
{
    blackboxMainState_t *s = blackboxHistory[0];
    const int t = blackboxIteration;
    stateFlags = (t / 17) & 1;
    s->time = time;
    for (int i = 0; i < 3; i++) {
        s->axisPID_P[i] = (t * (i + 1)) % 2000 - 1000;
        s->axisPID_I[i] = t / (i + 1) - 100;
        s->axisPID_D[i] = (t * 13) % 800 - 400;
        s->axisPID_F[i] = t % 500 - 250;
        s->gyroADC[i] = noisy ? (int16_t)(t * 7919 + i * 1597) : (t * 7 + i) % 1000 - 500;
        s->gyroUnfilt[i] = (t * 11) % 2000 - 1000;
        s->magADC[i] = t % 300 + i;
    }
    for (unsigned i = 0; i < 4; i++) {
        s->rcCommand[i] = i == 3 ? 1000 + t % 800 : t % 800 - 400;
        s->setpoint[i] = t % 500 - 250;
        s->motor[i] = 1000 + (t * (i + 1)) % 700;
    }
    for (unsigned i = 0; i < DEBUG16_VALUE_COUNT; i++) s->debug[i] = t % 900 - 450 + i;
    s->vbatLatest = 1600 - t / 100;
    s->amperageLatest = t % 200;
    s->baroAlt = t * 7 - 1000;
    s->rssi = t % 1024;
    blackboxLogIteration(time);
    if (auxiliary && blackboxIteration) {
        GPS_home_llh = (gpsLocation_t){ .lat = 300000000, .lon = 1200000000, .altCm = 10000 };
        gpsSol.llh = GPS_home_llh;
        gpsSol.llh.lat += t;
        gpsSol.llh.lon -= t;
        gpsSol.numSat = 12;
        gpsSol.groundSpeed = t % 1000;
        gpsSol.time = time / 1000;
        writeGPSHomeFrame();
        writeGPSFrame(time);
        flightLogEventData_t event = { .syncBeep.time = time };
        blackboxLogEvent(FLIGHT_LOG_EVENT_SYNC_BEEP, &event);
    }
    blackboxAdvanceIterationTimers();
}

void blackboxAscentFixtureFinish(void)
{
    blackboxFinish();
}
