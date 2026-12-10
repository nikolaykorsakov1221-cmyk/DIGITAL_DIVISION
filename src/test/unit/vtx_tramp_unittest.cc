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

#include <array>
#include <deque>
#include <vector>

extern "C" {
#include "platform.h"
#include "build/debug.h"
#include "common/bitarray.h"
#include "drivers/vtx_common.h"
#include "drivers/vtx_table.h"
#include "fc/operator_control.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "io/serial.h"
#include "io/vtx.h"
#include "io/vtx_control.h"
#include "io/vtx_tramp.h"
#include "pg/vtx_table.h"
#include "rx/rx.h"

float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
uint8_t cliMode;
uint8_t debugMode;
int16_t debug[DEBUG16_VALUE_COUNT];
}

#include "gtest/gtest.h"

static serialPort_t port;
static std::deque<uint8_t> incoming;
static std::vector<uint16_t> frequencyCommands;
static timeUs_t now;
static uint16_t deviceFrequency = 3190;
static uint16_t devicePower = 100;
// The user's VTX reports 5.8 GHz limits while operating at 3.2 GHz.
static uint16_t deviceMin = 5100;
static uint16_t deviceMax = 6000;
static uint8_t deviceLock;

static uint8_t checksum(const uint8_t *frame)
{
    uint8_t sum = 0;
    for (unsigned i = 1; i < 14; ++i) {
        sum += frame[i];
    }
    return sum;
}

static void reply(char command)
{
    std::array<uint8_t, 16> frame{};
    frame[0] = 0x0f;
    frame[1] = command;
    auto put = [&](unsigned offset, uint16_t value) {
        frame[offset] = value & 0xff;
        frame[offset + 1] = value >> 8;
    };
    switch (command) {
    case 'r':
        put(2, deviceMin);
        put(4, deviceMax);
        put(6, 600);
        break;
    case 'v':
        put(2, deviceFrequency);
        put(4, devicePower);
        frame[6] = deviceLock;
        put(8, devicePower);
        break;
    case 's':
        put(6, 35);
        break;
    }
    frame[14] = checksum(frame.data());
    incoming.insert(incoming.end(), frame.begin(), frame.end());
}

static void process(unsigned ticks = 30)
{
    for (unsigned i = 0; i < ticks; ++i) {
        now += 200000; // The real VTX task runs at 5 Hz.
        vtxUpdate(now);
    }
}

static void pilot(unsigned aux6, unsigned aux7, unsigned aux3 = 1500, unsigned aux5 = 1500)
{
    float raw[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    for (auto &value : raw) {
        value = 1500;
    }
    raw[THROTTLE] = 1000;
    raw[NON_AUX_CHANNEL_COUNT + 2] = aux3;
    raw[NON_AUX_CHANNEL_COUNT + 4] = aux5;
    raw[NON_AUX_CHANNEL_COUNT + 5] = aux6;
    raw[NON_AUX_CHANNEL_COUNT + 6] = aux7;
    operatorControlUpdate(now / 1000, true, true, raw, MAX_SUPPORTED_RC_CHANNEL_COUNT, 885, 2115, 500, 100);
    for (unsigned i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; ++i) {
        rcData[i] = rcUsToNorm(raw[i]);
    }
    operatorControlApply(rcData, true);
    updateActivatedModes();
    vtxUpdateActivatedChannel();
}

TEST(VtxTrampIntegration, DumpRulesReachWireBeforeAndAfterArm)
{
    // Keep one device session: the driver state has the same lifetime as a boot.
    memset(vtxConfigMutable(), 0, sizeof(vtxConfig_t));
    memset(vtxSettingsConfigMutable(), 0, sizeof(vtxSettingsConfig_t));
    memset(vtxTableConfigMutable(), 0, sizeof(vtxTableConfig_t));
    memset(operatorControlConfigMutable(), 0, sizeof(operatorControlConfig_t));
    operatorControlConfigMutable()->upnGoEnabled = true;
    operatorControlConfigMutable()->upnGoArmTime = 30;
    operatorControlConfigMutable()->upnGoLinkQuality = 40;
    operatorControlConfigMutable()->mltLearnChannel = 5; // DD_mlt aux 4
    operatorControlInit(rcData);
    DISABLE_ARMING_FLAG(ARMED);

    const uint16_t frequencies[4][8] = {
        {3330, 3350, 3370, 3390, 3410, 3430, 3450, 3470},
        {3340, 3360, 3380, 3400, 3420, 3440, 3460, 3480},
        {3170, 3190, 3210, 3230, 3250, 3270, 3290, 3310},
        {3060, 3080, 3100, 3120, 3140, 3160, 3180, 3200},
    };
    auto table = vtxTableConfigMutable();
    table->bands = 4;
    table->channels = 8;
    table->powerLevels = 3;
    memcpy(table->frequency, frequencies, sizeof(frequencies));
    table->powerValues[0] = 25;
    table->powerValues[1] = 100;
    table->powerValues[2] = 600;
    vtxTableInit();

    // Exact active rules from the supplied CLI dump; 23..39 are empty.
    const unsigned rules[][7] = {
        {0,6,0,0,0,975,1025}, {1,6,0,0,0,1050,1150},
        {2,6,0,0,0,1150,1175}, {3,6,0,0,0,1200,1275},
        {4,6,0,0,0,1300,1375}, {5,6,0,0,0,1400,1475},
        {6,6,0,0,0,1500,1525}, {7,6,0,0,0,1550,1625},
        {8,6,1,0,0,1650,1725}, {9,6,1,0,0,1750,1800},
        {10,6,3,0,0,1800,1875}, {11,6,3,0,0,1900,2025},
        {12,5,0,1,0,975,1075}, {13,5,0,2,0,1100,1225},
        {14,5,0,3,0,1250,1375}, {15,5,0,4,0,1400,1475},
        {16,5,0,5,0,1500,1575}, {17,5,0,6,0,1600,1675},
        {18,5,0,7,0,1700,1825}, {19,5,0,8,0,1850,2025},
        {20,2,0,0,1,900,1100}, {21,2,0,0,2,1400,1600},
        {22,2,0,0,3,1900,2100},
    };
    for (const auto &r : rules) {
        auto rule = vtxActivationConditionMutable(vtxConfigMutable(), r[0]);
        *rule = {(uint8_t)r[1], (uint8_t)r[2], (uint8_t)r[3], (uint8_t)r[4],
            {(uint8_t)CHANNEL_VALUE_TO_STEP(r[5]), (uint8_t)CHANNEL_VALUE_TO_STEP(r[6])}};
    }
    auto userMode = modeActivationConditionsMutable(2);
    userMode->modeId = BOXUSER1; // Permanent mode ID 40 in the dump.
    userMode->auxChannelIndex = 9;
    userMode->range = {MIN_MODE_RANGE_STEP, MAX_MODE_RANGE_STEP};
    analyzeModeActivationConditions();

    auto settings = vtxSettingsConfigMutable();
    settings->vtx_type = VTXDEV_TRAMP;
    settings->vtx_uart = SERIAL_PORT_USART1;
    settings->band = 3;
    settings->channel = 5;
    settings->freq = 3250;
    settings->power = 2;
    vtxConfigMutable()->halfDuplex = true;
    ASSERT_TRUE(vtxTrampInit());
    pilot(1550, 2000);
    process();
    ASSERT_TRUE(vtxCommonDeviceIsReady(vtxCommonDevice()));
    ASSERT_TRUE(operatorControlAllowsPilot());
    ASSERT_EQ(UPNGO_FINISHED, operatorControlState());
    ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXUSER1));
    ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXVTXCONTROLDISABLE));

    const unsigned positions[] = {1000, 1150, 1300, 1450, 1550, 1650, 1750, 1950};
    for (unsigned band : {3U, 1U}) {
        for (unsigned i = 0; i < 8; ++i) {
            SCOPED_TRACE(::testing::Message() << "band " << band << " channel " << i + 1);
            const size_t before = frequencyCommands.size();
            pilot(positions[i], band == 3 ? 2000 : 1700);
            EXPECT_EQ(band, settings->band);
            EXPECT_EQ(i + 1, settings->channel);
            process();
            ASSERT_GT(frequencyCommands.size(), before);
            EXPECT_EQ(frequencies[band - 1][i], frequencyCommands.back());
            EXPECT_EQ(frequencies[band - 1][i], deviceFrequency);
        }
    }

    pilot(1950, 2000, 2000);
    process();
    EXPECT_EQ(600, devicePower);
    operatorControlOnArmed(now / 1000);
    ENABLE_ARMING_FLAG(ARMED);
    pilot(1150, 2000);
    process();
    EXPECT_EQ(3190, deviceFrequency);
    // An unselected MLT unit holds its VTX switches too.
    pilot(1300, 2000, 1500, 1800);
    process();
    EXPECT_EQ(3190, deviceFrequency);
    pilot(1300, 2000);
    process();
    EXPECT_EQ(3210, deviceFrequency);
    DISABLE_ARMING_FLAG(ARMED);
    process();
    EXPECT_EQ(3210, deviceFrequency);

    vtxTrampDiagnostics_t diagnostics;
    vtxTrampGetDiagnostics(&diagnostics);
    EXPECT_EQ(5100, diagnostics.minFrequency);
    EXPECT_EQ(6000, diagnostics.maxFrequency);
    EXPECT_EQ(3210, diagnostics.currentFrequency);
    EXPECT_EQ(3210, diagnostics.requestedFrequency);
    EXPECT_TRUE(diagnostics.requestedFrequencyValid);
    EXPECT_EQ(frequencyCommands.size(), diagnostics.frequencyCommands);
    EXPECT_EQ(3210, diagnostics.lastFrequencyCommand);
    EXPECT_GT(diagnostics.responses, 0U);

    // Reproduce both test2 snapshots with the exact received AUX values.
    for (const auto &sample : {std::array<unsigned, 2>{1032, 3170}, {1969, 3310}}) {
        const size_t before = frequencyCommands.size();
        pilot(sample[0], 1937, 1000);
        process();
        vtxTrampGetDiagnostics(&diagnostics);
        EXPECT_TRUE(vtxCommonDeviceIsReady(vtxCommonDevice()));
        EXPECT_TRUE(diagnostics.requestedFrequencyValid);
        EXPECT_EQ(sample[1], diagnostics.requestedFrequency);
        EXPECT_EQ(sample[1], diagnostics.configuredFrequency);
        EXPECT_EQ(sample[1], diagnostics.currentFrequency);
        ASSERT_GT(frequencyCommands.size(), before);
        EXPECT_EQ(sample[1], frequencyCommands.back());
        EXPECT_EQ(sample[1], deviceFrequency);
    }

    // Only nonzero entries in active CUSTOM bands can override device limits.
    const auto expectRejected = [&](uint16_t frequency) {
        vtxCommonSetFrequency(vtxCommonDevice(), frequency);
        vtxTrampGetDiagnostics(&diagnostics);
        EXPECT_EQ(frequency, diagnostics.requestedFrequency);
        EXPECT_FALSE(diagnostics.requestedFrequencyValid);
        EXPECT_EQ(3310, diagnostics.configuredFrequency);
    };
    expectRejected(3201); // Not in the table.
    vtxTableFrequency[3][7] = 0;
    expectRejected(0); // Disabled table entry.
    vtxTableFrequency[3][7] = frequencies[3][7];
    vtxTableIsFactoryBand[2] = true;
    expectRejected(3170);
    vtxTableIsFactoryBand[2] = false;
    vtxTableFrequency[4][0] = 3000;
    expectRejected(3000); // Outside the configured band count.
    vtxTableChannelCount = 7;
    expectRejected(3310); // Outside the configured channel count.
    vtxTableChannelCount = 8;
    vtxTableBandCount = 0;
    expectRejected(3170);
    vtxTableBandCount = 4;

    // Frequencies inside the reported limits still work without a table entry.
    vtxCommonSetFrequency(vtxCommonDevice(), 5800);
    vtxTrampGetDiagnostics(&diagnostics);
    EXPECT_TRUE(diagnostics.requestedFrequencyValid);
    EXPECT_EQ(5800, diagnostics.configuredFrequency);

    // Devices with correct limits still use the same protocol path.
    deviceMin = 3060;
    deviceMax = 3480;
    reply('r');
    pilot(1450, 2000);
    process();
    EXPECT_EQ(3230, deviceFrequency);

    // A race lock also leaves the driver ready but suppresses frequency commands.
    deviceLock = 1;
    reply('v');
    process();
    const size_t beforeLocked = frequencyCommands.size();
    pilot(1550, 2000);
    process();
    vtxTrampGetDiagnostics(&diagnostics);
    EXPECT_TRUE(vtxCommonDeviceIsReady(vtxCommonDevice()));
    EXPECT_TRUE(diagnostics.requestedFrequencyValid);
    EXPECT_EQ(3250, diagnostics.configuredFrequency);
    EXPECT_EQ(1, diagnostics.controlMode);
    EXPECT_EQ(3230, diagnostics.currentFrequency);
    EXPECT_EQ(beforeLocked, frequencyCommands.size());
    deviceLock = 0;
    reply('v');
    process();
    EXPECT_EQ(3250, deviceFrequency);

    // CLI intentionally pauses the exchange; reading diagnostics must not send anything.
    cliMode = true;
    const size_t beforeCli = frequencyCommands.size();
    pilot(1650, 2000);
    process();
    vtxTrampGetDiagnostics(&diagnostics);
    EXPECT_EQ(beforeCli, diagnostics.frequencyCommands);
    EXPECT_EQ(beforeCli, frequencyCommands.size());
    EXPECT_EQ(3250, deviceFrequency);
    cliMode = false;
    process();
    EXPECT_EQ(3270, deviceFrequency);
}

extern "C" {
serialPort_t *openSerialPort(serialPortIdentifier_e identifier, serialPortFunction_e function,
    serialReceiveCallbackPtr, void *, uint32_t baudrate, portMode_e mode, portOptions_e options)
{
    EXPECT_EQ(SERIAL_PORT_USART1, identifier);
    EXPECT_EQ(FUNCTION_VTX_TRAMP, function);
    EXPECT_EQ(9600U, baudrate);
    EXPECT_EQ(MODE_RXTX, mode);
    EXPECT_EQ(SERIAL_BIDIR, options);
    return &port;
}

uint32_t serialRxBytesWaiting(const serialPort_t *) { return incoming.size(); }
uint8_t serialRead(serialPort_t *)
{
    const uint8_t value = incoming.front();
    incoming.pop_front();
    return value;
}

void serialWriteBuf(serialPort_t *, const uint8_t *data, int count)
{
    ASSERT_EQ(16, count);
    ASSERT_EQ(0x0f, data[0]);
    ASSERT_EQ(checksum(data), data[14]);
    ASSERT_EQ(0, data[15]);
    const uint16_t value = data[2] | (data[3] << 8);
    switch (data[1]) {
    case 'r': case 'v': case 's':
        reply(data[1]);
        break;
    case 'F':
        frequencyCommands.push_back(value);
        deviceFrequency = value;
        break;
    case 'P':
        devicePower = value;
        break;
    }
}

bool failsafeIsActive(void) { return false; }
bool featureIsEnabled(uint32_t) { return false; }
uint32_t millis(void) { return now / 1000; }
uint32_t micros(void) { return now; }
void beeperConfirmationBeeps(uint8_t) {}
void trampCmsUpdateStatusString(void) {}
void saveConfigAndNotify(void) {}
void tfp_sprintf(char *, const char *, ...) {}
}

