/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>

#include <limits.h>

extern "C" {
    #include "platform.h"
    #include "common/maths.h"

    #include "io/vtx.h"
    #include "io/vtx_msp.h"
    #include "io/vtx_control.h"
    #include "drivers/vtx_common.h"
    #include "drivers/vtx_table.h"
    #include "fc/runtime_config.h"
    #include "pg/vtx_table.h"
    #include "pg/pg_ids.h"

    static uint8_t mspFrame[15];
    extern mspVtxStatus_e mspVtxStatus;
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

//make clean test_vtx_msp_unittest
TEST(VtxMspUnitTest, TestVtxMspPacket)
{
    vtxSettingsConfigMutable()->band = 1;
    vtxSettingsConfigMutable()->channel = 2;
    vtxSettingsConfigMutable()->power = 3;
    vtxSettingsConfigMutable()->freq = 5800;
    vtxSettingsConfigMutable()->pitModeFreq = 5300;
    vtxSettingsConfigMutable()->lowPowerDisarm = VTX_LOW_POWER_DISARM_ALWAYS;

    vtxTableConfigMutable()->bands = 4;
    vtxTableConfigMutable()->channels = 5;
    vtxTableConfigMutable()->powerLevels = 6;

    uint8_t expectedFrame[15] = {5, 1, 2, 1, 0, 168, 22, 0, 1, 180, 20, 1, 4, 5, 6};

    prepareMspFrame(mspFrame);

    for (int i = 0; i < 15; i++) {
        EXPECT_EQ(expectedFrame[i], mspFrame[i]);
    }
}

TEST(VtxMspUnitTest, TestVtxMspReady)
{
    mspVtxStatus = MSP_VTX_STATUS_OFFLINE;
    vtxTableConfigMutable()->bands = 0;
    vtxTableConfigMutable()->channels = 0;
    vtxTableConfigMutable()->powerLevels = 0;

    setMspVtxDeviceStatusReady(0);

    EXPECT_EQ(MSP_VTX_STATUS_OFFLINE, mspVtxStatus);

    vtxTableConfigMutable()->bands = 1;
    vtxTableConfigMutable()->channels = 1;
    vtxTableConfigMutable()->powerLevels = 1;

    setMspVtxDeviceStatusReady(1); // testing wrong descriptor

    EXPECT_EQ(MSP_VTX_STATUS_OFFLINE, mspVtxStatus);

    setMspVtxDeviceStatusReady(0);

    EXPECT_EQ(MSP_VTX_STATUS_READY, mspVtxStatus);
}

static vtxDevType_e testDeviceType;
static uint8_t testBand;
static uint8_t testChannel;
static uint16_t testFrequency;
static uint8_t testPower;
static bool testRangeActive = true;

static const vtxVTable_t testVTable = {
    [](vtxDevice_t *, timeUs_t) {},
    [](const vtxDevice_t *) { return testDeviceType; },
    [](const vtxDevice_t *) { return true; },
    [](vtxDevice_t *, uint8_t band, uint8_t channel) { testBand = band; testChannel = channel; },
    [](vtxDevice_t *, uint8_t power) { testPower = power; },
    [](vtxDevice_t *, uint8_t) {},
    [](vtxDevice_t *, uint16_t frequency) { testFrequency = frequency; },
    [](const vtxDevice_t *, uint8_t *band, uint8_t *channel) { *band = testBand; *channel = testChannel; return true; },
    [](const vtxDevice_t *, uint8_t *power) { *power = testPower; return true; },
    [](const vtxDevice_t *, uint16_t *frequency) { *frequency = testFrequency; return true; },
    [](const vtxDevice_t *, unsigned *) { return false; },
    nullptr,
    nullptr
};
static vtxDevice_t testDevice = { &testVTable };

class ArmedVtxTest : public ::testing::TestWithParam<vtxDevType_e> {
protected:
    void SetUp() override
    {
        testDeviceType = GetParam();
        testBand = testChannel = 1;
        testFrequency = 5800;
        testPower = 1;
        testRangeActive = true;
        memset(vtxConfigMutable(), 0, sizeof(vtxConfig_t));
        memset(vtxSettingsConfigMutable(), 0, sizeof(vtxSettingsConfig_t));
        vtxSettingsConfigMutable()->band = 1;
        vtxSettingsConfigMutable()->channel = 1;
        vtxTableBandCount = 1;
        vtxTableChannelCount = 2;
        vtxTablePowerLevels = 3;
        vtxTableFrequency[0][0] = 5800;
        vtxTableFrequency[0][1] = 5825;
        vtxTableIsFactoryBand[0] = true;
        vtxCommonSetDevice(&testDevice);
        ENABLE_ARMING_FLAG(ARMED);
    }

    void TearDown() override
    {
        DISABLE_ARMING_FLAG(ARMED);
        vtxCommonSetDevice(nullptr);
        testRangeActive = true;
    }

    void process()
    {
        for (unsigned i = 0; i < 8; i++) {
            vtxUpdate(i * 10000);
        }
    }
};

TEST_P(ArmedVtxTest, RuleChangesChannelWhileArmedAndDisarmKeepsIt)
{
    auto &rule = vtxConfigMutable()->vtxChannelActivationConditions[0];
    rule.band = 1;
    rule.channel = 2;
    vtxUpdateActivatedChannel();
    ASSERT_EQ(2, vtxSettingsConfig()->channel);
    process();
    EXPECT_EQ(2, testChannel);
    testRangeActive = false;
    DISABLE_ARMING_FLAG(ARMED);
    vtxUpdateActivatedChannel();
    process();
    EXPECT_EQ(2, vtxSettingsConfig()->channel);
    EXPECT_EQ(2, testChannel);
}

TEST_P(ArmedVtxTest, UserFrequencyChangesWhileArmed)
{
    vtxSettingsConfigMutable()->band = 0;
    vtxSettingsConfigMutable()->freq = 5825;
    process();
    EXPECT_EQ(5825, testFrequency);
}

TEST_P(ArmedVtxTest, Rule39OverridesEarlierRulesWhileArmedAndSurvivesDisarm)
{
    ASSERT_EQ(40, MAX_CHANNEL_ACTIVATION_CONDITION_COUNT);
    vtxActivationConditionMutable(vtxConfigMutable(), 0)->channel = 1;
    auto rule = vtxActivationConditionMutable(vtxConfigMutable(), 39);
    rule->band = 1;
    rule->channel = 2;
    rule->power = 3;
    vtxUpdateActivatedChannel();
    process();
    EXPECT_EQ(2, testChannel);
    EXPECT_EQ(3, testPower);
    DISABLE_ARMING_FLAG(ARMED);
    testRangeActive = false;
    vtxUpdateActivatedChannel();
    process();
    EXPECT_EQ(2, testChannel);
    EXPECT_EQ(3, testPower);
}

TEST(VtxConfigurationTest, LoadsR2RulesAndHalfDuplexWithoutReset)
{
    struct oldConfig_t {
        vtxChannelActivationCondition_t rules[10];
        uint8_t halfDuplex;
    } saved = {};
    saved.halfDuplex = 0;
    for (unsigned i = 0; i < 10; i++) {
        saved.rules[i].auxChannelIndex = i;
        saved.rules[i].band = i + 1;
        saved.rules[i].channel = 8;
        saved.rules[i].power = 3;
        saved.rules[i].range.startStep = CHANNEL_VALUE_TO_STEP(1800);
        saved.rules[i].range.endStep = CHANNEL_VALUE_TO_STEP(2100);
    }
    const auto registry = pgFind(PG_VTX_CONFIG);
    ASSERT_NE(nullptr, registry);
    ASSERT_TRUE(pgLoad(registry, &saved, sizeof(saved), 1));
    EXPECT_EQ(0, vtxConfig()->halfDuplex);
    for (unsigned i = 0; i < 10; i++) {
        EXPECT_EQ(0, memcmp(&saved.rules[i], vtxActivationCondition(vtxConfig(), i), sizeof(saved.rules[i])));
    }
    const vtxChannelActivationCondition_t empty = {};
    for (unsigned i = 10; i < 40; i++) {
        EXPECT_EQ(0, memcmp(&empty, vtxActivationCondition(vtxConfig(), i), sizeof(empty)));
    }
}

TEST(VtxConfigurationTest, SavesAndReloadsAllFortyRules)
{
    const auto registry = pgFind(PG_VTX_CONFIG);
    ASSERT_NE(nullptr, registry);
    pgReset(registry);
    for (unsigned i = 0; i < 40; i++) {
        auto rule = vtxActivationConditionMutable(vtxConfigMutable(), i);
        rule->auxChannelIndex = i % 12;
        rule->band = 12;
        rule->channel = i % 8 + 1;
        rule->power = 3;
        rule->range.startStep = i;
        rule->range.endStep = i + 1;
    }
    uint8_t saved[sizeof(vtxConfig_t)];
    ASSERT_EQ(sizeof(saved), pgStore(registry, saved, sizeof(saved)));
    pgReset(registry);
    ASSERT_TRUE(pgLoad(registry, saved, sizeof(saved), 1));
    EXPECT_EQ(0, memcmp(saved, vtxConfig(), sizeof(saved)));
}

TEST_P(ArmedVtxTest, RuleChangesPowerWhileArmed)
{
    auto &rule = vtxConfigMutable()->vtxChannelActivationConditions[0];
    rule.power = 3;
    vtxUpdateActivatedChannel();
    ASSERT_EQ(3, vtxSettingsConfig()->power);
    process();
    EXPECT_EQ(3, testPower);
}

TEST_P(ArmedVtxTest, TwelfthCustomBandUsesItsFrequencyWhileArmed)
{
    ASSERT_EQ(12, VTX_TABLE_MAX_BANDS);
    memset(vtxTableConfigMutable(), 0, sizeof(vtxTableConfig_t));
    vtxTableConfigMutable()->bands = 12;
    vtxTableConfigMutable()->channels = 8;
    vtxTableConfigMutable()->frequency[11][7] = 5900;
    vtxTableConfigMutable()->bandLetters[11] = 'L';
    vtxTableInit();
    EXPECT_EQ('L', vtxCommonLookupBandLetter(&testDevice, 12));
    EXPECT_EQ(5900, vtxCommonLookupFrequency(&testDevice, 12, 8));
    EXPECT_EQ(0, vtxCommonLookupFrequency(&testDevice, 13, 1));
    auto &rule = vtxConfigMutable()->vtxChannelActivationConditions[0];
    rule.band = 12;
    rule.channel = 8;
    vtxUpdateActivatedChannel();
    ASSERT_EQ(12, vtxSettingsConfig()->band);
    ASSERT_EQ(8, vtxSettingsConfig()->channel);
    process();
    EXPECT_EQ(5900, testFrequency);
    prepareMspFrame(mspFrame);
    EXPECT_EQ(12, mspFrame[1]);
    EXPECT_EQ(12, mspFrame[12]);
}

INSTANTIATE_TEST_SUITE_P(Protocols, ArmedVtxTest,
    ::testing::Values(VTXDEV_TRAMP, VTXDEV_SMARTAUDIO, VTXDEV_MSP));

// STUBS

extern "C" {

    #include "build/debug.h"
    #include "fc/rc_modes.h"
    #include "rx/rx.h"
    #include "io/serial.h"
    #include "msp/msp.h"

    uint8_t debugMode = 0;
    int16_t debug[DEBUG16_VALUE_COUNT];

    uint8_t cliMode = 0;
    rxRuntimeState_t rxRuntimeState = rxRuntimeState_t();

    bool IS_RC_MODE_ACTIVE(boxId_e) {return false;}
    void beeperConfirmationBeeps(uint8_t) {}
    void saveConfigAndNotify(void) {}
    void crsfRxSendTelemetryData(void) {}
    void crsfRxWriteTelemetryData(const void *, int) {}
    bool failsafeIsActive(void) {return false;}
    bool isSerialPortShared(serialPortIdentifier_e, uint16_t, serialPortFunction_e) {return false;}
    bool isRangeActive(uint8_t , const channelRange_t *) {return testRangeActive;}
    int mspSerialPush(serialPortIdentifier_e, uint8_t, uint8_t *, int, mspDirection_e, mspVersion_e) {return 0;}
    void tfp_sprintf(char *, char*, ...) {}

    mspDescriptor_t getMspSerialPortDescriptor(const uint8_t ) {return 0;}
    mspDescriptor_t getMspTelemetryDescriptor(void) {return 0;}

    void mspCmsUpdateStatusString(void) {}
}
