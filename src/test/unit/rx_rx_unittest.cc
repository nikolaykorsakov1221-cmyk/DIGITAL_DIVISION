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

    #include "pg/rx.h"
    #include "build/debug.h"
    #include "drivers/io.h"
    #include "fc/rc_controls.h"
    #include "fc/operator_control.h"
    extern const operatorControlConfig_t pgResetTemplate_operatorControlConfig;
    #include "fc/runtime_config.h"
    #include "flight/failsafe.h"
    #include "rx/rx.h"
    #include "fc/rc_modes.h"
    #include "common/maths.h"
    #include "common/utils.h"
    #include "config/feature.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "io/beeper.h"

    extern boxBitmask_t rcModeActivationMask;
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode = 0;
    uint8_t armingFlags = 0;

    bool isPulseValid(uint16_t pulseDuration);

    PG_RESET_TEMPLATE(featureConfig_t, featureConfig,
        .enabledFeatures = 0
    );

    PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
    PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

#define DE_ACTIVATE_ALL_BOXES   0

typedef struct testData_s {
    bool isPPMDataBeingReceived;
    bool isPWMDataBeingReceived;
} testData_t;

static testData_t testData;

#if 0 //!! valid pulse handling has changed so these test now test removed functions
TEST(RxTest, TestValidFlightChannels)
{
    // given
    memset(&testData, 0, sizeof(testData));
    memset(&rcModeActivationMask, 0, sizeof(rcModeActivationMask)); // BOXFAILSAFE must be OFF

    // and
    rxConfigMutable()->rx_min_usec = 1000;
    rxConfigMutable()->rx_max_usec = 2000;

    // and
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MIN);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(1600);

    analyzeModeActivationConditions();

    // when
    rxInit();

    // then (ARM channel should be positioned just 1 step above active range to init to OFF)
    EXPECT_EQ(1625, rcData[modeActivationConditions(0)->auxChannelIndex + NON_AUX_CHANNEL_COUNT]);

    // given
    rxResetFlightChannelStatus();

    // and
    for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
        bool validPulse = isPulseValid(1500);
        rxUpdateFlightChannelStatus(channelIndex, validPulse);
    }

    // then
    EXPECT_TRUE(rxHaveValidFlightChannels());
}

TEST(RxTest, TestValidFlightChannelsHighArm)
{
    // given
    memset(&testData, 0, sizeof(testData));
    memset(&rcModeActivationMask, 0, sizeof(rcModeActivationMask)); // BOXFAILSAFE must be OFF

    // and
    rxConfigMutable()->rx_min_usec = 1000;
    rxConfigMutable()->rx_max_usec = 2000;

    // and
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1400);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MAX);

    analyzeModeActivationConditions();

    // when
    rxInit();

    // then (ARM channel should be positioned just 1 step below active range to init to OFF)
    EXPECT_EQ(1375, rcData[modeActivationConditions(0)->auxChannelIndex + NON_AUX_CHANNEL_COUNT]);

    // given
    rxResetFlightChannelStatus();

    // and
    for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
        bool validPulse = isPulseValid(1500);
        rxUpdateFlightChannelStatus(channelIndex, validPulse);
    }

    // then
    EXPECT_TRUE(rxHaveValidFlightChannels());
}

TEST(RxTest, TestInvalidFlightChannels)
{
    // given
    memset(&testData, 0, sizeof(testData));

    // and
    rxConfigMutable()->rx_min_usec = 1000;
    rxConfigMutable()->rx_max_usec = 2000;

    // and
    modeActivationConditionsMutable(0)->auxChannelIndex = 0;
    modeActivationConditionsMutable(0)->modeId = BOXARM;
    modeActivationConditionsMutable(0)->range.startStep = CHANNEL_VALUE_TO_STEP(1400);
    modeActivationConditionsMutable(0)->range.endStep = CHANNEL_VALUE_TO_STEP(CHANNEL_RANGE_MAX);

    analyzeModeActivationConditions();

    // and
    uint16_t channelPulses[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    memset(&channelPulses, 1500, sizeof(channelPulses));

    // and
    rxInit();

    // then (ARM channel should be positioned just 1 step below active range to init to OFF)
    EXPECT_EQ(1375, rcData[modeActivationConditions(0)->auxChannelIndex + NON_AUX_CHANNEL_COUNT]);

    // and
    for (uint8_t stickChannelIndex = 0; stickChannelIndex < STICK_CHANNEL_COUNT; stickChannelIndex++) {
        // given
        rxResetFlightChannelStatus();

        for (uint8_t otherStickChannelIndex = 0; otherStickChannelIndex < STICK_CHANNEL_COUNT; otherStickChannelIndex++) {
            channelPulses[otherStickChannelIndex] = rxConfig()->rx_min_usec;
        }
        channelPulses[stickChannelIndex] = rxConfig()->rx_min_usec - 1;

        // when
        for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
            bool validPulse = isPulseValid(channelPulses[channelIndex]);
            rxUpdateFlightChannelStatus(channelIndex, validPulse);
        }

        // then
        EXPECT_FALSE(rxHaveValidFlightChannels());

        // given
        rxResetFlightChannelStatus();

        for (uint8_t otherStickChannelIndex = 0; otherStickChannelIndex < STICK_CHANNEL_COUNT; otherStickChannelIndex++) {
            channelPulses[otherStickChannelIndex] = rxConfig()->rx_max_usec;
        }
        channelPulses[stickChannelIndex] = rxConfig()->rx_max_usec + 1;

        // when
        for (uint8_t channelIndex = 0; channelIndex < MAX_SUPPORTED_RC_CHANNEL_COUNT; channelIndex++) {
            bool validPulse = isPulseValid(channelPulses[channelIndex]);
            rxUpdateFlightChannelStatus(channelIndex, validPulse);
        }

        // then
        EXPECT_FALSE(rxHaveValidFlightChannels());
    }
}
#endif

static uint32_t testMillis;
static float incoming[MAX_SUPPORTED_RC_CHANNEL_COUNT];
static uint8_t incomingStatus;
static bool stage2Active;

class OperatorRxTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        testMillis = 1000;
        linkQualitySource = LQ_SOURCE_RX_PROTOCOL_CRSF;
        setLinkQualityDirect(100);
        stage2Active = false;
        memset(&rcModeActivationMask, 0, sizeof(rcModeActivationMask));
        *operatorControlConfigMutable() = pgResetTemplate_operatorControlConfig;
        operatorControlConfigMutable()->stage1Forever = 0;
        memset(rxConfigMutable(), 0, sizeof(rxConfig_t));
        rxConfigMutable()->midrc = 1500;
        rxConfigMutable()->rx_min_usec = 885;
        rxConfigMutable()->rx_max_usec = 2115;
        rxConfigMutable()->max_aux_channel = 12;
        failsafeConfigMutable()->failsafe_recovery_delay = 1;
        failsafeConfigMutable()->failsafe_throttle = 1550;
        for (unsigned i = 0; i < RX_MAPPABLE_CHANNEL_COUNT; i++) {
            rxConfigMutable()->rcmap[i] = i;
        }
        for (unsigned i = 0; i < NON_AUX_CHANNEL_COUNT; i++) {
            rxChannelRangeConfigsMutable(i)->min = 1000;
            rxChannelRangeConfigsMutable(i)->max = 2000;
        }
        for (unsigned i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++) {
            incoming[i] = 1500;
            rxFailsafeChannelConfigsMutable(i)->mode = RX_FAILSAFE_MODE_HOLD;
        }
        rxFailsafeChannelConfigsMutable(THROTTLE)->mode = RX_FAILSAFE_MODE_SET;
        rxFailsafeChannelConfigsMutable(THROTTLE)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(1300);
        auto &rule = operatorControlConfigMutable()->rules[0];
        rule.auxChannelIndex = 1;
        rule.range.startStep = CHANNEL_VALUE_TO_STEP(1500);
        rule.range.endStep = CHANNEL_VALUE_TO_STEP(1700);
        rxRuntimeState.channelCount = 16;
        rxInit();
        rxRuntimeState.rxProvider = RX_PROVIDER_SERIAL;
        rxRuntimeState.rcReadRawFn = [](const rxRuntimeState_t *, uint8_t channel) { return incoming[channel]; };
        rxRuntimeState.rcFrameStatusFn = [](rxRuntimeState_t *) { return incomingStatus; };
    }

    void frame(uint32_t now, uint8_t status = RX_FRAME_COMPLETE)
    {
        testMillis = now;
        incomingStatus = status;
        rxFrameCheck(now * 1000, 10000);
        calculateRxChannelsAndUpdateFailsafe(now * 1000);
    }
};

TEST_F(OperatorRxTest, LiveSelectorReleasesAllHeldChannels)
{
    incoming[THROTTLE] = 1650;
    incoming[AUX1] = 1900;
    frame(1010);
    float held[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    memcpy(held, rcData, sizeof(held));
    for (unsigned i = 0; i < 16; i++) {
        incoming[i] = 1100 + i * 20;
    }
    incoming[AUX2] = 1000;
    frame(1020);
    for (unsigned i = 0; i < 16; i++) {
        EXPECT_FLOAT_EQ(held[i], rcData[i]) << i;
    }
    incoming[AUX2] = 1600;
    frame(1030);
    for (unsigned i = 0; i < 16; i++) {
        EXPECT_FLOAT_EQ(rcUsToNorm(incoming[i]), rcData[i]) << i;
    }
}

TEST_F(OperatorRxTest, ReceiverFailsafeFramesLeadToConfiguredStage1)
{
    incoming[THROTTLE] = 1650;
    frame(1010);
    incoming[THROTTLE] = 2000;
    frame(1100, RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE);
    EXPECT_FLOAT_EQ(rcUsToNorm(1650), rcData[THROTTLE]);
    frame(1400, RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE);
    EXPECT_FLOAT_EQ(rcUsToNorm(1300), rcData[THROTTLE]);
    EXPECT_FALSE(rxAreFlightChannelsValid());
}

TEST_F(OperatorRxTest, InvalidFlightChannelCannotLeakOtherCommands)
{
    incoming[THROTTLE] = 1650;
    frame(1010);
    incoming[ROLL] = 0;
    incoming[THROTTLE] = 2000;
    incoming[AUX2] = 1000;
    frame(1020);
    EXPECT_FLOAT_EQ(rcUsToNorm(1650), rcData[THROTTLE]);
    EXPECT_FALSE(rxAreFlightChannelsValid());
    frame(1400);
    EXPECT_FLOAT_EQ(rcUsToNorm(1300), rcData[THROTTLE]);
}

TEST_F(OperatorRxTest, LandingTakeoverUsesLiveAuxInSameRxCycle)
{
    operatorControlConfigMutable()->upnGoEnabled = 1;
    operatorControlInit(rcData);
    operatorControlUpdate(30000, false, false, incoming, 16, 885, 2115, 100, 0);
    operatorControlOnArmed(30000);
    operatorControlUpdate(90000, false, false, incoming, 16, 885, 2115, 100, 0);
    stage2Active = true;
    for (unsigned i = 0; i < 16; i++) {
        incoming[i] = 1100 + i * 30;
    }
    incoming[AUX2] = 1600;
    frame(90100);
    ASSERT_TRUE(stage2Active);
    frame(90200);
    ASSERT_FALSE(stage2Active);
    for (unsigned i = 0; i < 16; i++) {
        EXPECT_FLOAT_EQ(rcUsToNorm(incoming[i]), rcData[i]) << i;
    }
}

TEST_F(OperatorRxTest, SbusQualityCountsReportedFramesAndIgnoresPendingPolls)
{
    linkQualitySource = LQ_SOURCE_NONE;
    for (uint32_t i = 0; i < 16; i++) {
        frame(1100 + i * 10, RX_FRAME_COMPLETE | RX_FRAME_DROPPED);
    }
    EXPECT_EQ(0, rxGetLinkQualityPercent());
    for (uint32_t i = 0; i < 16; i++) {
        frame(1300 + i * 10);
    }
    ASSERT_EQ(100, rxGetLinkQualityPercent());
    for (uint32_t i = 0; i < 50; i++) {
        frame(1460 + i, RX_FRAME_PENDING);
    }
    EXPECT_EQ(100, rxGetLinkQualityPercent());
    for (uint32_t i = 0; i < 8; i++) {
        frame(1600 + i * 10, RX_FRAME_COMPLETE | RX_FRAME_DROPPED);
    }
    EXPECT_EQ(50, rxGetLinkQualityPercent());
}

TEST_F(OperatorRxTest, LowCrsfQualityCannotReleaseAutonomousControl)
{
    operatorControlConfigMutable()->upnGoEnabled = 1;
    operatorControlInit(rcData);
    operatorControlUpdate(30000, false, false, incoming, 16, 885, 2115, 100, 0);
    operatorControlOnArmed(30000);
    incoming[AUX2] = 1600;
    setLinkQualityDirect(49);
    frame(31000);
    frame(32000);
    EXPECT_TRUE(operatorControlIsAutonomous());
    setLinkQualityDirect(50);
    frame(33000);
    frame(33100);
    EXPECT_FALSE(operatorControlIsAutonomous());
}

// STUBS

extern "C" {
    void failsafeOnValidDataFailed() {}
    void failsafeOnValidDataReceived() {}

    void failsafeOnRxSuspend(uint32_t ) {}
    void failsafeOnRxResume(void) {}
    bool failsafeIsActive(void) { return stage2Active; }
    void failsafeUpdateState(void) { if (operatorControlTakingOver()) stage2Active = false; }
    bool failsafeIsReceivingRxData(void) { return true; }
    uint32_t failsafeFailurePeriodMs(void) { return 400; }
    uint16_t flightModeFlags = 0;

    uint32_t micros(void) { return testMillis * 1000; }
    uint32_t millis(void) { return testMillis; }

    bool isPPMDataBeingReceived(void) {
        return testData.isPPMDataBeingReceived;
    }

    bool isPWMDataBeingReceived(void) {
        return testData.isPWMDataBeingReceived;
    }

    void resetPPMDataReceivedState(void) {}
    bool rxMspFrameComplete(void) { return false; }

    void crsfRxInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void ibusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void jetiExBusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void sbusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void spektrumInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void sumdInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void sumhInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void xBusInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void rxMspInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void rxPwmInit(const rxConfig_t *, rxRuntimeState_t *) {}
    void setArmingDisabled(armingDisableFlags_e flag) { UNUSED(flag); }
    void unsetArmingDisabled(armingDisableFlags_e flag) { UNUSED(flag); }
    bool taskUpdateRxMainInProgress(void) { return false; }
    float pt1FilterGain(float f_cut, float dT)
    {
        UNUSED(f_cut);
        UNUSED(dT);
        return 0.0;
    }

    void pt1FilterInit(pt1Filter_t *filter, float k)
    {
        UNUSED(filter);
        UNUSED(k);
    }

    void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k)
    {
        UNUSED(filter);
        UNUSED(k);
    }

    float pt1FilterApply(pt1Filter_t *filter, float input)
    {
        UNUSED(filter);
        UNUSED(input);
        return 0.0;
    }

    void pinioBoxTaskControl(void) {}
}
