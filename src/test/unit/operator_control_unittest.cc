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

#include <cmath>
#include <cstring>
#include <cstdint>
extern "C" {
#include "platform.h"
#include "common/axis.h"
#include "common/maths.h"
#include "rx/rx.h"
#include "fc/operator_control.h"
#include "fc/rc_controls.h"
}
#include "gtest/gtest.h"

class OperatorControlTest : public ::testing::Test {
protected:
    float raw[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    float channels[MAX_SUPPORTED_RC_CHANNEL_COUNT];

    void SetUp() override
    {
        memset(operatorControlConfigMutable(), 0, sizeof(operatorControlConfig_t));
        operatorControlConfigMutable()->stage1Forever = 1;
        for (unsigned i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++) {
            raw[i] = 1500;
            channels[i] = rcUsToNorm(1500);
        }
        channels[THROTTLE] = rcUsToNorm(1000);
        operatorControlInit(channels);
    }

    void rule(unsigned index = 0, unsigned aux = 1)
    {
        auto &r = operatorControlConfigMutable()->rules[index];
        r.auxChannelIndex = aux;
        r.range.startStep = CHANNEL_VALUE_TO_STEP(1500);
        r.range.endStep = CHANNEL_VALUE_TO_STEP(1700);
    }

    void update(uint32_t now, bool fresh = true, bool valid = true, uint32_t recoveryMs = 500)
    {
        operatorControlUpdate(now, fresh, valid, raw, MAX_SUPPORTED_RC_CHANNEL_COUNT, 885, 2115, recoveryMs);
    }

    void launch(uint32_t armTime = 30000)
    {
        operatorControlConfigMutable()->upnGoEnabled = 1;
        rule();
        raw[AUX2] = 1000;
        operatorControlInit(channels);
        update(29999, false, false);
        EXPECT_EQ(UPNGO_WAITING, operatorControlState());
        update(30000, false, false);
        ASSERT_TRUE(operatorControlWantsArm());
        operatorControlOnArmed(armTime);
        ASSERT_EQ(UPNGO_CLIMBING, operatorControlState());
    }
};

TEST_F(OperatorControlTest, NoRulesDisablesMlt)
{
    EXPECT_TRUE(mltIsSelected(nullptr, 0, 885, 2115));
}

TEST_F(OperatorControlTest, RangeIsLowerInclusiveUpperExclusiveAndOr)
{
    rule();
    raw[AUX2] = 1499;
    EXPECT_FALSE(mltIsSelected(raw, 18, 885, 2115));
    raw[AUX2] = 1500;
    EXPECT_TRUE(mltIsSelected(raw, 18, 885, 2115));
    raw[AUX2] = 1699;
    EXPECT_TRUE(mltIsSelected(raw, 18, 885, 2115));
    raw[AUX2] = 1700;
    EXPECT_FALSE(mltIsSelected(raw, 18, 885, 2115));
    rule(1, 2);
    raw[AUX3] = 1600;
    EXPECT_TRUE(mltIsSelected(raw, 18, 885, 2115));
}

TEST_F(OperatorControlTest, MissingOrInvalidSelectorCannotSelect)
{
    rule();
    EXPECT_FALSE(mltIsSelected(raw, 5, 885, 2115));
    raw[AUX2] = NAN;
    EXPECT_FALSE(mltIsSelected(raw, 18, 885, 2115));
    raw[AUX2] = 2200;
    EXPECT_FALSE(mltIsSelected(raw, 18, 885, 2115));
}

TEST_F(OperatorControlTest, CliRejectsMalformedOrOutOfRangeRules)
{
    const char *invalid[] = {
        "", "-1 1 1500 1700", "8 1 1500 1700", "0 14 1500 1700",
        "0 1 875 1700", "0 1 1500 2125", "0 1 1700 1500",
        "0 1 1501 1700", "0 1 1500", "0 1 1500 1700 extra",
        "999999999999999999 1 1500 1700", "x 1 1500 1700", "0 1 1500x 1700"
    };
    for (const auto text : invalid) {
        unsigned index = 99;
        mltRule_t parsed = {};
        EXPECT_FALSE(mltParseRule(text, &index, &parsed)) << text;
        EXPECT_EQ(99U, index);
    }
    unsigned index = 99;
    mltRule_t parsed = {};
    ASSERT_TRUE(mltParseRule("0 1 1500 1700", &index, &parsed));
    EXPECT_EQ(0U, index);
    EXPECT_EQ(1U, parsed.auxChannelIndex);
    EXPECT_EQ(CHANNEL_VALUE_TO_STEP(1500), parsed.range.startStep);
    EXPECT_EQ(CHANNEL_VALUE_TO_STEP(1700), parsed.range.endStep);
    EXPECT_TRUE(mltParseRule("0 0 900 900", &index, &parsed));
    EXPECT_FALSE(IS_RANGE_USABLE(&parsed.range));
}

TEST_F(OperatorControlTest, MltHoldsAllChannelsButReadsLiveSelector)
{
    rule();
    update(100);
    channels[THROTTLE] = rcUsToNorm(1600);
    channels[AUX1] = rcUsToNorm(1900);
    operatorControlApply(channels, true);
    raw[AUX2] = 1000;
    update(200);
    EXPECT_FALSE(operatorControlAllowsPilot());
    channels[THROTTLE] = rcUsToNorm(1000);
    channels[AUX1] = rcUsToNorm(1000);
    operatorControlApply(channels, true);
    EXPECT_FLOAT_EQ(rcUsToNorm(1600), channels[THROTTLE]);
    EXPECT_FLOAT_EQ(rcUsToNorm(1900), channels[AUX1]);

    // Real loss uses Stage 1 without replacing the saved pilot commands.
    channels[THROTTLE] = rcUsToNorm(1300);
    update(400, false, false);
    operatorControlApply(channels, false);
    EXPECT_FLOAT_EQ(rcUsToNorm(1300), channels[THROTTLE]);
    update(500);
    operatorControlApply(channels, true);
    EXPECT_FLOAT_EQ(rcUsToNorm(1600), channels[THROTTLE]);
    raw[AUX2] = 1600;
    update(600);
    EXPECT_TRUE(operatorControlAllowsPilot());
    channels[THROTTLE] = rcUsToNorm(1750);
    operatorControlApply(channels, true);
    EXPECT_FLOAT_EQ(rcUsToNorm(1750), channels[THROTTLE]);
}

TEST_F(OperatorControlTest, OneAddressedPacketCancelsBootLaunchPermanently)
{
    operatorControlConfigMutable()->upnGoEnabled = 1;
    rule();
    operatorControlInit(channels);
    raw[AUX2] = 1000;
    update(100);
    EXPECT_EQ(UPNGO_WAITING, operatorControlState());
    raw[AUX2] = 1600;
    update(101);
    EXPECT_EQ(UPNGO_FINISHED, operatorControlState());
    update(90000, false, false);
    EXPECT_FALSE(operatorControlWantsArm());
}

TEST_F(OperatorControlTest, StaleDataCannotCancelLaunch)
{
    operatorControlConfigMutable()->upnGoEnabled = 1;
    operatorControlInit(channels);
    update(30000, false, true);
    EXPECT_TRUE(operatorControlWantsArm());
    operatorControlApply(channels, false);
    EXPECT_FLOAT_EQ(rcUsToNorm(1000), channels[THROTTLE]);
    EXPECT_FLOAT_EQ(rcUsToNorm(1900), channels[AUX2]);
    operatorControlOnArmed(35000);
    operatorControlApply(channels, false);
    EXPECT_FLOAT_EQ(rcUsToNorm(1650), channels[THROTTLE]);
    EXPECT_FLOAT_EQ(0, channels[ROLL]);
    EXPECT_FLOAT_EQ(0, channels[PITCH]);
    EXPECT_FLOAT_EQ(0, channels[YAW]);
}

TEST_F(OperatorControlTest, LandingDeadlineStartsAtActualArm)
{
    launch(35000);
    update(94999, false, false);
    EXPECT_EQ(UPNGO_CLIMBING, operatorControlState());
    update(95000, false, false);
    EXPECT_TRUE(operatorControlIsLanding());
    operatorControlApply(channels, false);
    EXPECT_FLOAT_EQ(rcUsToNorm(1550), channels[THROTTLE]);
}

TEST_F(OperatorControlTest, TakeoverRequiresContinuousAddressedRecovery)
{
    launch();
    raw[AUX2] = 1600;
    update(31000);
    update(31499);
    EXPECT_EQ(UPNGO_CLIMBING, operatorControlState());
    raw[AUX2] = 1000;
    update(31500);
    raw[AUX2] = 1600;
    update(32000);
    update(32499);
    EXPECT_FALSE(operatorControlTakingOver());
    update(32500);
    EXPECT_TRUE(operatorControlTakingOver());
    EXPECT_TRUE(operatorControlAllowsPilot());
    channels[AUX1] = rcUsToNorm(1000);
    channels[THROTTLE] = rcUsToNorm(1200);
    operatorControlApply(channels, true);
    EXPECT_FLOAT_EQ(rcUsToNorm(1200), channels[THROTTLE]);
    EXPECT_FLOAT_EQ(rcUsToNorm(1000), channels[AUX1]);
}

TEST_F(OperatorControlTest, LossDuringRecoveryRestartsItsTimer)
{
    launch();
    raw[AUX2] = 1600;
    update(31000);
    update(31400, false, false);
    update(31500);
    update(31999);
    EXPECT_FALSE(operatorControlTakingOver());
    update(32000);
    EXPECT_TRUE(operatorControlTakingOver());
}

TEST_F(OperatorControlTest, LandingCanRecoverAndNeverRestartsLaunch)
{
    launch();
    update(90000, false, false);
    ASSERT_TRUE(operatorControlIsLanding());
    raw[AUX2] = 1600;
    update(91000);
    update(91500);
    ASSERT_TRUE(operatorControlTakingOver());
    operatorControlOnDisarm();
    update(200000, false, false);
    EXPECT_EQ(UPNGO_FINISHED, operatorControlState());
}

TEST_F(OperatorControlTest, DisarmDuringClimbStopsAutonomyPermanently)
{
    launch();
    operatorControlOnDisarm();
    update(200000, false, false);
    EXPECT_EQ(UPNGO_FINISHED, operatorControlState());
    EXPECT_FALSE(operatorControlWantsArm());
}

TEST_F(OperatorControlTest, LandingTimerWorksAcrossMillisWrap)
{
    launch(UINT32_MAX - 10000U);
    update(49998, false, false);
    EXPECT_EQ(UPNGO_CLIMBING, operatorControlState());
    update(49999, false, false);
    EXPECT_TRUE(operatorControlIsLanding());
}

TEST_F(OperatorControlTest, InfiniteStage1DoesNotDisableExplicitStage2)
{
    EXPECT_TRUE(operatorControlKeepStage1(false));
    EXPECT_FALSE(operatorControlKeepStage1(true));
    operatorControlConfigMutable()->stage1Forever = 0;
    EXPECT_FALSE(operatorControlKeepStage1(false));
    launch();
    EXPECT_TRUE(operatorControlKeepStage1(false));
}
