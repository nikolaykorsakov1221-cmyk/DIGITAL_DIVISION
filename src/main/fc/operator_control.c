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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if ENABLE_OPERATOR_CONTROL

#include "common/axis.h"
#include "common/maths.h"
#include "common/time.h"
#include "fc/operator_control.h"
#include "fc/rc_controls.h"
#include "pg/pg_ids.h"
#include "rx/rx.h"

PG_REGISTER_WITH_RESET_TEMPLATE(operatorControlConfig_t, operatorControlConfig, PG_OPERATOR_CONTROL_CONFIG, 0);

PG_RESET_TEMPLATE(operatorControlConfig_t, operatorControlConfig,
    .stage1Forever = 1,
    .upnGoEnabled = 0,
    .upnGoArmTime = UPNGO_ARM_TIME_MIN,
    .upnGoAirTime = UPNGO_AIR_TIME_MIN,
    .upnGoThrottle = UPNGO_CLIMB_THROTTLE,
    .upnGoLinkQuality = 50
);

static upnGoState_e state;
static bool selected;
static bool recovering;
static bool takingOver;
static uint32_t recoveryStartedAt;
static uint32_t armedAt;
static float climbThrottle;
static bool selectorValid;
static bool selectorLearned;
static float liveSelector;
static float learnedSelector;
static float heldChannels[MAX_SUPPORTED_RC_CHANNEL_COUNT];

static bool parseUnsignedValues(const char *text, unsigned *values, unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        while (*text == ' ' || *text == '\t') {
            text++;
        }
        if (*text < '0' || *text > '9') {
            return false;
        }
        unsigned value = 0;
        do {
            value = value * 10 + (*text++ - '0');
            if (value > CHANNEL_RANGE_MAX) {
                return false;
            }
        } while (*text >= '0' && *text <= '9');
        if (*text && *text != ' ' && *text != '\t') {
            return false;
        }
        values[i] = value;
    }
    while (*text == ' ' || *text == '\t') {
        text++;
    }
    return !*text;
}

bool mltParseAux(const char *text, uint8_t *auxIndex)
{
    unsigned value;
    if (!parseUnsignedValues(text, &value, 1) || value >= MAX_AUX_CHANNEL_COUNT) {
        return false;
    }
    *auxIndex = value;
    return true;
}

bool mltParseRule(const char *text, unsigned *index, mltRule_t *rule)
{
    unsigned values[4];
    if (!parseUnsignedValues(text, values, 4)
        || values[0] >= MLT_RULE_COUNT || values[1] >= MAX_AUX_CHANNEL_COUNT
        || values[2] < CHANNEL_RANGE_MIN || values[3] < values[2]
        || (values[2] - CHANNEL_RANGE_MIN) % 25 || (values[3] - CHANNEL_RANGE_MIN) % 25) {
        return false;
    }
    *index = values[0];
    rule->auxChannelIndex = values[1];
    rule->range.startStep = CHANNEL_VALUE_TO_STEP(values[2]);
    rule->range.endStep = CHANNEL_VALUE_TO_STEP(values[3]);
    return true;
}

bool mltIsSelected(const float *raw, uint8_t count, uint16_t validMin, uint16_t validMax)
{
    if (operatorControlConfig()->mltLearnChannel) {
        const unsigned channel = NON_AUX_CHANNEL_COUNT + operatorControlConfig()->mltLearnChannel - 1;
        if (!raw || channel >= count || !(raw[channel] >= validMin && raw[channel] <= validMax)) {
            return false;
        }
        return !selectorLearned || fabsf(raw[channel] - learnedSelector) <= MLT_SELECTOR_TOLERANCE_US;
    }
    bool configured = false;
    for (unsigned i = 0; i < MLT_RULE_COUNT; i++) {
        const mltRule_t *rule = &operatorControlConfig()->rules[i];
        if (!IS_RANGE_USABLE(&rule->range)) {
            continue;
        }
        configured = true;
        const unsigned channel = NON_AUX_CHANNEL_COUNT + rule->auxChannelIndex;
        if (channel >= count || rule->range.endStep > MAX_MODE_RANGE_STEP) {
            continue;
        }
        const float value = raw[channel];
        // These comparisons also reject NaN.
        if (value >= validMin && value <= validMax
            && value >= MODE_STEP_TO_CHANNEL_VALUE(rule->range.startStep)
            && value < MODE_STEP_TO_CHANNEL_VALUE(rule->range.endStep)) {
            return true;
        }
    }
    // No rules means that MLT is disabled.
    return !configured;
}

void operatorControlInit(const float *initialChannels)
{
    memcpy(heldChannels, initialChannels, sizeof(heldChannels));
    state = operatorControlConfig()->upnGoEnabled ? UPNGO_WAITING : UPNGO_DISABLED;
    selectorValid = false;
    selectorLearned = false;
    selected = mltIsSelected(NULL, 0, 0, 0);
    recovering = false;
    takingOver = false;
    armedAt = 0;
    climbThrottle = 1000.0f;
}

bool operatorControlIsAutonomous(void)
{
    return state == UPNGO_ARM_REQUESTED || state == UPNGO_CLIMBING || state == UPNGO_LANDING;
}

bool operatorControlAllowsPilot(void)
{
    return selected && !operatorControlIsAutonomous();
}

bool operatorControlWantsArm(void)
{
    return state == UPNGO_ARM_REQUESTED;
}

bool operatorControlIsLanding(void)
{
    return state == UPNGO_LANDING;
}

bool operatorControlTakingOver(void)
{
    return takingOver;
}

upnGoState_e operatorControlState(void)
{
    return state;
}

void operatorControlUpdate(uint32_t nowMs, bool freshFrame, bool validSignal,
    const float *raw, uint8_t count, uint16_t validMin, uint16_t validMax, uint32_t recoveryMs,
    uint16_t linkQuality)
{
    takingOver = false;
    const bool goodQuality = linkQuality >= operatorControlConfig()->upnGoLinkQuality;
    if (!validSignal || !goodQuality) {
        recovering = false;
    }
    if (freshFrame) {
        const unsigned selectorChannel = NON_AUX_CHANNEL_COUNT + operatorControlConfig()->mltLearnChannel - 1;
        selectorValid = operatorControlConfig()->mltLearnChannel && validSignal
            && selectorChannel < count && raw[selectorChannel] >= validMin && raw[selectorChannel] <= validMax;
        if (selectorValid) {
            liveSelector = raw[selectorChannel];
        }
        selected = validSignal && mltIsSelected(raw, count, validMin, validMax);
        if (!selected) {
            recovering = false;
        } else {
            if (state == UPNGO_WAITING || state == UPNGO_ARM_REQUESTED) {
                // One addressed, valid packet cancels a launch that has not armed.
                state = UPNGO_FINISHED;
            } else if ((state == UPNGO_CLIMBING || state == UPNGO_LANDING) && goodQuality) {
                if (!recovering) {
                    recovering = true;
                    recoveryStartedAt = nowMs;
                } else if (cmp32(nowMs, recoveryStartedAt) >= (int32_t)MAX(recoveryMs, 100U)) {
                    state = UPNGO_FINISHED;
                    takingOver = true;
                    if (selectorValid && !selectorLearned) {
                        learnedSelector = liveSelector;
                        selectorLearned = true;
                    }
                }
            }
        }
    }

    const uint32_t bootDelay = operatorControlConfig()->upnGoArmTime * 1000U;
    const uint32_t airTime = operatorControlConfig()->upnGoAirTime * 1000U;
    if (state == UPNGO_WAITING && cmp32(nowMs, bootDelay) >= 0) {
        state = UPNGO_ARM_REQUESTED;
    } else if (state == UPNGO_CLIMBING && cmp32(nowMs, armedAt) >= (int32_t)airTime) {
        state = UPNGO_LANDING;
    }
    if (state == UPNGO_CLIMBING) {
        const int32_t elapsed = constrain(cmp32(nowMs, armedAt), 0, UPNGO_THROTTLE_RAMP_MS);
        climbThrottle = 1000.0f + (operatorControlConfig()->upnGoThrottle - 1000.0f)
            * elapsed / UPNGO_THROTTLE_RAMP_MS;
    }
}

void operatorControlApply(float *channels, bool validSignal)
{
    if (operatorControlIsAutonomous()) {
        for (unsigned i = 0; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++) {
            channels[i] = rcUsToNorm(i < NON_AUX_CHANNEL_COUNT ? 1500 : 1000);
        }
        const float throttle = state == UPNGO_ARM_REQUESTED ? 1000.0f
            : state == UPNGO_LANDING ? UPNGO_LAND_THROTTLE : climbThrottle;
        channels[THROTTLE] = rcUsToNorm(throttle);
    } else if (validSignal) {
        if (selected) {
            memcpy(heldChannels, channels, sizeof(heldChannels));
        } else {
            const unsigned selectorChannel = NON_AUX_CHANNEL_COUNT + operatorControlConfig()->mltLearnChannel - 1;
            const float selector = selectorChannel < MAX_SUPPORTED_RC_CHANNEL_COUNT ? channels[selectorChannel] : 0;
            memcpy(channels, heldChannels, sizeof(heldChannels));
            if (operatorControlConfig()->mltLearnChannel && selectorChannel < MAX_SUPPORTED_RC_CHANNEL_COUNT) {
                channels[selectorChannel] = selector;
            }
        }
    }
    // Real link loss keeps the receiver's Stage 1 fallback values.
}

void operatorControlOnArmed(uint32_t nowMs)
{
    if (state != UPNGO_ARM_REQUESTED && selectorValid && !selectorLearned) {
        learnedSelector = liveSelector;
        selectorLearned = true;
    }
    if (state == UPNGO_ARM_REQUESTED) {
        armedAt = nowMs;
        climbThrottle = 1000.0f;
        state = UPNGO_CLIMBING;
        recovering = false;
    } else if (state == UPNGO_WAITING) {
        state = UPNGO_FINISHED;
    }
}

void operatorControlOnDisarm(void)
{
    if (operatorControlIsAutonomous()) {
        state = UPNGO_FINISHED;
        recovering = false;
    }
}

bool operatorControlKeepStage1(bool forceStage2)
{
    return state == UPNGO_ARM_REQUESTED || state == UPNGO_CLIMBING
        || (operatorControlConfig()->stage1Forever && !forceStage2);
}

#endif // ENABLE_OPERATOR_CONTROL
