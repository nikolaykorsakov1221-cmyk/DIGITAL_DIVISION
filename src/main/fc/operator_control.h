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

#include <stdbool.h>
#include <stdint.h>

#include "fc/rc_modes.h"
#include "pg/pg.h"

#define MLT_RULE_COUNT 8
#define MLT_SELECTOR_TOLERANCE_US 25.0f
#define UPNGO_CLIMB_THROTTLE 1650
#define UPNGO_LAND_THROTTLE 1550
#define UPNGO_ARM_TIME_MIN 30
#define UPNGO_ARM_TIME_MAX 600
#define UPNGO_AIR_TIME_MIN 60
#define UPNGO_AIR_TIME_MAX 600
#define UPNGO_THROTTLE_MIN 999
#define UPNGO_THROTTLE_MAX 2000
#define UPNGO_THROTTLE_RAMP_MS 1500U
#define UPNGO_LQ_MIN 40
#define UPNGO_LQ_MAX 100

typedef struct mltRule_s {
    uint8_t auxChannelIndex;
    channelRange_t range;
} mltRule_t;

typedef struct operatorControlConfig_s {
    mltRule_t rules[MLT_RULE_COUNT];
    uint8_t stage1Forever;
    uint8_t upnGoEnabled;
    uint16_t upnGoArmTime;
    uint16_t upnGoAirTime;
    uint16_t upnGoThrottle;
    uint8_t upnGoLinkQuality;
    uint8_t mltLearnChannel; // Zero disables learning; otherwise AUX index + 1.
} operatorControlConfig_t;

PG_DECLARE(operatorControlConfig_t, operatorControlConfig);

typedef enum {
    UPNGO_DISABLED,
    UPNGO_WAITING,
    UPNGO_ARM_REQUESTED,
    UPNGO_CLIMBING,
    UPNGO_LANDING,
    UPNGO_FINISHED
} upnGoState_e;

bool mltIsSelected(const float *raw, uint8_t count, uint16_t validMin, uint16_t validMax);
bool mltParseRule(const char *text, unsigned *index, mltRule_t *rule);
bool mltParseAux(const char *text, uint8_t *auxIndex);
void operatorControlInit(const float *initialChannels);
void operatorControlUpdate(uint32_t nowMs, bool freshFrame, bool validSignal,
    const float *raw, uint8_t count, uint16_t validMin, uint16_t validMax, uint32_t recoveryMs,
    uint16_t linkQuality);
void operatorControlApply(float *channels, bool validSignal);
void operatorControlOnArmed(uint32_t nowMs);
void operatorControlOnDisarm(void);
bool operatorControlAllowsPilot(void);
bool operatorControlWantsArm(void);
bool operatorControlIsAutonomous(void);
bool operatorControlIsLanding(void);
bool operatorControlTakingOver(void);
bool operatorControlKeepStage1(bool forceStage2);
upnGoState_e operatorControlState(void);
