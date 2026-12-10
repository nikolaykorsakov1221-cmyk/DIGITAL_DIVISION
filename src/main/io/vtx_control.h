/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#include "pg/pg.h"
#include "fc/rc_modes.h"

#define VTX_LEGACY_ACTIVATION_CONDITION_COUNT 10
#ifndef MAX_CHANNEL_ACTIVATION_CONDITION_COUNT
#if ENABLE_OPERATOR_CONTROL
#define MAX_CHANNEL_ACTIVATION_CONDITION_COUNT  40
#else
#define MAX_CHANNEL_ACTIVATION_CONDITION_COUNT  VTX_LEGACY_ACTIVATION_CONDITION_COUNT
#endif // ENABLE_OPERATOR_CONTROL
#endif

STATIC_ASSERT(MAX_CHANNEL_ACTIVATION_CONDITION_COUNT <= 99, "MAX_CHANNEL_ACTIVATION_CONDITION_COUNT must be <= 99");
#if ENABLE_OPERATOR_CONTROL
STATIC_ASSERT(MAX_CHANNEL_ACTIVATION_CONDITION_COUNT > VTX_LEGACY_ACTIVATION_CONDITION_COUNT, "DD VTX rules must extend the legacy configuration");
#endif // ENABLE_OPERATOR_CONTROL

typedef struct vtxChannelActivationCondition_s {
    uint8_t auxChannelIndex;
    uint8_t band;
    uint8_t channel;
    uint8_t power;
    channelRange_t range;
} vtxChannelActivationCondition_t;

typedef struct vtxConfig_s {
#if ENABLE_OPERATOR_CONTROL
    // Keep the original rules and halfDuplex at their saved offsets.
    vtxChannelActivationCondition_t vtxChannelActivationConditions[VTX_LEGACY_ACTIVATION_CONDITION_COUNT];
#else
    vtxChannelActivationCondition_t vtxChannelActivationConditions[MAX_CHANNEL_ACTIVATION_CONDITION_COUNT];
#endif // ENABLE_OPERATOR_CONTROL
    uint8_t halfDuplex;
#if ENABLE_OPERATOR_CONTROL
    vtxChannelActivationCondition_t extraActivationConditions[MAX_CHANNEL_ACTIVATION_CONDITION_COUNT - VTX_LEGACY_ACTIVATION_CONDITION_COUNT];
#endif // ENABLE_OPERATOR_CONTROL
} vtxConfig_t;

PG_DECLARE(vtxConfig_t, vtxConfig);

static inline const vtxChannelActivationCondition_t *vtxActivationCondition(const vtxConfig_t *config, unsigned index)
{
#if ENABLE_OPERATOR_CONTROL
    if (index >= VTX_LEGACY_ACTIVATION_CONDITION_COUNT) {
        return &config->extraActivationConditions[index - VTX_LEGACY_ACTIVATION_CONDITION_COUNT];
    }
#endif // ENABLE_OPERATOR_CONTROL
    return &config->vtxChannelActivationConditions[index];
}

static inline vtxChannelActivationCondition_t *vtxActivationConditionMutable(vtxConfig_t *config, unsigned index)
{
#if ENABLE_OPERATOR_CONTROL
    if (index >= VTX_LEGACY_ACTIVATION_CONDITION_COUNT) {
        return &config->extraActivationConditions[index - VTX_LEGACY_ACTIVATION_CONDITION_COUNT];
    }
#endif // ENABLE_OPERATOR_CONTROL
    return &config->vtxChannelActivationConditions[index];
}

void vtxControlInit(void);
void vtxControlInputPoll(void);

void vtxIncrementBand(void);
void vtxDecrementBand(void);
void vtxIncrementChannel(void);
void vtxDecrementChannel(void);

void vtxCyclePower(const uint8_t powerStep);
void vtxCycleBandOrChannel(const uint8_t bandStep, const uint8_t channelStep);

void vtxUpdateActivatedChannel(void);

void handleVTXControlButton(void);
