/**
 * ,---------,       ____  _ __
 * |  ,-^-,  |      / __ )(_) /_______________ _____  ___
 * | (  O  ) |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * | / ,--´  |    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *    +------`   /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * stream_loss_land.h - Land with the high-level commander when a stream of position setpoints stops (Lorite fork).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "stabilizer_types.h"

/**
 * True when a stale stream of position setpoints should be handed to a high-level landing: the feature is enabled,
 * the drone flies, no such landing runs yet, the streamed (CRTP) priority holds the commander, the last setpoint
 * controlled x, y and z as absolute positions, and it is older than lossTicks. Pure, for the unit tests.
 */
bool streamLossLandShouldTrigger(bool enabled, bool isFlying, bool alreadyActive, int activePriority,
                                 const setpoint_t *setpoint, uint32_t nowTick, uint32_t lossTicks);

/** Called by the stabilizer loop after commanderGetSetpoint(), with the setpoint it got. */
void streamLossLandUpdate(const setpoint_t *setpoint, uint32_t nowTick);

/** True from the hand-over until the supervisor no longer sees the drone flying. commanderSetSetpoint() drops
 * streamed (CRTP) setpoints meanwhile, so a link that comes back cannot pull the landing drone up again. */
bool streamLossLandIsActive(void);
