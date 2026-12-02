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
 * stream_loss_land.c - Land with the high-level commander when a stream of position setpoints stops (Lorite fork,
 * 2026-12-02, lorite_ros2_humble_phd #179).
 *
 * Without it, a stream that stops (the radio link is lost, the host script or crazyflie_server dies) leaves the last
 * streamed setpoint in the commander with the streamed priority. A high-level land() sent afterwards is planned but
 * never flown, because its setpoints have the lower priority. The supervisor then levels the drone out after
 * COMMANDER_WDT_TIMEOUT_STABILIZE (0.5 s, x and y no longer controlled) and stops the motors after
 * COMMANDER_WDT_TIMEOUT_SHUTDOWN (2 s): the drone falls.
 *
 * With it, once the last streamed setpoint is older than streamloss.lossMs (default 400 ms, before the level-out),
 * the commander's priority is relaxed and the high-level commander lands from the current state estimate at
 * streamloss.landVel. The landing's setpoints are fresh, so the supervisor's watchdog never fires, and the planner
 * stops the motors when the landing ends. Only a stream of absolute position setpoints (cmdFullState, cmdPosition,
 * the crazyswarm2 teleop node) triggers it: the drone was under position control, so its estimate is good enough to
 * land on. Attitude and velocity streams keep the supervisor's behavior.
 *
 * Streamed setpoints stay refused after the landing until the host sends notifySetpointsStop or a high-level takeoff.
 * A host that lost the link does not know that the drone landed and may still stream its route when the link
 * returns: clearing at touchdown would make the landed drone take off again (the failure of 2026-07-31, when a
 * landed drone resumed a goTo route).
 */
#include "stream_loss_land.h"

#include "commander.h"
#include "crtp_commander_high_level.h"
#include "debug.h"
#include "log.h"
#include "param.h"
#include "supervisor.h"

#include "FreeRTOS.h"

#define STREAM_LOSS_LAND_HEIGHT_M 0.05f

static uint8_t enabled = 1;
static uint16_t lossMs = 400;
static float landVelocity = 0.25f;

static bool active = false;
static uint16_t count = 0;

static bool isAbsolutePosition(const setpoint_t *setpoint) {
  return setpoint->mode.x == modeAbs && setpoint->mode.y == modeAbs && setpoint->mode.z == modeAbs;
}

bool streamLossLandShouldTrigger(bool isEnabled, bool isFlying, bool alreadyActive, int activePriority,
                                 const setpoint_t *setpoint, uint32_t nowTick, uint32_t lossTicks) {
  if (!isEnabled || !isFlying || alreadyActive) {
    return false;
  }
  if (activePriority != COMMANDER_PRIORITY_CRTP || !isAbsolutePosition(setpoint)) {
    return false;
  }
  return (uint32_t)(nowTick - setpoint->timestamp) > lossTicks;
}

void streamLossLandUpdate(const setpoint_t *setpoint, uint32_t nowTick) {
  if (!streamLossLandShouldTrigger(enabled != 0, supervisorIsFlying(), active, commanderGetActivePriority(), setpoint, nowTick,
                                   M2T(lossMs))) {
    return;
  }
  active = true;
  count++;
  // Relax first: it tells the high-level commander the current state, which the landing then starts from.
  commanderRelaxPriority();
  const int result = crtpCommanderHighLevelLandWithVelocity(STREAM_LOSS_LAND_HEIGHT_M, landVelocity, false);
  DEBUG_PRINT("Stream of position setpoints lost for %u ms: landing (%d)\n",
              (unsigned)(nowTick - setpoint->timestamp), result);
}

bool streamLossLandIsActive(void) {
  return active;
}

void streamLossLandClear(void) {
  active = false;
}

/**
 * Land with the high-level commander when a stream of position setpoints stops (Lorite fork).
 */
PARAM_GROUP_START(streamloss)
/**
 * @brief Nonzero to land when the stream stops, 0 for the supervisor's level-out and motor stop (default 1)
 */
PARAM_ADD(PARAM_UINT8, enable, &enabled)
/**
 * @brief Age of the last streamed position setpoint that starts the landing, ms (default 400, under the 500 ms level-out)
 */
PARAM_ADD(PARAM_UINT16, lossMs, &lossMs)
/**
 * @brief Descent velocity of that landing, m/s (default 0.25)
 */
PARAM_ADD(PARAM_FLOAT, landVel, &landVelocity)
PARAM_GROUP_STOP(streamloss)

/**
 * Land with the high-level commander when a stream of position setpoints stops (Lorite fork).
 */
LOG_GROUP_START(streamloss)
/**
 * @brief 1 from the hand-over to the landing until the host sends notifySetpointsStop or a takeoff
 */
LOG_ADD(LOG_UINT8, active, &active)
/**
 * @brief Number of such landings since boot
 */
LOG_ADD(LOG_UINT16, count, &count)
LOG_GROUP_STOP(streamloss)
