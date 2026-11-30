/**
 * ,---------,       ____  _ __
 * |  ,-^-,  |      / __ )(_) /_______________ _____  ___
 * | (  O  ) |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * | / ,--'  |    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *    +------`   /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2021 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 */

#include "mm_tof.h"
#include "log.h"
#include "param.h"

// Downward range gate (Lorite #127). Disabled by default: with enable = 0 the
// update below is the stock flat-floor model, line for line.
#define TOF_GATE_DEFAULT_PARAMS_INIT { \
  .enable = 0,                         \
  .flowUseTerrain = 1,                 \
  .stepSamples = 4,                    \
  .maxHoldSamples = 20,                \
  .allowHoles = 0,                     \
  .kSigma = 5.0f,                      \
  .minGate = 0.05f,                    \
  .stepTol = 0.04f,                    \
  .snapTol = 0.05f,                    \
  .minStdDev = 0.01f,                  \
}

static tofGateParams_t gateParams = TOF_GATE_DEFAULT_PARAMS_INIT;

// Log mirrors of the gate state (the core data is not addressable from here at compile time)
static float logTerrainZ;
static float logInnovation;
static float logGate;
static uint32_t logRejected;
static uint32_t logSteps;
static uint16_t logHold;

void kalmanCoreTofGateDefaultParams(tofGateParams_t* params)
{
  *params = (tofGateParams_t)TOF_GATE_DEFAULT_PARAMS_INIT;
}

tofGateParams_t* kalmanCoreTofGateParams(void)
{
  return &gateParams;
}

float kalmanCoreTofSurfaceDistanceZ(const kalmanCoreData_t* this)
{
  if (gateParams.enable && gateParams.flowUseTerrain) {
    return this->S[KC_STATE_Z] - this->tofGate.terrainZ;
  }
  return this->S[KC_STATE_Z];
}

static void resetRun(kalmanCoreTofGate_t* gate)
{
  gate->runSum = 0.0f;
  gate->runMin = 0.0f;
  gate->runMax = 0.0f;
  gate->runCount = 0;
}

static void addToRun(kalmanCoreTofGate_t* gate, const float surfaceZ)
{
  if (gate->runCount == 0) {
    gate->runMin = surfaceZ;
    gate->runMax = surfaceZ;
  } else {
    gate->runMin = fminf(gate->runMin, surfaceZ);
    gate->runMax = fmaxf(gate->runMax, surfaceZ);
  }
  gate->runSum += surfaceZ;
  gate->runCount++;
}

static void moveTerrain(kalmanCoreData_t* this, float terrainZ, const float measuredDistance, const float cosAngle)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;

  // Back on the floor: snap to it, so that the errors of the steps do not add up.
  // A real edge reaches the range as a ramp of 0.1 to 0.5 s (the cone sweeps over it,
  // bench 2026-11-30). The filter takes the start of each ramp as a climb or a descent,
  // with a vertical velocity that it keeps integrating while the gate rejects the rest.
  // So the surface that a step implies is off: leaving a 0.25 m box it read 0.06 to
  // 0.14 m instead of the floor. The floor is the one surface of known height, so this
  // step is the floor when the implied surface is nearer to the floor than to the old
  // surface, or below the floor, or when the range itself (which the height estimate
  // cannot spoil) grew by more than half of the old surface height since the step onto
  // that surface, whose confirming sample had a settled range.
  const float distanceZ = measuredDistance * cosAngle;
  const float oldTerrainZ = gate->terrainZ;
  const bool nearFloor = fabsf(terrainZ) < gateParams.snapTol;
  const bool belowFloor = terrainZ < 0.0f && !gateParams.allowHoles;
  const bool nearerFloorThanOld = fabsf(terrainZ) < fabsf(terrainZ - oldTerrainZ);
  const bool rangeLeftTheSurface = oldTerrainZ != 0.0f &&
    (distanceZ - gate->surfaceDistanceZ) * oldTerrainZ > 0.5f * oldTerrainZ * oldTerrainZ;
  if (nearFloor || belowFloor || nearerFloorThanOld || rangeLeftTheSurface) {
    terrainZ = 0.0f;
    // Over the floor the range is the height: re-anchor the height to it, which removes
    // what the filter took from the edges. Only the height changes, not the velocity or
    // the covariance, because the error is an offset left by the edges.
    this->S[KC_STATE_Z] = distanceZ;
    this->isUpdated = true;
  }
  gate->terrainZ = terrainZ;
  gate->surfaceDistanceZ = distanceZ;
  gate->steps++;
  gate->holdCount = 0;
  resetRun(gate);
}

static void updateMirrors(const kalmanCoreTofGate_t* gate)
{
  logTerrainZ = gate->terrainZ;
  logInnovation = gate->lastInnovation;
  logGate = gate->lastGate;
  logRejected = gate->rejected;
  logSteps = gate->steps;
  logHold = gate->holdCount;
}

static void updateGated(kalmanCoreData_t* this, arm_matrix_instance_f32* H, const float hz, const float cosAngle, const tofMeasurement_t* tof)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;
  const float measuredDistance = tof->distance;
  const float predictedDistance = (this->S[KC_STATE_Z] - gate->terrainZ) / cosAngle;
  const float innovation = measuredDistance - predictedDistance;
  const float stdDev = fmaxf(tof->stdDev, gateParams.minStdDev);

  // Innovation standard deviation, as in kalmanCoreScalarUpdate() (H has only the z element)
  const float innovationVar = hz * hz * this->P[KC_STATE_Z][KC_STATE_Z] + stdDev * stdDev;
  float gateWidth = gateParams.kSigma * sqrtf(innovationVar);
  if (gateWidth < gateParams.minGate) {
    gateWidth = gateParams.minGate;
  }
  gate->lastInnovation = innovation;
  gate->lastGate = gateWidth;

  if (fabsf(innovation) <= gateWidth) {
    resetRun(gate);
    gate->holdCount = 0;
    kalmanCoreScalarUpdate(this, H, innovation, stdDev);
    return;
  }

  // Rejected. The surface height that this sample implies, given the predicted drone height.
  gate->rejected++;
  gate->holdCount++;
  const float surfaceZ = this->S[KC_STATE_Z] - measuredDistance * cosAngle;

  // A sample that does not agree with the current run starts a new run
  if (gate->runCount > 0) {
    const float lo = fminf(gate->runMin, surfaceZ);
    const float hi = fmaxf(gate->runMax, surfaceZ);
    if (hi - lo > gateParams.stepTol) {
      resetRun(gate);
    }
  }
  addToRun(gate, surfaceZ);

  const bool confirmed = gate->runCount >= gateParams.stepSamples;
  const bool timedOut = gateParams.maxHoldSamples > 0 && gate->holdCount >= gateParams.maxHoldSamples;
  if (confirmed || timedOut) {
    // The step is in the terrain, not in the drone height: move the offset, then fuse this sample against it
    moveTerrain(this, gate->runSum / gate->runCount, measuredDistance, cosAngle);
    const float newInnovation = measuredDistance - (this->S[KC_STATE_Z] - gate->terrainZ) / cosAngle;
    gate->lastInnovation = newInnovation;
    kalmanCoreScalarUpdate(this, H, newInnovation, stdDev);
  }
}


void kalmanCoreUpdateWithTof(kalmanCoreData_t* this, tofMeasurement_t *tof)
{
  // Updates the filter with a measured distance in the zb direction using the
  float h[KC_STATE_DIM] = {0};
  arm_matrix_instance_f32 H = {1, KC_STATE_DIM, h};

  // Only update the filter if the measurement is reliable (\hat{h} -> infty when R[2][2] -> 0)
  if (fabs(this->R[2][2]) > 0.1 && this->R[2][2] > 0){
    float angle = fabsf(acosf(this->R[2][2])) - DEG_TO_RAD * (15.0f / 2.0f);
    if (angle < 0.0f) {
      angle = 0.0f;
    }
    const float cosAngle = cosf(angle);

    /*
    The sensor model (Pg.95-96, https://lup.lub.lu.se/student-papers/search/publication/8905295)
    
    h = z/((R*z_b).z_b) = z/cos(alpha)
    
    Here,
    h (Measured variable)[m] = Distance given by TOF sensor. This is the closest point from any surface to the sensor in the measurement cone
    z (Estimated variable)[m] = THe actual elevation of the crazyflie
    z_b = Basis vector in z direction of body coordinate system
    R = Rotation matrix made from ZYX Tait-Bryan angles. Assumed to be stationary
    alpha = angle between [line made by measured point <---> sensor] and [the intertial z-axis] 
    */

    h[KC_STATE_Z] = 1 / cosAngle; // This just acts like a gain for the sensor model. Further updates are done in the scalar update function below

    if (gateParams.enable) {
      updateGated(this, &H, h[KC_STATE_Z], cosAngle, tof);
    } else {
      // Stock flat-floor model. Clear any gate state left from an earlier enable.
      kalmanCoreTofGate_t* gate = &this->tofGate;
      gate->terrainZ = 0.0f;
      gate->holdCount = 0;
      resetRun(gate);

      float predictedDistance = this->S[KC_STATE_Z] / cosAngle;
      float measuredDistance = tof->distance; // [m]
      gate->lastInnovation = measuredDistance - predictedDistance;
      gate->lastGate = 0.0f;

      // Scalar update
      kalmanCoreScalarUpdate(this, &H, measuredDistance-predictedDistance, tof->stdDev);
    }
    updateMirrors(&this->tofGate);
  }
}

/**
 * Downward range gate (Lorite #127). The terrain offset is the height of the
 * surface under the drone above the flat floor. All values are 0 while the
 * gate is disabled.
 */
LOG_GROUP_START(tofGate)
/**
 * @brief Height of the surface under the drone above the floor [m]
 */
  LOG_ADD(LOG_FLOAT, terrainZ, &logTerrainZ)
/**
 * @brief Innovation of the last range sample, measured minus predicted distance [m]
 */
  LOG_ADD(LOG_FLOAT, innov, &logInnovation)
/**
 * @brief Gate half-width of the last range sample [m] (0 while disabled)
 */
  LOG_ADD(LOG_FLOAT, gate, &logGate)
/**
 * @brief Range samples rejected since the last estimator reset
 */
  LOG_ADD(LOG_UINT32, rejected, &logRejected)
/**
 * @brief Changes of the terrain offset since the last estimator reset
 */
  LOG_ADD(LOG_UINT32, steps, &logSteps)
/**
 * @brief Consecutive rejected samples right now
 */
  LOG_ADD(LOG_UINT16, hold, &logHold)
LOG_GROUP_STOP(tofGate)

/**
 * Downward range gate (Lorite #127). With enable = 0 (default) the range update
 * is the stock flat-floor model, so stock and gated fly from the same build.
 */
PARAM_GROUP_START(tofGate)
/**
 * @brief Nonzero to gate the downward range and track a terrain offset (default: 0, the stock model)
 */
  PARAM_ADD(PARAM_UINT8, enable, &gateParams.enable)
/**
 * @brief Nonzero to scale the flow with the distance to the surface, z minus the terrain offset (default: 1, only while enabled)
 */
  PARAM_ADD(PARAM_UINT8, flowUseT, &gateParams.flowUseTerrain)
/**
 * @brief Consecutive rejected samples that must agree before the terrain offset moves (default: 4, 0.1 s at 40 Hz)
 */
  PARAM_ADD(PARAM_UINT8, stepN, &gateParams.stepSamples)
/**
 * @brief Consecutive rejected samples after which the offset re-bases on the current run, 0 never (default: 20, 0.5 s)
 */
  PARAM_ADD(PARAM_UINT8, maxHold, &gateParams.maxHoldSamples)
/**
 * @brief Nonzero to allow surfaces below the floor, 0 snaps them to the floor (default: 0)
 */
  PARAM_ADD(PARAM_UINT8, holes, &gateParams.allowHoles)
/**
 * @brief Gate half-width in innovation standard deviations (default: 5)
 */
  PARAM_ADD(PARAM_FLOAT, kSigma, &gateParams.kSigma)
/**
 * @brief Smallest gate half-width [m] (default: 0.05)
 */
  PARAM_ADD(PARAM_FLOAT, minGate, &gateParams.minGate)
/**
 * @brief Largest spread of the surface heights within one step [m] (default: 0.04)
 */
  PARAM_ADD(PARAM_FLOAT, stepTol, &gateParams.stepTol)
/**
 * @brief An offset closer than this to the floor snaps to 0 [m] (default: 0.05)
 */
  PARAM_ADD(PARAM_FLOAT, snapTol, &gateParams.snapTol)
/**
 * @brief Floor of the range standard deviation while the gate is enabled [m] (default: 0.01, the driver states 2.5 mm)
 */
  PARAM_ADD(PARAM_FLOAT, minStd, &gateParams.minStdDev)
PARAM_GROUP_STOP(tofGate)
