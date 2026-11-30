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

// Downward range gate (Lorite #127). Disabled by default: with enable = 0 the update below
// is the stock flat-floor model, line for line.
//
// The problem. The stock model takes the range as the height above a flat floor, so an
// obstacle under the drone reads as a drop in height. A per-sample innovation gate does not
// stop this: a real edge reaches the range as a ramp of 0.1 to 0.5 s while the range cone
// crosses it, and a single sample of the ramp is no larger than the noise, so the start of
// every ramp leaks into the height (and the vertical velocity) before any gate can trigger.
//
// The window test. The gate keeps the corrections that the last fused samples made to the
// height and the vertical velocity. Taking them back gives the height that the filter would
// predict without them, from the IMU, and with it the surface that the current range
// implies. Over a flat surface this surface stays within the noise. After the start of an
// edge it moves by the size of the edge. The filter has no accelerometer bias state, so over
// a flat surface the range keeps correcting the drift of the IMU at a steady rate. The gate
// learns these steady rates from samples away from edges and holds, and takes back only the
// part of each correction above them.
//
// The hold. When the implied surface (or the plain innovation) is off by more than the gate
// width, the gate takes back the corrections since the start of the edge and holds the
// range: the filter runs on the IMU, with the steady corrections standing in for the range.
// When the held samples agree on a surface, the gate decides. A surface that differs from the
// current one by more than the gate width is a step of the terrain offset. Otherwise the
// range came back (an outlier) and the velocity corrections are given back. The floor is the
// one surface of known height, so a decision for the floor re-anchors the height to the range.
// A hold that does not settle times out and falls back to the stock model. The corrections that
// the filter makes while it converges (the first second, and the second after a timeout) never
// enter the window: they are not the start of an edge.
//
// The safety limits. A false step (the IMU and the range disagree, and the gate takes the
// disagreement for an edge) leaves a terrain offset over the floor, and the drone then flies
// that much lower than its setpoint, until an edge corrects it. Two limits bound this: a
// surface further than maxTerrain from the floor is not accepted, and an offset kept for longer
// than maxTerrainMs since it left the floor is dropped. Both fall back to the stock model. Over
// the floor this removes the false offset. Over a real obstacle it is the stock behavior: the
// drone climbs by the height of the obstacle. The defaults cover floor clutter up to 0.4 m (at a
// flight height of 1 m a false offset then leaves the drone at least 0.6 m above the floor) and
// a crossing of a 1 m obstacle at 0.3 m/s (about 3.5 s).
#define TOF_GATE_DEFAULT_PARAMS_INIT { \
  .enable = 0,                         \
  .flowUseTerrain = 1,                 \
  .stepSamples = 4,                    \
  .maxHoldMs = 1000,                   \
  .allowHoles = 0,                     \
  .windowMs = 400,                     \
  .kSigma = 5.0f,                      \
  .minGate = 0.05f,                    \
  .stepTol = 0.02f,                    \
  .snapTol = 0.05f,                    \
  .minStdDev = 0.01f,                  \
  .maxTerrain = 0.4f,                  \
  .maxTerrainMs = 5000,                \
}

// [s] Time constant of the steady rates. An accelerometer bias is constant over a flight,
// and motion that the IMU misses averages out over seconds.
#define TOF_GATE_RATE_TAU 4.0f
// [s] The steady rates are used once this much fused time is behind them, before they are 0
#define TOF_GATE_RATE_MIN_TIME 1.0f
// The steady rates are bounded by what a calibrated IMU can cause: about 0.03 g of
// accelerometer bias, and the vertical velocity error that it leaves in the filter
#define TOF_GATE_MAX_RATE_DZ 0.2f  // [m/s]
#define TOF_GATE_MAX_RATE_DVZ 0.3f // [m/s^2]
// [ms] After a hold (or the first range sample) the filter takes about a second to correct
// what the hold left, so its corrections are not steady before
#define TOF_GATE_RECOVERY_MS 1000
// [ms] A larger gap between two range samples is not a known interval
#define TOF_GATE_MAX_DT_MS 200

static tofGateParams_t gateParams = TOF_GATE_DEFAULT_PARAMS_INIT;


// Log mirrors of the gate state (the core data is not addressable from here at compile time)
static float logTerrainZ;
static float logInnovation;
static float logGate;
static float logWindow;
static uint32_t logRejected;
static uint32_t logSteps;
static uint16_t logHold;
static uint32_t logLimits;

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

static float verticalVelocity(const kalmanCoreData_t* this)
{
  // The velocity state is in the body frame
  return this->R[2][0] * this->S[KC_STATE_PX] + this->R[2][1] * this->S[KC_STATE_PY] + this->R[2][2] * this->S[KC_STATE_PZ];
}

// Adds dvz to the vertical velocity (world frame), through the body frame velocity state
static void addVerticalVelocity(kalmanCoreData_t* this, const float dvz)
{
  this->S[KC_STATE_PX] += this->R[2][0] * dvz;
  this->S[KC_STATE_PY] += this->R[2][1] * dvz;
  this->S[KC_STATE_PZ] += this->R[2][2] * dvz;
}

static float secondsBetween(const uint32_t fromMs, const uint32_t toMs)
{
  return (float)(int32_t)(toMs - fromMs) * 0.001f;
}

static float clampAbs(const float value, const float limit)
{
  return fminf(fmaxf(value, -limit), limit);
}

// Index of the i-th newest sample of the history, i = 1 for the newest
static int historyIndex(const kalmanCoreTofGate_t* gate, const int i)
{
  return (gate->historyHead + KC_TOF_GATE_HISTORY - i) % KC_TOF_GATE_HISTORY;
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

// Ends the window and any hold: a decision, a timeout, or a reset
static void endWindow(kalmanCoreTofGate_t* gate, const uint32_t nowMs)
{
  gate->lastHoldEndMs = nowMs;
  gate->windowCount = 0;
  gate->holdCount = 0;
  gate->rollbackDvz = 0.0f;
  resetRun(gate);
}

static void clearGate(kalmanCoreTofGate_t* gate, const uint32_t nowMs)
{
  gate->historyHead = 0;
  gate->historyCount = 0;
  gate->afterTimeout = false;
  endWindow(gate, nowMs);
}

// Takes the samples that left the window into the steady rates: a running mean at first,
// then a low pass with the time constant TOF_GATE_RATE_TAU. A sample in the window may still
// be the start of an edge, and a sample soon after a hold shows the filter correcting what
// the hold left, so neither shows the steady corrections.
static void updateSteadyRates(kalmanCoreTofGate_t* gate, const uint32_t nowMs)
{
  for (int i = gate->historyCount; i >= 1; i--) {
    kalmanCoreTofGateSample_t* sample = &gate->history[historyIndex(gate, i)];
    if (sample->absorbed || (uint32_t)(nowMs - sample->timestamp) <= gateParams.windowMs) {
      continue;
    }
    sample->absorbed = true;
    if (!sample->steady || sample->dtMs == 0) {
      continue;
    }
    const float dt = sample->dtMs * 0.001f;
    gate->rateTime = fminf(gate->rateTime + dt, TOF_GATE_RATE_TAU);
    const float weight = dt / gate->rateTime;
    gate->rateDz = clampAbs(gate->rateDz + weight * (sample->dz / dt - gate->rateDz), TOF_GATE_MAX_RATE_DZ);
    gate->rateDvz = clampAbs(gate->rateDvz + weight * (sample->dvz / dt - gate->rateDvz), TOF_GATE_MAX_RATE_DVZ);
  }
}

static void steadyRates(const kalmanCoreTofGate_t* gate, float* rateDz, float* rateDvz)
{
  const bool known = gate->rateTime >= TOF_GATE_RATE_MIN_TIME;
  *rateDz = known ? gate->rateDz : 0.0f;
  *rateDvz = known ? gate->rateDvz : 0.0f;
}

// The window test. For each fused sample j of the window, the surface that the current sample
// implies when the corrections of j and of the later samples are taken back, minus terrainZ.
// Only the part of each correction above the steady rates is taken back, so the height is the
// prediction from just before j, with the steady corrections kept. Without an edge these
// deviations are noise. After an edge that started at sample e, they are the full change for
// every j up to e, and less after e, where the filter had already taken part of the ramp. The
// reference is the newest sample that sees the whole change within the range noise: the start
// of the edge. Its corrections are the rollback, and referenceCount is the number of samples
// from the newest to the reference. The current sample is a candidate too, with nothing to
// take back.
static float windowTest(const kalmanCoreTofGate_t* gate, const float deviationNow, const float noise, const uint32_t nowMs,
                        float* rollbackDz, float* rollbackDvz, int* referenceCount)
{
  float rateDz;
  float rateDvz;
  steadyRates(gate, &rateDz, &rateDvz);

  float deviation[KC_TOF_GATE_HISTORY + 1];
  float dz[KC_TOF_GATE_HISTORY + 1];
  float dvz[KC_TOF_GATE_HISTORY + 1];
  deviation[0] = deviationNow;
  dz[0] = 0.0f;
  dvz[0] = 0.0f;

  int count = 1;
  float largest = fabsf(deviationNow);
  for (int i = 1; i <= gate->windowCount; i++) {
    const kalmanCoreTofGateSample_t* sample = &gate->history[historyIndex(gate, i)];
    if ((uint32_t)(nowMs - sample->timestamp) > gateParams.windowMs) {
      break;
    }
    const float dt = sample->dtMs * 0.001f;
    const float excessDz = sample->dz - rateDz * dt;
    const float excessDvz = sample->dvz - rateDvz * dt;
    // A velocity correction has moved the height since it was made
    dz[count] = dz[count - 1] + excessDz + excessDvz * secondsBetween(sample->timestamp, nowMs);
    dvz[count] = dvz[count - 1] + excessDvz;
    deviation[count] = deviationNow - dz[count];
    largest = fmaxf(largest, fabsf(deviation[count]));
    count++;
  }

  int reference = 0;
  while (fabsf(deviation[reference]) < largest - noise) {
    reference++;
  }

  *rollbackDz = dz[reference];
  *rollbackDvz = dvz[reference];
  *referenceCount = reference;
  return deviation[reference];
}

static void fuse(kalmanCoreData_t* this, arm_matrix_instance_f32* H, const float innovation, const float stdDev, const uint32_t nowMs)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;
  const float z = this->S[KC_STATE_Z];
  const float vz = verticalVelocity(this);
  kalmanCoreScalarUpdate(this, H, innovation, stdDev);

  kalmanCoreTofGateSample_t* sample = &gate->history[gate->historyHead];
  const uint32_t dtMs = nowMs - gate->lastRangeMs;
  sample->timestamp = nowMs;
  sample->dz = this->S[KC_STATE_Z] - z;
  sample->dvz = verticalVelocity(this) - vz;
  sample->dtMs = dtMs <= TOF_GATE_MAX_DT_MS ? (uint16_t)dtMs : 0;
  sample->steady = (uint32_t)(nowMs - gate->lastHoldEndMs) >= TOF_GATE_RECOVERY_MS;
  sample->absorbed = false;
  gate->historyHead = (gate->historyHead + 1) % KC_TOF_GATE_HISTORY;
  if (gate->historyCount < KC_TOF_GATE_HISTORY) {
    gate->historyCount++;
  }
  if (gate->windowCount < KC_TOF_GATE_HISTORY) {
    gate->windowCount++;
  }
}

// Falls back to the stock model: the floor, and the height from the range. The vertical
// velocity may still be off, so the range is fused as in the stock model until the filter has
// corrected it.
static void fallBack(kalmanCoreData_t* this, const float distanceZ, const uint32_t nowMs)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;
  gate->terrainZ = 0.0f;
  this->S[KC_STATE_Z] = distanceZ;
  this->isUpdated = true;
  endWindow(gate, nowMs);
  gate->afterTimeout = true;
}

// Starts a hold: takes back what the samples since the start of the edge put into the height
// and the vertical velocity above the steady corrections, and drops them from the history
static void startHold(kalmanCoreData_t* this, const float rollbackDz, const float rollbackDvz, const int referenceCount, const uint32_t nowMs)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;
  addVerticalVelocity(this, -rollbackDvz);
  this->S[KC_STATE_Z] -= rollbackDz;
  this->isUpdated = true;
  gate->historyHead = (uint8_t)historyIndex(gate, referenceCount);
  gate->historyCount -= referenceCount;
  gate->windowCount -= referenceCount;
  gate->rollbackDvz = rollbackDvz;
  gate->holdStartMs = nowMs;
  resetRun(gate);
}

// The held samples agree on surfaceZ: decide the surface and start a new window. During the
// hold the height was the prediction from the start of the edge, with the steady corrections,
// and surfaceZ is the surface that the range implies with it.
static void endHold(kalmanCoreData_t* this, float surfaceZ, const float gateWidth, const float distanceZ, const uint32_t nowMs)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;

  // The floor is the one surface of known height: snap to it when close, and below it
  // unless holes are allowed
  if (fabsf(surfaceZ) < gateParams.snapTol || (surfaceZ < 0.0f && !gateParams.allowHoles)) {
    surfaceZ = 0.0f;
  }

  const bool step = fabsf(surfaceZ - gate->terrainZ) > gateWidth;
  if (step && gateParams.maxTerrain > 0.0f && fabsf(surfaceZ) > gateParams.maxTerrain) {
    // The safety limit in height: a surface this far from the floor is not accepted. Give the
    // velocity corrections back and fall back to the stock model.
    addVerticalVelocity(this, gate->rollbackDvz);
    gate->limits++;
    fallBack(this, distanceZ, nowMs);
    return;
  }
  if (step) {
    // An edge: the surface moved, the rollback at the start of the hold stays
    if (gate->terrainZ == 0.0f) {
      gate->terrainSinceMs = gate->holdStartMs;
    }
    gate->terrainZ = surfaceZ;
    gate->steps++;
  } else {
    // The range came back to the surface (an outlier, or a motion that the IMU had missed):
    // the velocity corrections were right, give them back
    addVerticalVelocity(this, gate->rollbackDvz);
  }

  // On a new obstacle surface the height stays the predicted one, which the surface was taken
  // from. Otherwise the surface is known (the floor, or the surface before the hold), so the
  // range gives the height: re-anchor it, which removes the drift of the hold. A Kalman update
  // of that innovation would also move the vertical velocity.
  if (!step || surfaceZ == 0.0f) {
    this->S[KC_STATE_Z] = distanceZ + gate->terrainZ;
  }
  this->isUpdated = true;
  endWindow(gate, nowMs);
}

// The hold did not settle within maxHoldMs: this is not an edge, and the predicted height
// cannot be trusted for longer. The velocity corrections taken back at the start of the hold
// are given back, and the gate falls back to the stock model.
static void timeOut(kalmanCoreData_t* this, const float distanceZ, const uint32_t nowMs)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;
  addVerticalVelocity(this, gate->rollbackDvz);
  gate->resets++;
  fallBack(this, distanceZ, nowMs);
}

// The safety limit in time: the offset left the floor more than maxTerrainMs ago
static bool terrainTooOld(const kalmanCoreTofGate_t* gate, const uint32_t nowMs)
{
  return gateParams.maxTerrainMs > 0 && gate->terrainZ != 0.0f &&
         (uint32_t)(nowMs - gate->terrainSinceMs) >= gateParams.maxTerrainMs;
}

static void updateMirrors(const kalmanCoreTofGate_t* gate)
{
  logTerrainZ = gate->terrainZ;
  logInnovation = gate->lastInnovation;
  logGate = gate->lastGate;
  logWindow = gate->lastWindow;
  logRejected = gate->rejected;
  logSteps = gate->steps;
  logHold = gate->holdCount;
  logLimits = gate->limits;
}

static void updateGated(kalmanCoreData_t* this, arm_matrix_instance_f32* H, const float hz, const float cosAngle, const tofMeasurement_t* tof)
{
  kalmanCoreTofGate_t* gate = &this->tofGate;
  const uint32_t nowMs = tof->timestamp;
  const float measuredDistance = tof->distance;
  const float distanceZ = measuredDistance * cosAngle;
  const float innovation = measuredDistance - (this->S[KC_STATE_Z] - gate->terrainZ) / cosAngle;
  const float stdDev = fmaxf(tof->stdDev, gateParams.minStdDev);

  // Innovation standard deviation, as in kalmanCoreScalarUpdate() (H has only the z element)
  const float innovationVar = hz * hz * this->P[KC_STATE_Z][KC_STATE_Z] + stdDev * stdDev;
  const float gateWidth = fmaxf(gateParams.kSigma * sqrtf(innovationVar), gateParams.minGate);
  gate->lastInnovation = innovation;
  gate->lastGate = gateWidth;

  if (gate->lastRangeMs == 0) {
    // The first range sample: the filter is still converging
    gate->startMs = nowMs;
    gate->lastHoldEndMs = nowMs;
  }

  if (gate->holdCount == 0 && terrainTooOld(gate, nowMs)) {
    gate->limits++;
    fallBack(this, distanceZ, nowMs);
    gate->lastRangeMs = nowMs;
    return;
  }

  if (gate->holdCount == 0) {
    updateSteadyRates(gate, nowMs);

    if (gate->afterTimeout && (uint32_t)(nowMs - gate->lastHoldEndMs) < TOF_GATE_RECOVERY_MS) {
      gate->lastWindow = 0.0f;
      fuse(this, H, innovation, stdDev, nowMs);
      // The filter corrects what the hold left, which is not the start of an edge
      gate->windowCount = 0;
      gate->lastRangeMs = nowMs;
      return;
    }
    gate->afterTimeout = false;

    float rollbackDz;
    float rollbackDvz;
    int referenceCount;
    // The surface that this sample implies with the predicted height, minus terrainZ
    const float deviationNow = this->S[KC_STATE_Z] - distanceZ - gate->terrainZ;
    const float windowDeviation = windowTest(gate, deviationNow, stdDev, nowMs, &rollbackDz, &rollbackDvz, &referenceCount);
    gate->lastWindow = windowDeviation;
    if (fabsf(innovation) <= gateWidth && fabsf(windowDeviation) <= gateWidth) {
      fuse(this, H, innovation, stdDev, nowMs);
      if ((uint32_t)(nowMs - gate->startMs) < TOF_GATE_RECOVERY_MS) {
        // The filter converges from its initial height, which is not the start of an edge
        gate->windowCount = 0;
      }
      gate->lastRangeMs = nowMs;
      return;
    }
    startHold(this, rollbackDz, rollbackDvz, referenceCount, nowMs);
  }

  // During the hold the steady corrections stand in for the range
  const uint32_t dtMs = nowMs - gate->lastRangeMs;
  if (dtMs <= TOF_GATE_MAX_DT_MS) {
    float rateDz;
    float rateDvz;
    steadyRates(gate, &rateDz, &rateDvz);
    const float dt = dtMs * 0.001f;
    this->S[KC_STATE_Z] += rateDz * dt;
    addVerticalVelocity(this, rateDvz * dt);
    this->isUpdated = true;
  }
  gate->lastRangeMs = nowMs;

  gate->rejected++;
  gate->holdCount++;
  // The surface this sample implies with the predicted height
  const float surfaceZ = this->S[KC_STATE_Z] - distanceZ;
  gate->lastWindow = surfaceZ - gate->terrainZ;

  // A sample that does not agree with the current run starts a new run
  if (gate->runCount > 0) {
    const float lo = fminf(gate->runMin, surfaceZ);
    const float hi = fmaxf(gate->runMax, surfaceZ);
    if (hi - lo > gateParams.stepTol) {
      resetRun(gate);
    }
  }
  addToRun(gate, surfaceZ);

  if (gate->runCount >= gateParams.stepSamples) {
    endHold(this, gate->runSum / gate->runCount, gateWidth, distanceZ, nowMs);
  } else if (gateParams.maxHoldMs > 0 && (uint32_t)(nowMs - gate->holdStartMs) >= gateParams.maxHoldMs) {
    timeOut(this, distanceZ, nowMs);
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
      clearGate(gate, tof->timestamp);

      float predictedDistance = this->S[KC_STATE_Z] / cosAngle;
      float measuredDistance = tof->distance; // [m]
      gate->lastInnovation = measuredDistance - predictedDistance;
      gate->lastGate = 0.0f;
      gate->lastWindow = 0.0f;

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
 * @brief Surface implied with the IMU-only height over the window (or over the hold) minus the terrain offset [m]
 */
  LOG_ADD(LOG_FLOAT, window, &logWindow)
/**
 * @brief Range samples rejected since the last estimator reset
 */
  LOG_ADD(LOG_UINT32, rejected, &logRejected)
/**
 * @brief Changes of the terrain offset since the last estimator reset
 */
  LOG_ADD(LOG_UINT32, steps, &logSteps)
/**
 * @brief Held samples right now (0: the range is fused)
 */
  LOG_ADD(LOG_UINT16, hold, &logHold)
/**
 * @brief Fallbacks to the floor by a safety limit (maxTerr, maxTerrMs) since init
 */
  LOG_ADD(LOG_UINT32, limits, &logLimits)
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
 * @brief Consecutive held samples that must agree before the gate decides (default: 4, 0.1 s at 40 Hz)
 */
  PARAM_ADD(PARAM_UINT8, stepN, &gateParams.stepSamples)
/**
 * @brief Longest hold [ms]: a hold that does not settle within it falls back to the floor, 0 never (default: 1000)
 */
  PARAM_ADD(PARAM_UINT16, maxHoldMs, &gateParams.maxHoldMs)
/**
 * @brief Nonzero to allow surfaces below the floor, 0 snaps them to the floor (default: 0)
 */
  PARAM_ADD(PARAM_UINT8, holes, &gateParams.allowHoles)
/**
 * @brief Window of the IMU test [ms], how far back the gate looks for the start of an edge (default: 400)
 */
  PARAM_ADD(PARAM_UINT16, winMs, &gateParams.windowMs)
/**
 * @brief Gate half-width in innovation standard deviations (default: 5)
 */
  PARAM_ADD(PARAM_FLOAT, kSigma, &gateParams.kSigma)
/**
 * @brief Smallest gate half-width [m], also the smallest surface change that moves the offset (default: 0.05)
 */
  PARAM_ADD(PARAM_FLOAT, minGate, &gateParams.minGate)
/**
 * @brief Largest spread of the surface heights of the held samples that agree [m] (default: 0.02)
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
/**
 * @brief Safety limit: the largest distance of a surface from the floor that the gate accepts [m] (default: 0.4, 0: no limit).
 * A step to a surface further away falls back to the floor (the stock model)
 */
  PARAM_ADD(PARAM_FLOAT, maxTerr, &gateParams.maxTerrain)
/**
 * @brief Safety limit: the longest time an offset may stay away from the floor [ms] (default: 5000, 0: no limit).
 * After it the gate falls back to the floor (the stock model)
 */
  PARAM_ADD(PARAM_UINT16, maxTerrMs, &gateParams.maxTerrainMs)
PARAM_GROUP_STOP(tofGate)
