/**
 * Authored by Michael Hamer (http://www.mikehamer.info), June 2016
 * Thank you to Mark Mueller (www.mwm.im) for advice during implementation,
 * and for derivation of the original filter in the below-cited paper.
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
 * ============================================================================
 *
 * The Kalman filter implemented in this file is based on the papers:
 *
 * "Fusing ultra-wideband range measurements with accelerometers and rate gyroscopes for quadrocopter state estimation"
 * http://ieeexplore.ieee.org/xpl/articleDetails.jsp?arnumber=7139421
 *
 * and
 *
 * "Covariance Correction Step for Kalman Filtering with an Attitude"
 * http://arc.aiaa.org/doi/abs/10.2514/1.G000848
 *
 * Academic citation would be appreciated.
 *
 * \verbatim
 * BIBTEX ENTRIES:
      @INPROCEEDINGS{MuellerHamerUWB2015,
      author  = {Mueller, Mark W and Hamer, Michael and D'Andrea, Raffaello},
      title   = {Fusing ultra-wideband range measurements with accelerometers and rate gyroscopes for quadrocopter state estimation},
      booktitle = {2015 IEEE International Conference on Robotics and Automation (ICRA)},
      year    = {2015},
      month   = {May},
      pages   = {1730-1736},
      doi     = {10.1109/ICRA.2015.7139421},
      ISSN    = {1050-4729}}

      @ARTICLE{MuellerCovariance2016,
      author={Mueller, Mark W and Hehn, Markus and D'Andrea, Raffaello},
      title={Covariance Correction Step for Kalman Filtering with an Attitude},
      journal={Journal of Guidance, Control, and Dynamics},
      pages={1--7},
      year={2016},
      publisher={American Institute of Aeronautics and Astronautics}}
 * \endverbatim
 *
 * ============================================================================
 */

#pragma once

#include "cf_math.h"
#include "stabilizer_types.h"

// Indexes to access the quad's state, stored as a column vector
typedef enum
{
  KC_STATE_X, KC_STATE_Y, KC_STATE_Z, KC_STATE_PX, KC_STATE_PY, KC_STATE_PZ, KC_STATE_D0, KC_STATE_D1, KC_STATE_D2, KC_STATE_DIM
} kalmanCoreStateIdx_t;


// The data used by the kalman core implementation.

// Length of the history of the downward range gate (mm_tof.c). It must cover the gate
// window (tofGate.winMs) at the range rate: 32 samples are 0.8 s at 40 Hz, the most that the
// Flow deck driver asks for.
#define KC_TOF_GATE_HISTORY 32

/**
 * One fused range sample in the history of the downward range gate (Lorite #127).
 */
typedef struct {
  uint32_t timestamp; // [ms]
  float dz;           // [m] correction of the height that the sample made
  float dvz;          // [m/s] correction of the vertical velocity (world frame) that the sample made
  uint16_t dtMs;      // [ms] time since the previous range sample, 0 if not known
  bool steady;        // fused long enough after the last hold to show only the steady corrections
  bool absorbed;      // already taken into the steady rates
} kalmanCoreTofGateSample_t;

/**
 * State of the downward range gate of mm_tof.c (Lorite #127).
 *
 * It lives inside kalmanCoreData_t so that kalmanCoreInit() (and so every
 * estimator reset) clears it together with the filter state. With the gate
 * disabled (tofGate.enable = 0, the default) terrainZ stays 0 and the range
 * model is the stock flat-floor model.
 */
typedef struct {
  // [m] Height of the surface under the drone above the flat floor (z = 0).
  // The range model is distance = (z - terrainZ) / cos(tilt).
  float terrainZ;

  // The last fused samples, the newest at historyHead - 1. windowCount of them are newer
  // than the last decision, and only these take part in the window test.
  kalmanCoreTofGateSample_t history[KC_TOF_GATE_HISTORY];
  uint8_t historyHead;
  uint8_t historyCount;
  uint8_t windowCount;
  uint32_t lastRangeMs;   // the last range sample, fused or held
  uint32_t lastHoldEndMs; // the last decision or timeout (or the first range sample)
  uint32_t startMs;       // the first range sample since the estimator reset
  bool afterTimeout;      // the last hold timed out: the range is fused as in the stock model for a while

  // Steady correction rates: what the fused range corrects per second over a flat surface.
  // The filter has no accelerometer bias state, so the range keeps correcting the drift of
  // the IMU, and these rates are that correction.
  float rateDz;   // [m/s]
  float rateDvz;  // [m/s^2]
  float rateTime; // [s] fused time behind the rates, up to their time constant

  // Hold: the range is not fused while an edge (or an outlier) is in progress. The vertical
  // velocity correction taken back at its start is given back if the surface did not move.
  uint16_t holdCount;
  uint32_t holdStartMs;
  float rollbackDvz;

  // The current run of held samples, as implied surface heights (predicted height minus distance * cos(tilt))
  float runSum;
  float runMin;
  float runMax;
  uint16_t runCount;

  // Diagnostics, mirrored to the tofGate log group
  float lastInnovation; // [m]
  float lastGate;       // [m]
  float lastWindow;     // [m] implied surface over the window (or the hold) minus terrainZ
  uint32_t rejected;    // rejected samples since init
  uint32_t steps;       // terrain offset changes since init
  uint32_t resets;      // holds that timed out and fell back to the floor since init
  uint32_t terrainSinceMs; // when the offset last left the floor (0 m)
  uint32_t limits;      // fallbacks to the floor by a safety limit (maxTerrain, maxTerrainMs) since init
} kalmanCoreTofGate_t;

typedef struct {
  /**
   * Quadrocopter State
   *
   * The internally-estimated state is:
   * - X, Y, Z: the quad's position in the global frame
   * - PX, PY, PZ: the quad's velocity in its body frame
   * - D0, D1, D2: attitude error
   *
   * For more information, refer to the paper
   */
  float S[KC_STATE_DIM];

  // The quad's attitude as a quaternion (w,x,y,z)
  // We store as a quaternion to allow easy normalization (in comparison to a rotation matrix),
  // while also being robust against singularities (in comparison to euler angles)
  float q[4];

  // The quad's attitude as a rotation matrix (used by the prediction, updated by the finalization)
  float R[3][3];

  // The covariance matrix
  __attribute__((aligned(4))) float P[KC_STATE_DIM][KC_STATE_DIM];
  arm_matrix_instance_f32 Pm;

  float baroReferenceHeight;

  // Quaternion used for initial orientation [w,x,y,z]
  float initialQuaternion[4];

  // Tracks whether an update to the state has been made, and the state therefore requires finalization
  bool isUpdated;

  uint32_t lastPredictionMs;
  uint32_t lastProcessNoiseUpdateMs;

  // Downward range gate (mm_tof.c), inert unless tofGate.enable is set
  kalmanCoreTofGate_t tofGate;
} kalmanCoreData_t;

// The parameters used by the filter
typedef struct {
  // Initial variances, uncertain of position, but know we're stationary and roughly flat
  float stdDevInitialPosition_xy;
  float stdDevInitialPosition_z;
  float stdDevInitialVelocity;
  float stdDevInitialAttitude_rollpitch;
  float stdDevInitialAttitude_yaw;

  float procNoiseAcc_xy;
  float procNoiseAcc_z;
  float procNoiseVel;
  float procNoisePos;
  float procNoiseAtt;
  float measNoiseBaro;           // meters
  float measNoiseGyro_rollpitch; // radians per second
  float measNoiseGyro_yaw;       // radians per second

  float initialX;
  float initialY;
  float initialZ;

  // Initial yaw of the Crazyflie in radians.
  // 0 --- facing positive X
  // PI / 2 --- facing positive Y
  // PI --- facing negative X
  // 3 * PI / 2 --- facing negative Y
  float initialYaw;

  float attitudeReversion;

  float dragB_x;
  float dragB_y;
  float dragB_z;

  float cop_x;
  float cop_y;
  float cop_z;
} kalmanCoreParams_t;

/**
 * @brief Initialize Kalman core parameters with default values
 *
 * This function exists primarily for Python bindings to initialize their own
 * kalmanCoreParams_t structs. In the firmware, default parameters are initialized
 * via a static initializer in estimator_kalman.c to avoid overwriting persistent
 * parameters loaded from storage.
 *
 * Default values are defined in kalman_core_params_defaults.h to maintain a
 * single source of truth.
 *
 * @param params Pointer to the parameter struct to initialize
 */
void kalmanCoreDefaultParams(kalmanCoreParams_t *params);

/*  - Initialize Kalman State */
void kalmanCoreInit(kalmanCoreData_t *this, const kalmanCoreParams_t *params, const uint32_t nowMs);

/*  - Measurement updates based on sensors */

// Barometer
void kalmanCoreUpdateWithBaro(kalmanCoreData_t *this, const kalmanCoreParams_t *params, float baroAsl, bool quadIsFlying);

/**
 * Primary Kalman filter functions
 *
 * The filter progresses as:
 *  - Predicting the current state forward */
void kalmanCorePredict(kalmanCoreData_t *this, const kalmanCoreParams_t *params, Axis3f *acc, Axis3f *gyro, const uint32_t nowMs, bool quadIsFlying);

void kalmanCoreAddProcessNoise(kalmanCoreData_t *this, const kalmanCoreParams_t *params, const uint32_t nowMs);

/**
 * @brief Finalization to incorporate attitude error into body attitude
 *
 * @param this Core data
 * @return true The state was finalized
 * @return false The state was not changed and did not require finalization
 */
bool kalmanCoreFinalize(kalmanCoreData_t* this);

/*  - Externalization to move the filter's internal state into the external state expected by other modules */
void kalmanCoreExternalizeState(const kalmanCoreData_t* this, state_t *state, const Axis3f *acc);

void kalmanCoreDecoupleXY(kalmanCoreData_t* this);

void kalmanCoreScalarUpdate(kalmanCoreData_t* this, arm_matrix_instance_f32 *Hm, float error, float stdMeasNoise);

void kalmanCoreUpdateWithPKE(kalmanCoreData_t* this, arm_matrix_instance_f32 *Hm, arm_matrix_instance_f32 *Km, arm_matrix_instance_f32 *P_w_m, float error);
