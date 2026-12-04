/**
 * ,---------,       ____  _ __
 * |  ,-^-,  |      / __ )(_) /_______________ _____  ___
 * | (  O  ) |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * | / ,--'  |    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *    +------`   /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2026 Bitcraze AB, Lorite fork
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
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "kalman_core.h"

/**
 * Rotor-drag velocity measurement from the x/y accelerometer (Lorite fork).
 *
 * In flight the accelerometer does not measure tilt. Its x and y axes measure the rotor
 * drag, a_xy = -c * v_body + b (Springer Handbook of Robotics, Sect. 52.5.2, Martin and
 * Salaun 2010, Leishman et al. 2014). The stock filter ignores acc.x and acc.y in flight,
 * so without an external position the body velocity is free and the position drifts
 * quadratically. This update turns acc.x and acc.y into a body-velocity measurement.
 *
 * Every DRAG_ACC_PERIOD_MS the mean x/y acceleration of the window is compared with the
 * model: two scalar updates on PX and PY with h = -c and the measurement a - b. The drag
 * coefficient c is the predict's own params->dragB_x / dragB_y (1/s), so the prediction
 * and the measurement share one number. The bias b is learned with a first-order filter
 * (time constant biasTauS) only while a fresh external position holds the velocity, and
 * it is frozen while the drone is out of view. With dragB at 0 the update does nothing.
 *
 * Offline replay of Paper 2's flights (robotics repo, ekf_drag_occlusion_replay.py,
 * 2026-12-04): median horizontal error after a 3 s loss of external fixes 0.50 m stock,
 * 0.21 m with this update at c 0.42 1/s and stdDev 0.1 m/s^2.
 */

#define DRAG_ACC_PERIOD_MS 100

typedef struct {
  float accSum[2];        // sum of the x/y acceleration in the current window [m/s^2]
  uint32_t count;         // samples in the window
  uint32_t windowStartMs; // time of the window's first sample
  bool windowOpen;        // false until the first sample after init or landing
  float bias[2];          // learned accelerometer bias b [m/s^2]
  uint16_t updates;       // updates applied since init (wraps), for the log
} dragAccState_t;

// Reset the window and set the bias to its start value (the fit's intercept).
void kalmanCoreDragAccInit(dragAccState_t* state, float biasX, float biasY);

// Feed one predict-step acceleration (the subsampled acc, m/s^2, body frame). Applies the
// two scalar updates when the window is complete. inView: an external position arrived in
// the last DRAG_ACC_IN_VIEW_MS (estimator_kalman.c), so the bias may learn. Returns true when it updated.
bool kalmanCoreUpdateWithDragAcc(kalmanCoreData_t* this, const kalmanCoreParams_t* params, dragAccState_t* state,
                                 const Axis3f* acc, uint32_t nowMs, bool inView, float stdDev, float biasTauS);

// While landed the model does not hold: drop the open window (the bias is kept).
void kalmanCoreDragAccPause(dragAccState_t* state);
