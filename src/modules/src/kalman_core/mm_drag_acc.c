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
#include "mm_drag_acc.h"

void kalmanCoreDragAccInit(dragAccState_t* state, float biasX, float biasY)
{
  state->accSum[0] = 0.0f;
  state->accSum[1] = 0.0f;
  state->count = 0;
  state->windowStartMs = 0;
  state->windowOpen = false;
  state->bias[0] = biasX;
  state->bias[1] = biasY;
  state->updates = 0;
}

void kalmanCoreDragAccPause(dragAccState_t* state)
{
  state->accSum[0] = 0.0f;
  state->accSum[1] = 0.0f;
  state->count = 0;
  state->windowOpen = false;
}

bool kalmanCoreUpdateWithDragAcc(kalmanCoreData_t* this, const kalmanCoreParams_t* params, dragAccState_t* state,
                                 const Axis3f* acc, uint32_t nowMs, bool inView, float stdDev, float biasTauS)
{
  state->accSum[0] += acc->x;
  state->accSum[1] += acc->y;
  state->count++;
  if (!state->windowOpen) {
    state->windowStartMs = nowMs;
    state->windowOpen = true;
  }
  const uint32_t windowMs = nowMs - state->windowStartMs;
  if (windowMs < DRAG_ACC_PERIOD_MS) {
    return false;
  }

  const float a[2] = {state->accSum[0] / state->count, state->accSum[1] / state->count};
  const float c[2] = {params->dragB_x, params->dragB_y};
  // both velocities before either update, so the y update sees the same prior as the x one
  const float v[2] = {this->S[KC_STATE_PX], this->S[KC_STATE_PY]};
  bool updated = false;
  for (int k = 0; k < 2; k++) {
    if (c[k] <= 0.0f) {
      continue;
    }
    if (inView && biasTauS > 0.0f) {
      // the external position holds v, so the residual of the model is the bias
      state->bias[k] += (windowMs / 1000.0f) / biasTauS * ((a[k] + c[k] * v[k]) - state->bias[k]);
    }
    float h[KC_STATE_DIM] = {0};
    arm_matrix_instance_f32 H = {1, KC_STATE_DIM, h};
    h[KC_STATE_PX + k] = -c[k];
    kalmanCoreScalarUpdate(this, &H, (a[k] - state->bias[k]) - (-c[k] * v[k]), stdDev);
    updated = true;
  }
  if (updated) {
    state->updates++;
  }

  state->accSum[0] = 0.0f;
  state->accSum[1] = 0.0f;
  state->count = 0;
  state->windowStartMs = nowMs;
  return updated;
}
