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

#pragma once

#include "kalman_core.h"

/**
 * Parameters of the downward range gate (Lorite #127, parameter group tofGate).
 *
 * The stock model reads the downward range as the height above a flat floor,
 * so an obstacle under the drone (a pipe, a box, a table) pulls the height
 * estimate down by the obstacle height and the controller climbs by as much.
 * The gate rejects a range sample whose innovation is outside the gate. When
 * stepSamples consecutive rejected samples agree on a new surface height, it
 * moves a terrain offset (the height of the surface under the drone) instead
 * of the drone height. With enable = 0 (the default) the code path is the
 * stock one, so the same build flies both behaviors.
 */
typedef struct {
  uint8_t enable;          // 0: stock flat-floor model (default). 1: gate and terrain offset
  uint8_t flowUseTerrain;  // 1: the flow model scales with z - terrainZ, the distance to the surface (only when enabled)
  uint8_t stepSamples;     // consecutive rejected samples that must agree before the terrain offset moves
  uint8_t maxHoldSamples;  // after this many consecutive rejections the offset re-bases on the current run
  uint8_t allowHoles;      // 0: an offset below the floor snaps to the floor (the height took part of an earlier
                           // slow edge, so the floor hands it back). 1: surfaces below the floor are allowed
  float kSigma;            // gate half-width in innovation standard deviations
  float minGate;           // [m] lower bound of the gate half-width
  float stepTol;           // [m] largest spread (max - min) of the implied surface heights of one run
  float snapTol;           // [m] an offset closer than this to 0 snaps to the flat floor
  float minStdDev;         // [m] floor of the range standard deviation while the gate is enabled. The driver
                           // states about 2.5 mm, so the filter follows every sample with a gain near 1 and a
                           // slow edge (a ramp over the range cone) leaks into the height before the gate sees it
} tofGateParams_t;

// Measurements of TOF from laser sensor
void kalmanCoreUpdateWithTof(kalmanCoreData_t* this, tofMeasurement_t *tof);

// Default gate parameters (gate disabled)
void kalmanCoreTofGateDefaultParams(tofGateParams_t* params);

// The parameters in use, for the parameter framework, the unit tests and the Python bindings
tofGateParams_t* kalmanCoreTofGateParams(void);

// The distance from the drone to the surface under it along z, used by the flow model:
// S[Z] with the gate disabled, S[Z] - terrainZ with the gate and flowUseTerrain enabled
float kalmanCoreTofSurfaceDistanceZ(const kalmanCoreData_t* this);
