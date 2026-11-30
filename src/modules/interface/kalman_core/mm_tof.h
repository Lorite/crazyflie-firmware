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
 * The gate keeps a terrain offset (the height of the surface under the drone)
 * and tells a change of the surface from a change of the height with the IMU:
 * over a short window it compares the range with the height that the filter
 * predicts without the range corrections of the window (keeping the steady
 * corrections of the IMU drift). When they disagree, it takes back what the
 * edge put into the height and the vertical velocity, holds the range until it
 * settles, then moves the terrain offset. With enable = 0 (the default) the
 * code path is the stock one, so the same build flies both behaviors.
 */
typedef struct {
  uint8_t enable;          // 0: stock flat-floor model (default). 1: gate and terrain offset
  uint8_t flowUseTerrain;  // 1: the flow model scales with z - terrainZ, the distance to the surface (only when enabled)
  uint8_t stepSamples;     // consecutive held samples that must agree before the gate decides
  uint16_t maxHoldMs;      // [ms] a hold that does not settle within this falls back to the floor (the stock model)
  uint8_t allowHoles;      // 0: a surface below the floor snaps to the floor. 1: surfaces below the floor are allowed
  uint16_t windowMs;       // [ms] window of the IMU test: how far back the gate looks for the start of an edge
  float kSigma;            // gate half-width in innovation standard deviations
  float minGate;           // [m] lower bound of the gate half-width, also the smallest surface change that moves the offset
  float stepTol;           // [m] largest spread (max - min) of the implied surface heights of one run
  float snapTol;           // [m] an offset closer than this to 0 snaps to the flat floor
  float minStdDev;         // [m] floor of the range standard deviation while the gate is enabled (the driver states
                           // about 2.5 mm, below the real noise over a textured floor)
  float maxTerrain;        // [m] safety limit: a surface further than this from the floor is not accepted, the gate
                           // falls back to the floor (the stock model). 0: no limit
  uint16_t maxTerrainMs;   // [ms] safety limit: an offset kept longer than this since it left the floor falls back
                           // to the floor (the stock model). 0: no limit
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
