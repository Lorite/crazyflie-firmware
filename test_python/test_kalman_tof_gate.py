#!/usr/bin/env python
"""
The downward range gate of mm_tof.c (Lorite #127) through the whole Kalman core: a synthetic
hover at 1.0 m with the IMU at 100 Hz, the Flow deck at 100 Hz and the range at 40 Hz. A pipe
with its top at 0.31 m passes under the drone from 5 s to 8 s.
"""

import numpy as np
import cffirmware
from bindings.util.estimator_kalman_emulator import EstimatorKalmanEmulator

HEIGHT = 1.0
PIPE_TOP = 0.31
PIPE_START_S = 5.0
PIPE_END_S = 8.0
DURATION_S = 12.0


def hover_samples(seed=0):
    rng = np.random.default_rng(seed)
    samples = []
    t0_ms = 1000
    for k in range(int(DURATION_S * 1000)):
        t_ms = t0_ms + k
        if k % 10 == 0:
            samples.append(('estAcceleration', {'timestamp': t_ms, 'acc.x': rng.normal(0, 0.01),
                                                'acc.y': rng.normal(0, 0.01), 'acc.z': 1.0 + rng.normal(0, 0.01)}))
            samples.append(('estGyroscope', {'timestamp': t_ms, 'gyro.x': rng.normal(0, 0.2),
                                             'gyro.y': rng.normal(0, 0.2), 'gyro.z': rng.normal(0, 0.2)}))
            samples.append(('estFlow', {'timestamp': t_ms, 'dpixelx': rng.normal(0, 1.0), 'dpixely': rng.normal(0, 1.0)}))
        if k % 25 == 0:
            t_s = k / 1000.0
            surface = PIPE_TOP if PIPE_START_S <= t_s < PIPE_END_S else 0.0
            samples.append(('estTOF', {'timestamp': t_ms, 'distance': HEIGHT - surface + rng.normal(0, 0.002)}))
    return samples


class GateEmulator(EstimatorKalmanEmulator):
    def __init__(self, enable):
        super().__init__()
        params = cffirmware.kalmanCoreTofGateParams()
        cffirmware.kalmanCoreTofGateDefaultParams(params)
        params.enable = enable

    def configure_core_params(self, core_params):
        # Start at the hover height, as after a takeoff
        core_params.initialZ = HEIGHT


def run(enable):
    emulator = GateEmulator(enable)
    samples = hover_samples()
    t0_ms = samples[0][1]['timestamp']
    times, heights, terrain = [], [], []
    while samples:
        now_ms, state = emulator.run_one_1khz_iteration(samples)
        times.append((now_ms - t0_ms) / 1000.0)
        heights.append(state.position.z)
        terrain.append(emulator.coreData.tofGate.terrainZ)
    cffirmware.kalmanCoreTofGateDefaultParams(cffirmware.kalmanCoreTofGateParams())
    return np.array(times), np.array(heights), np.array(terrain)


def window(times, start, end):
    return (times >= start) & (times < end)


def test_stock_model_pulls_the_height_down_by_the_pipe():
    # Fixture and test
    times, heights, _ = run(enable=0)

    # Assert: over the pipe the estimate reads the distance to the pipe top
    over = window(times, PIPE_START_S + 0.5, PIPE_END_S)
    assert abs(np.median(heights[over]) - (HEIGHT - PIPE_TOP)) < 0.03


def test_gate_keeps_the_height_over_the_pipe():
    # Fixture and test
    times, heights, terrain = run(enable=1)

    # Assert
    over = window(times, PIPE_START_S + 0.5, PIPE_END_S)
    assert np.max(np.abs(heights[window(times, 1.0, DURATION_S)] - HEIGHT)) < 0.03
    assert abs(np.median(terrain[over]) - PIPE_TOP) < 0.02


def test_gate_returns_to_the_floor_after_the_pipe():
    # Fixture and test
    times, _, terrain = run(enable=1)

    # Assert: the offset snaps back to exactly 0
    after = window(times, PIPE_END_S + 0.5, DURATION_S)
    assert np.all(terrain[after] == 0.0)


def test_gate_is_inert_on_a_flat_floor():
    # Fixture: no pipe
    global PIPE_START_S
    saved = PIPE_START_S
    PIPE_START_S = DURATION_S + 1.0
    try:
        times, heights_stock, _ = run(enable=0)
        _, heights_gated, terrain = run(enable=1)
    finally:
        PIPE_START_S = saved

    # Assert: no step, and the height stays within 1 cm of stock (the gate's 1 cm range std floor
    # makes the filter slightly softer than stock, so the two are not bit-identical)
    assert np.all(terrain == 0.0)
    assert np.max(np.abs(heights_gated[times > 1.0] - heights_stock[times > 1.0])) < 0.01
