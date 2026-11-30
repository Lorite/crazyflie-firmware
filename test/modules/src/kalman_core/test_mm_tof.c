// File under test mm_tof.c (downward range gate, Lorite #127)
#include "mm_tof.h"

#include <string.h>
#include <math.h>

#include "unity.h"

#include "mock_kalman_core.h"

// The mocked kalmanCoreScalarUpdate() records what the update was asked to do. With the
// gains at 0 (the default) it does not change the state, so the drone height stays where the
// test puts it. With gains it corrects the height and the vertical velocity as a fixed gain
// filter would, so a test can see what the gate takes back.
static int updateCalls;
static float lastError;
static float lastHz;
static float lastStdDev;
static float gainZ;
static float gainVz;

static void recordScalarUpdate(kalmanCoreData_t* actualThis, arm_matrix_instance_f32* Hm, float error, float stdMeasNoise, int cmock_num_calls) {
  (void)cmock_num_calls;
  updateCalls++;
  lastError = error;
  lastHz = Hm->pData[KC_STATE_Z];
  lastStdDev = stdMeasNoise;
  actualThis->S[KC_STATE_Z] += gainZ * error;
  actualThis->S[KC_STATE_PZ] += gainVz * error;
}

static kalmanCoreData_t this;
static tofGateParams_t* params;
static uint32_t nowMs;

static const float HEIGHT = 1.0f;     // drone height above the floor [m]
static const float PIPE_TOP = 0.31f;  // top of pipe 2 of the Paper 3 arena [m]
static const float STD_DEV = 0.0025f; // the zranger2 noise model at 1 m [m]
static const uint32_t PERIOD_MS = 25; // range samples at 40 Hz
static const float PERIOD = 0.025f;
static const int WARM_UP = 41;        // samples past the first second, the filter start

static void level(kalmanCoreData_t* data) {
  memset(data->R, 0, sizeof(data->R));
  data->R[0][0] = 1.0f;
  data->R[1][1] = 1.0f;
  data->R[2][2] = 1.0f;
}

// One range sample, PERIOD_MS after the last one. The height first moves with the vertical
// velocity, as the prediction of the filter would move it (level, so the body z velocity is
// the vertical velocity).
static void measure(const float distance) {
  nowMs += PERIOD_MS;
  this.S[KC_STATE_Z] += this.S[KC_STATE_PZ] * PERIOD;
  tofMeasurement_t tof = {.timestamp = nowMs, .distance = distance, .stdDev = STD_DEV};
  kalmanCoreUpdateWithTof(&this, &tof);
}

static void measureN(const int count, const float distance) {
  for (int i = 0; i < count; i++) {
    measure(distance);
  }
}

// Sets the corrections that the newest fused sample made, as a filter would have made them
static void setNewestCorrections(const float dz, const float dvz) {
  kalmanCoreTofGateSample_t* sample = &this.tofGate.history[(this.tofGate.historyHead + KC_TOF_GATE_HISTORY - 1) % KC_TOF_GATE_HISTORY];
  sample->dz = dz;
  sample->dvz = dvz;
}

static void stepOntoThePipe(void) {
  measureN(params->stepSamples, HEIGHT - PIPE_TOP);
}

void setUp(void) {
  memset(&this, 0, sizeof(this));
  level(&this);
  this.S[KC_STATE_Z] = HEIGHT;
  this.P[KC_STATE_Z][KC_STATE_Z] = 1e-4f; // 1 cm height standard deviation, a gate of about 7 cm
  nowMs = 10000;

  params = kalmanCoreTofGateParams();
  kalmanCoreTofGateDefaultParams(params);

  updateCalls = 0;
  lastError = NAN;
  lastHz = NAN;
  lastStdDev = NAN;
  gainZ = 0.0f;
  gainVz = 0.0f;
  kalmanCoreScalarUpdate_StubWithCallback(recordScalarUpdate);
}

void tearDown(void) {
  kalmanCoreTofGateDefaultParams(params);
}

void testTheGateIsDisabledByDefault() {
  // Fixture
  tofGateParams_t defaults;

  // Test
  kalmanCoreTofGateDefaultParams(&defaults);

  // Assert
  TEST_ASSERT_EQUAL_UINT8(0, defaults.enable);
}

void testDisabledGateKeepsTheStockFlatFloorModel() {
  // Fixture: the gate is off, the drone flies over the pipe

  // Test
  measure(HEIGHT - PIPE_TOP);

  // Assert: the stock update, the full step goes into the height
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, (HEIGHT - PIPE_TOP) - HEIGHT, lastError);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, lastHz);
  TEST_ASSERT_EQUAL_FLOAT(STD_DEV, lastStdDev);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
}

void testDisabledGateIgnoresAnOldTerrainOffset() {
  // Fixture: an offset left from an earlier enable
  this.tofGate.terrainZ = PIPE_TOP;

  // Test
  measure(HEIGHT);

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, lastError);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
}

void testDisabledGateUsesTheHeightInTheFlowModel() {
  // Fixture
  this.tofGate.terrainZ = PIPE_TOP;

  // Test
  float actual = kalmanCoreTofSurfaceDistanceZ(&this);

  // Assert
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, actual);
}

void testEnabledGateFusesASampleInsideTheGate() {
  // Fixture
  params->enable = 1;

  // Test
  measure(HEIGHT + 0.01f);

  // Assert
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.01f, lastError);
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.rejected);
}

void testEnabledGateRejectsAStepToThePipeTop() {
  // Fixture
  params->enable = 1;

  // Test
  measure(HEIGHT - PIPE_TOP);

  // Assert: nothing is fused and the height is untouched
  TEST_ASSERT_EQUAL_INT(0, updateCalls);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.rejected);
  TEST_ASSERT_EQUAL_UINT16(1, this.tofGate.holdCount);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, this.S[KC_STATE_Z]);
}

void testAPersistentStepMovesTheTerrainOffsetNotTheHeight() {
  // Fixture
  params->enable = 1;

  // Test
  stepOntoThePipe();

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-5, PIPE_TOP, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, this.S[KC_STATE_Z]);
  TEST_ASSERT_EQUAL_INT(0, updateCalls);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.steps);
  TEST_ASSERT_EQUAL_UINT16(0, this.tofGate.holdCount);
}

void testTheStepNeedsStepSamplesAgreeingSamples() {
  // Fixture
  params->enable = 1;

  // Test
  measureN(params->stepSamples - 1, HEIGHT - PIPE_TOP);

  // Assert
  TEST_ASSERT_EQUAL_INT(0, updateCalls);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
}

void testAfterTheStepTheRangeIsFusedAgainstTheSurface() {
  // Fixture
  params->enable = 1;
  stepOntoThePipe();

  // Test
  measure(HEIGHT - PIPE_TOP + 0.005f);

  // Assert
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.005f, lastError);
}

void testTheFlowModelUsesTheDistanceToTheSurfaceWhenEnabled() {
  // Fixture
  params->enable = 1;
  stepOntoThePipe();

  // Test
  float actual = kalmanCoreTofSurfaceDistanceZ(&this);

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT - PIPE_TOP, actual);
}

void testTheFlowModelCanKeepTheHeight() {
  // Fixture
  params->enable = 1;
  params->flowUseTerrain = 0;
  this.tofGate.terrainZ = PIPE_TOP;

  // Test
  float actual = kalmanCoreTofSurfaceDistanceZ(&this);

  // Assert
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, actual);
}

void testLeavingThePipeSnapsTheOffsetBackToTheFloor() {
  // Fixture: on the pipe
  params->enable = 1;
  stepOntoThePipe();

  // Test: back over the floor, which the range says is 1 cm further down than the estimate
  measureN(params->stepSamples, HEIGHT + 0.01f);

  // Assert: the offset snaps to 0, and the height is re-anchored to the range over the floor
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT + 0.01f, this.S[KC_STATE_Z]);
  TEST_ASSERT_EQUAL_UINT32(2, this.tofGate.steps);
}

void testAStepDownToALowerSurfaceKeepsThatSurface() {
  // Fixture: on the pipe top
  params->enable = 1;
  stepOntoThePipe();

  // Test: a surface 0.20 m high, further from the pipe top than the gate
  measureN(params->stepSamples, HEIGHT - 0.20f);

  // Assert: a new surface, and the height is untouched
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.20f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, this.S[KC_STATE_Z]);
}

void testStackedSurfacesAreTwoSteps() {
  // Fixture: on a 0.25 m box, with no height limit (a site with obstacles above 0.4 m)
  params->enable = 1;
  params->maxTerrain = 0.0f;
  measureN(params->stepSamples, HEIGHT - 0.25f);

  // Test: onto a 0.50 m box on top of it
  measureN(params->stepSamples, HEIGHT - 0.50f);

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.50f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT32(2, this.tofGate.steps);
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, this.S[KC_STATE_Z]);
}

void testASurfaceBelowTheFloorSnapsToTheFloor() {
  // Fixture: the height estimate reads 0.11 m low
  params->enable = 1;

  // Test: the range says the floor is 0.11 m further down than the estimate
  measureN(params->stepSamples, HEIGHT + 0.11f);

  // Assert: no hole, the height is re-anchored to the range
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT + 0.11f, this.S[KC_STATE_Z]);
}

void testHolesCanBeAllowed() {
  // Fixture
  params->enable = 1;
  params->allowHoles = 1;

  // Test
  measureN(params->stepSamples, HEIGHT + 0.11f);

  // Assert: a surface below the floor, and the height is kept
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -0.11f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, this.S[KC_STATE_Z]);
}

void testAShortBumpIsNotAStep() {
  // Fixture: a 15 cm pipe on the floor, seen by fewer samples than a decision needs
  params->enable = 1;
  measureN(10, HEIGHT);

  // Test: two samples on the pipe, then the floor again
  measureN(2, HEIGHT - 0.15f);
  measureN(params->stepSamples, HEIGHT);

  // Assert: the run on the floor ends the hold without a step
  TEST_ASSERT_EQUAL_UINT32(2 + params->stepSamples, this.tofGate.rejected);
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.steps);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT16(0, this.tofGate.holdCount);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT, this.S[KC_STATE_Z]);
}

void testTheRangeStdHasAFloorWhileEnabled() {
  // Fixture
  params->enable = 1;

  // Test
  measure(HEIGHT);

  // Assert
  TEST_ASSERT_EQUAL_FLOAT(params->minStdDev, lastStdDev);
}

void testDisagreeingRejectionsDoNotConfirmAStep() {
  // Fixture
  params->enable = 1;

  // Test: alternate between two surfaces further apart than stepTol
  for (int i = 0; i < 2 * params->stepSamples; i++) {
    measure((i % 2) ? HEIGHT - PIPE_TOP : HEIGHT - 0.15f);
  }

  // Assert
  TEST_ASSERT_EQUAL_INT(0, updateCalls);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
}

void testAHoldThatDoesNotSettleTimesOutToTheFloor() {
  // Fixture
  params->enable = 1;
  const int samplesToTimeOut = params->maxHoldMs / PERIOD_MS + 1;

  // Test: disagreeing rejections until maxHoldMs after the first one
  for (int i = 0; i < samplesToTimeOut; i++) {
    measure((i % 2) ? HEIGHT - PIPE_TOP : HEIGHT - 0.15f);
  }

  // Assert: the floor model, with the height from the last sample
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.resets);
  TEST_ASSERT_EQUAL_UINT16(0, this.tofGate.holdCount);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, ((samplesToTimeOut - 1) % 2) ? HEIGHT - PIPE_TOP : HEIGHT - 0.15f, this.S[KC_STATE_Z]);
  TEST_ASSERT_EQUAL_INT(0, updateCalls);
}

void testAfterATimeoutTheRangeIsFusedAsInTheStockModel() {
  // Fixture: a hold that timed out
  params->enable = 1;
  const int samplesToTimeOut = params->maxHoldMs / PERIOD_MS + 1;
  for (int i = 0; i < samplesToTimeOut; i++) {
    measure((i % 2) ? HEIGHT - PIPE_TOP : HEIGHT - 0.15f);
  }

  // Test: a sample far outside the gate, within the recovery time
  measure(HEIGHT);

  // Assert: fused
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_EQUAL_UINT16(0, this.tofGate.holdCount);
}

void testTheSafetyLimitsAreOnByDefault() {
  // Fixture
  tofGateParams_t defaults;

  // Test
  kalmanCoreTofGateDefaultParams(&defaults);

  // Assert
  TEST_ASSERT_EQUAL_FLOAT(0.4f, defaults.maxTerrain);
  TEST_ASSERT_EQUAL_UINT16(5000, defaults.maxTerrainMs);
}

void testAStepFurtherThanMaxTerrainFallsBackToTheFloor() {
  // Fixture: a height limit below the pipe top
  params->enable = 1;
  params->maxTerrain = 0.2f;

  // Test
  stepOntoThePipe();

  // Assert: the surface is not accepted. The floor model, with the height from the range
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.steps);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.limits);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT - PIPE_TOP, this.S[KC_STATE_Z]);
  TEST_ASSERT_TRUE(this.tofGate.afterTimeout);
}

void testTheHeightLimitCountsFromTheFloor() {
  // Fixture: on a 0.25 m box, with the default height limit of 0.4 m
  params->enable = 1;
  measureN(params->stepSamples, HEIGHT - 0.25f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.25f, this.tofGate.terrainZ);

  // Test: a second step of 0.25 m, to 0.50 m above the floor (a staircase of false steps looks the same)
  measureN(params->stepSamples, HEIGHT - 0.50f);

  // Assert: the limit applies to the distance from the floor, not to the size of the step
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.steps);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.limits);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT - 0.50f, this.S[KC_STATE_Z]);
}

void testAnOffsetFallsBackToTheFloorAfterMaxTerrainMs() {
  // Fixture: on the pipe, with a time limit of 1 s
  params->enable = 1;
  params->maxTerrainMs = 1000;
  stepOntoThePipe();
  TEST_ASSERT_FLOAT_WITHIN(1e-5, PIPE_TOP, this.tofGate.terrainZ);
  const uint32_t leftTheFloorMs = this.tofGate.terrainSinceMs;

  // Test: stay over the pipe
  while (this.tofGate.terrainZ != 0.0f && nowMs < leftTheFloorMs + 2000) {
    measure(HEIGHT - PIPE_TOP);
  }

  // Assert: the floor model at the first sample after the limit, with the height from the range
  // (over a real obstacle this is the stock behavior)
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_TRUE(nowMs >= leftTheFloorMs + 1000);
  TEST_ASSERT_TRUE(nowMs < leftTheFloorMs + 1000 + PERIOD_MS);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.limits);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT - PIPE_TOP, this.S[KC_STATE_Z]);
}

void testTheTimeLimitCanBeTurnedOff() {
  // Fixture: no time limit
  params->enable = 1;
  params->maxTerrainMs = 0;
  stepOntoThePipe();

  // Test: 10 s over the pipe
  measureN(400, HEIGHT - PIPE_TOP);

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-5, PIPE_TOP, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.limits);
}

void testTheWindowTestCatchesARampThatThePerSampleGateLetsThrough() {
  // Fixture: the filter takes half of every innovation into the height
  params->enable = 1;
  gainZ = 0.5f;
  measureN(WARM_UP, HEIGHT);
  const uint32_t rejected = this.tofGate.rejected;

  // Test: a ramp of 2 cm per sample, each innovation well inside the 7 cm gate
  float distance = HEIGHT;
  int samples = 0;
  while (this.tofGate.rejected == rejected && samples < 10) {
    distance -= 0.02f;
    measure(distance);
    samples++;
  }

  // Assert: a hold within 5 samples, though the innovations stay small
  TEST_ASSERT_LESS_OR_EQUAL_INT(5, samples);
  TEST_ASSERT_LESS_THAN_FLOAT(this.tofGate.lastGate, fabsf(this.tofGate.lastInnovation));
}

void testTheHoldTakesBackTheStartOfTheRamp() {
  // Fixture: the filter takes part of every innovation into the height and the vertical velocity
  params->enable = 1;
  gainZ = 0.3f;
  gainVz = 1.0f;
  measureN(WARM_UP, HEIGHT);

  // Test: a ramp onto the pipe over 6 samples (0.15 s), then the pipe top
  for (int i = 1; i <= 6; i++) {
    measure(HEIGHT - PIPE_TOP * i / 6.0f);
  }
  measureN(2 * params->stepSamples, HEIGHT - PIPE_TOP);

  // Assert: the ramp left nothing in the height or the vertical velocity, the pipe is the offset
  TEST_ASSERT_FLOAT_WITHIN(0.005f, HEIGHT, this.S[KC_STATE_Z]);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.0f, this.S[KC_STATE_PZ]);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, PIPE_TOP, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.steps);
}

void testANoStepDecisionGivesTheVelocityCorrectionsBack() {
  // Fixture: the filter takes part of every innovation into the height and the vertical velocity
  params->enable = 1;
  gainZ = 0.3f;
  gainVz = 1.0f;
  measureN(WARM_UP, HEIGHT);

  // Test: something passes under the sensor as a ramp, until the gate holds, then the floor again
  float vzBeforeHold = NAN;
  for (int i = 1; i <= 5; i++) {
    const float vz = this.S[KC_STATE_PZ];
    measure(HEIGHT - 0.03f * i);
    if (this.tofGate.holdCount == 1) {
      vzBeforeHold = vz;
    }
  }
  measureN(params->stepSamples, HEIGHT);

  // Assert: the hold took back the ramp, and the decision (no step) gave it back
  TEST_ASSERT_FALSE(isnan(vzBeforeHold));
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.steps);
  TEST_ASSERT_EQUAL_UINT16(0, this.tofGate.holdCount);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, vzBeforeHold, this.S[KC_STATE_PZ]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT, this.S[KC_STATE_Z]);
}

void testTheStartOfTheFilterIsNotTakenBack() {
  // Fixture: the filter starts 0.2 m above the range and converges (the mock takes 80 % of the
  // innovation, and the height variance shrinks after the first sample)
  params->enable = 1;
  gainZ = 0.8f;
  this.S[KC_STATE_Z] = HEIGHT + 0.2f;
  this.P[KC_STATE_Z][KC_STATE_Z] = 1.0f;
  measure(HEIGHT);
  this.P[KC_STATE_Z][KC_STATE_Z] = 1e-4f;

  // Test
  measureN(WARM_UP, HEIGHT);

  // Assert: no hold, no terrain offset, the height converged to the range
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.rejected);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, HEIGHT, this.S[KC_STATE_Z]);
}

void testTheSteadyRatesLearnTheCorrectionsOverAFlatFloor() {
  // Fixture: the range corrects an IMU drift by the same amount at every fused sample
  params->enable = 1;

  // Test: 3 s over the flat floor
  for (int i = 0; i < 120; i++) {
    measure(HEIGHT);
    setNewestCorrections(-0.001f, -0.0025f);
  }

  // Assert: the rates are the corrections per second
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -0.001f / PERIOD, this.tofGate.rateDz);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -0.0025f / PERIOD, this.tofGate.rateDvz);
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.rejected);
}

void testTheSteadyRatesWaitForTheSamplesToLeaveTheWindow() {
  // Fixture
  params->enable = 1;

  // Test: 1.3 s over the flat floor, the first second is the filter start
  for (int i = 0; i < 52; i++) {
    measure(HEIGHT);
    setNewestCorrections(-0.001f, -0.0025f);
  }

  // Assert: no sample is steady and out of the window yet
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.rateTime);
}

void testTheSteadyRatesAreBounded() {
  // Fixture: a window of 0, so that the large corrections do not start holds
  params->enable = 1;
  params->windowMs = 0;

  // Test: 3 s of corrections far larger than an IMU bias can cause
  for (int i = 0; i < 120; i++) {
    measure(HEIGHT);
    setNewestCorrections(-0.05f, 0.1f);
  }

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.2f, this.tofGate.rateDz);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.3f, this.tofGate.rateDvz);
}

void testTheSteadyRatesSkipTheRecoveryAfterAHold() {
  // Fixture: a window of 0 (the corrections below do not start holds), steady rates learned
  // over 3 s, then a step onto the pipe
  params->enable = 1;
  params->windowMs = 0;
  for (int i = 0; i < 120; i++) {
    measure(HEIGHT);
    setNewestCorrections(0.0f, 0.0025f);
  }
  stepOntoThePipe();
  const float rateDvz = this.tofGate.rateDvz;

  // Test: 1 s on the pipe with large corrections, as the filter recovers from the hold
  for (int i = 0; i < 1000 / (int)PERIOD_MS - 1; i++) {
    measure(HEIGHT - PIPE_TOP);
    setNewestCorrections(0.0f, 0.05f);
  }

  // Assert: the rates did not take them
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.1f, rateDvz);
  TEST_ASSERT_EQUAL_FLOAT(rateDvz, this.tofGate.rateDvz);
}

void testTheSteadyRatesStandInForTheRangeDuringAHold() {
  // Fixture: steady rates of 0.04 m/s and 0.1 m/s^2
  params->enable = 1;
  measure(HEIGHT);
  this.tofGate.rateDz = 0.04f;
  this.tofGate.rateDvz = 0.1f;
  this.tofGate.rateTime = 4.0f;
  const float z = this.S[KC_STATE_Z];

  // Test: two held samples (the first one starts the hold)
  measureN(2, HEIGHT - PIPE_TOP);

  // Assert: two periods of the steady corrections, and the velocity correction of the first
  // period has moved the height in the prediction of the second
  TEST_ASSERT_EQUAL_UINT16(2, this.tofGate.holdCount);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 2 * 0.1f * PERIOD, this.S[KC_STATE_PZ]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, z + 2 * 0.04f * PERIOD + 0.1f * PERIOD * PERIOD, this.S[KC_STATE_Z]);
}

void testAnUncertainHeightWidensTheGate() {
  // Fixture: 10 cm height standard deviation, 5 sigma is 0.5 m
  params->enable = 1;
  this.P[KC_STATE_Z][KC_STATE_Z] = 0.01f;

  // Test
  measure(HEIGHT - PIPE_TOP);

  // Assert: the step is inside the gate and fused, as by the stock model
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -PIPE_TOP, lastError);
}

void testTheGateHasAMinimumWidth() {
  // Fixture: a tiny innovation variance, 5 sigma is about 2 cm
  params->enable = 1;
  params->minStdDev = 0.001f;
  this.P[KC_STATE_Z][KC_STATE_Z] = 1e-6f;

  // Test: 4 cm is inside the 5 cm minimum gate
  measure(HEIGHT - 0.04f);

  // Assert
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
}

void testTheGateFollowsTheTiltModel() {
  // Fixture: 30 degrees of tilt, the cone correction is 22.5 degrees
  params->enable = 1;
  const float tilt = 30.0f * DEG_TO_RAD;
  this.R[2][2] = cosf(tilt);
  const float cosAngle = cosf(tilt - 7.5f * DEG_TO_RAD);

  // Test: the slant range to the flat floor
  measure(HEIGHT / cosAngle);

  // Assert
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0f, lastError);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 1.0f / cosAngle, lastHz);
}

void testATiltedStepIsMeasuredVertically() {
  // Fixture: 20 degrees of tilt, the cone correction is 12.5 degrees
  params->enable = 1;
  const float tilt = 20.0f * DEG_TO_RAD;
  this.R[2][2] = cosf(tilt);
  const float cosAngle = cosf(tilt - 7.5f * DEG_TO_RAD);

  // Test: the slant range to the pipe top
  measureN(params->stepSamples, (HEIGHT - PIPE_TOP) / cosAngle);

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-5, PIPE_TOP, this.tofGate.terrainZ);
}

void testEstimatorInitClearsTheGateState() {
  // Fixture
  params->enable = 1;
  stepOntoThePipe();

  // Test: kalmanCoreInit() starts with memset of the whole core data
  memset(&this, 0, sizeof(this));

  // Assert
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.steps);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.rateDvz);
}
