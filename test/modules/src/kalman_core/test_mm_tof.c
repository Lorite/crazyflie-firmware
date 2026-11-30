// File under test mm_tof.c (downward range gate, Lorite #127)
#include "mm_tof.h"

#include <string.h>
#include <math.h>

#include "unity.h"

#include "mock_kalman_core.h"

// The mocked kalmanCoreScalarUpdate() does not change the state, so the drone
// height stays where the test puts it. The callback records what the update
// was asked to do.
static int updateCalls;
static float lastError;
static float lastHz;
static float lastStdDev;

static void recordScalarUpdate(kalmanCoreData_t* actualThis, arm_matrix_instance_f32* Hm, float error, float stdMeasNoise, int cmock_num_calls) {
  (void)actualThis;
  (void)cmock_num_calls;
  updateCalls++;
  lastError = error;
  lastHz = Hm->pData[KC_STATE_Z];
  lastStdDev = stdMeasNoise;
}

static kalmanCoreData_t this;
static tofGateParams_t* params;

static const float HEIGHT = 1.0f;     // drone height above the floor [m]
static const float PIPE_TOP = 0.31f;  // top of pipe 2 of the Paper 3 arena [m]
static const float STD_DEV = 0.0025f; // the zranger2 noise model at 1 m [m]

static void level(kalmanCoreData_t* data) {
  memset(data->R, 0, sizeof(data->R));
  data->R[0][0] = 1.0f;
  data->R[1][1] = 1.0f;
  data->R[2][2] = 1.0f;
}

static void measure(const float distance) {
  tofMeasurement_t tof = {.timestamp = 0, .distance = distance, .stdDev = STD_DEV};
  kalmanCoreUpdateWithTof(&this, &tof);
}

void setUp(void) {
  memset(&this, 0, sizeof(this));
  level(&this);
  this.S[KC_STATE_Z] = HEIGHT;
  this.P[KC_STATE_Z][KC_STATE_Z] = 1e-4f; // 1 cm height standard deviation

  params = kalmanCoreTofGateParams();
  kalmanCoreTofGateDefaultParams(params);

  updateCalls = 0;
  lastError = NAN;
  lastHz = NAN;
  lastStdDev = NAN;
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
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, this.S[KC_STATE_Z]);
}

void testAPersistentStepMovesTheTerrainOffsetNotTheHeight() {
  // Fixture
  params->enable = 1;

  // Test
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }

  // Assert: the last sample confirms the step and is fused against the pipe top
  TEST_ASSERT_FLOAT_WITHIN(1e-5, PIPE_TOP, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0f, lastError);
  TEST_ASSERT_EQUAL_UINT32(1, this.tofGate.steps);
}

void testTheStepNeedsStepSamplesAgreeingSamples() {
  // Fixture
  params->enable = 1;

  // Test
  for (int i = 0; i < params->stepSamples - 1; i++) {
    measure(HEIGHT - PIPE_TOP);
  }

  // Assert
  TEST_ASSERT_EQUAL_INT(0, updateCalls);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
}

void testAfterTheStepTheRangeIsFusedAgainstTheSurface() {
  // Fixture
  params->enable = 1;
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }
  updateCalls = 0;

  // Test
  measure(HEIGHT - PIPE_TOP + 0.005f);

  // Assert
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.005f, lastError);
}

void testTheFlowModelUsesTheDistanceToTheSurfaceWhenEnabled() {
  // Fixture
  params->enable = 1;
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }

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
  // Fixture: on the pipe, with the height estimate 1 cm off
  params->enable = 1;
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }
  updateCalls = 0;

  // Test: back over the floor, which the range says is 1 cm further down than the estimate
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT + 0.01f);
  }

  // Assert: the offset snaps to 0, and the height is re-anchored to the range over the floor
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT + 0.01f, this.S[KC_STATE_Z]);
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0f, lastError);
  TEST_ASSERT_EQUAL_UINT32(2, this.tofGate.steps);
}

void testLeavingAnObstacleReAnchorsTheHeightThatTookPartOfTheEdge() {
  // Fixture: on the pipe, then the height estimate took 0.08 m of a slow exit ramp as a climb
  params->enable = 1;
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }
  this.S[KC_STATE_Z] = HEIGHT + 0.08f;

  // Test: back over the floor, the drone is still at HEIGHT
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT);
  }

  // Assert: the implied surface (0.08 m) is nearer to the floor than to the pipe top, so it is
  // the floor, and the height goes back to the range
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT, this.S[KC_STATE_Z]);
}

void testTheRangeTellsTheExitWhenTheHeightDriftedFar() {
  // Fixture: on the pipe, then the height estimate drifted 0.2 m up (a false climb from a
  // slow exit ramp, integrated while the gate rejected the rest of the ramp)
  params->enable = 1;
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }
  this.S[KC_STATE_Z] = HEIGHT + 0.2f;

  // Test: back over the floor
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT);
  }

  // Assert: the implied surface (0.2 m) is nearer to the pipe top than to the floor, but the
  // range grew by the whole pipe height since the step onto the pipe, so it is the floor
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT, this.S[KC_STATE_Z]);
}

void testAStepDownToALowerSurfaceKeepsThatSurface() {
  // Fixture: on the pipe top
  params->enable = 1;
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }

  // Test: a surface 0.20 m high, nearer to the pipe top than to the floor, and further from
  // the pipe top than the gate
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - 0.20f);
  }

  // Assert: a new surface, and the height is untouched
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.20f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_FLOAT(HEIGHT, this.S[KC_STATE_Z]);
}

void testASurfaceBelowTheFloorSnapsToTheFloor() {
  // Fixture: the height estimate took a slow edge and reads 0.11 m low
  params->enable = 1;

  // Test: the range says the floor is 0.11 m further down than the estimate
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT + 0.11f);
  }

  // Assert: no hole, the height is re-anchored to the range (the 0.11 m goes back into it)
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, HEIGHT + 0.11f, this.S[KC_STATE_Z]);
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0f, lastError);
}

void testHolesCanBeAllowed() {
  // Fixture
  params->enable = 1;
  params->allowHoles = 1;

  // Test
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT + 0.11f);
  }

  // Assert
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -0.11f, this.tofGate.terrainZ);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0f, lastError);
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

void testALongHoldReBasesOnTheCurrentRun() {
  // Fixture
  params->enable = 1;

  // Test: disagreeing rejections until maxHoldSamples
  for (int i = 0; i < params->maxHoldSamples; i++) {
    measure((i % 2) ? HEIGHT - PIPE_TOP : HEIGHT - 0.15f);
  }

  // Assert: the offset re-bases on the latest run (one sample, the pipe top), and that sample is fused
  TEST_ASSERT_FLOAT_WITHIN(1e-5, PIPE_TOP, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_INT(1, updateCalls);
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

void testEstimatorInitClearsTheGateState() {
  // Fixture
  params->enable = 1;
  for (int i = 0; i < params->stepSamples; i++) {
    measure(HEIGHT - PIPE_TOP);
  }

  // Test: kalmanCoreInit() starts with memset of the whole core data
  memset(&this, 0, sizeof(this));

  // Assert
  TEST_ASSERT_EQUAL_FLOAT(0.0f, this.tofGate.terrainZ);
  TEST_ASSERT_EQUAL_UINT32(0, this.tofGate.steps);
}
