// File under test mm_drag_acc.c
#include "mm_drag_acc.h"

#include <math.h>
#include <string.h>
#include "unity.h"

#include "mock_kalman_core.h"

#define MAX_CALLS 4
static kalmanCoreData_t this;
static kalmanCoreParams_t params;
static dragAccState_t state;
static int nCalls;
static float callH[MAX_CALLS][KC_STATE_DIM];
static float callError[MAX_CALLS];
static float callStd[MAX_CALLS];

static void recordScalarUpdate(kalmanCoreData_t* actualThis, arm_matrix_instance_f32* Hm, float error, float std, int cmock_num_calls) {
  TEST_ASSERT_EQUAL_PTR(&this, actualThis);
  TEST_ASSERT_EQUAL_UINT16(1, Hm->numRows);
  TEST_ASSERT_EQUAL_UINT16(KC_STATE_DIM, Hm->numCols);
  (void)cmock_num_calls;
  if (nCalls < MAX_CALLS) {  // long runs only count the calls
    memcpy(callH[nCalls], Hm->pData, sizeof(callH[0]));
    callError[nCalls] = error;
    callStd[nCalls] = std;
  }
  nCalls++;
}

void setUp(void) {
  memset(&this, 0, sizeof(this));
  memset(&params, 0, sizeof(params));
  nCalls = 0;
  params.dragB_x = 0.4f;
  params.dragB_y = 0.5f;
  kalmanCoreDragAccInit(&state, 0.0f, 0.0f);
  kalmanCoreScalarUpdate_StubWithCallback(recordScalarUpdate);
}

void tearDown(void) {
}

// Feed constant acceleration every 10 ms from t0 until (and including) t1.
static int feed(float ax, float ay, uint32_t t0, uint32_t t1, bool inView) {
  Axis3f acc = {.x = ax, .y = ay, .z = 9.81f};
  int updates = 0;
  for (uint32_t t = t0; t <= t1; t += 10) {
    updates += kalmanCoreUpdateWithDragAcc(&this, &params, &state, &acc, t, inView, 0.1f, 5.0f) ? 1 : 0;
  }
  return updates;
}

void testThatNothingIsUpdatedBeforeTheWindowIsComplete() {
  TEST_ASSERT_EQUAL_INT(0, feed(0.1f, 0.2f, 1000, 1090, false));
  TEST_ASSERT_EQUAL_INT(0, nCalls);
}

void testThatTheWindowMeanUpdatesPxAndPyWithTheDragModel() {
  // Fixture
  this.S[KC_STATE_PX] = 0.5f;
  this.S[KC_STATE_PY] = -1.0f;
  state.bias[0] = 0.05f;
  state.bias[1] = -0.02f;

  // Test
  TEST_ASSERT_EQUAL_INT(1, feed(-0.3f, 0.6f, 1000, 1100, false));

  // Assert: h = -c on the velocity, error = (a - b) - (-c v), bias frozen while out of view
  TEST_ASSERT_EQUAL_INT(2, nCalls);
  TEST_ASSERT_EQUAL_FLOAT(-0.4f, callH[0][KC_STATE_PX]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, callH[0][KC_STATE_PY]);
  TEST_ASSERT_EQUAL_FLOAT(-0.5f, callH[1][KC_STATE_PY]);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, callH[1][KC_STATE_PX]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, (-0.3f - 0.05f) + 0.4f * 0.5f, callError[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, (0.6f + 0.02f) + 0.5f * -1.0f, callError[1]);
  TEST_ASSERT_EQUAL_FLOAT(0.1f, callStd[0]);
  TEST_ASSERT_EQUAL_FLOAT(0.05f, state.bias[0]);
  TEST_ASSERT_EQUAL_FLOAT(-0.02f, state.bias[1]);
  TEST_ASSERT_EQUAL_UINT16(1, state.updates);
}

void testThatTheBiasLearnsTheModelResidualOnlyInView() {
  // Fixture: hover at v = 0 with a constant x/y reading, so the residual is the reading itself
  // Test: 10 s in view, two time constants
  feed(0.2f, -0.1f, 1000, 11000, true);

  // Assert: 1 - exp(-2) of the way, within the discretisation of 0.1 s steps
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.2f * (1.0f - expf(-2.0f)), state.bias[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -0.1f * (1.0f - expf(-2.0f)), state.bias[1]);

  // Test: out of view, the bias holds
  const float bx = state.bias[0];
  feed(1.0f, 1.0f, 11010, 13000, false);
  TEST_ASSERT_EQUAL_FLOAT(bx, state.bias[0]);
}

void testThatAZeroDragCoefficientSkipsTheAxis() {
  params.dragB_x = 0.0f;
  TEST_ASSERT_EQUAL_INT(1, feed(0.1f, 0.1f, 1000, 1100, false));
  TEST_ASSERT_EQUAL_INT(1, nCalls);
  TEST_ASSERT_EQUAL_FLOAT(-0.5f, callH[0][KC_STATE_PY]);
}

void testThatZeroDragOnBothAxesDoesNothing() {
  params.dragB_x = 0.0f;
  params.dragB_y = 0.0f;
  TEST_ASSERT_EQUAL_INT(0, feed(0.1f, 0.1f, 1000, 2000, true));
  TEST_ASSERT_EQUAL_INT(0, nCalls);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, state.bias[0]);
}

void testThatPauseDropsTheOpenWindow() {
  feed(5.0f, 5.0f, 1000, 1050, false);
  kalmanCoreDragAccPause(&state);
  feed(0.1f, 0.0f, 3000, 3100, false);
  TEST_ASSERT_EQUAL_INT(2, nCalls);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.1f, callError[0]);
}
