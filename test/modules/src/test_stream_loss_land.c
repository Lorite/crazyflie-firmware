// File under test stream_loss_land.c
#include "stream_loss_land.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "unity.h"

#include "commander.h"   // @NO_MODULE (the priorities only, commander.c is not under test)

// What stream_loss_land.c uses (not under test)
static bool flying;
static int activePriority;
static int relaxCalls;
static int landCalls;
static float landHeight, landVelocity;
static bool landRelative;
static int callOrder;
static int relaxOrder, landOrder;

bool supervisorIsFlying(void) { return flying; }
int commanderGetActivePriority(void) { return activePriority; }
void commanderRelaxPriority(void) { relaxCalls++; relaxOrder = ++callOrder; }
int crtpCommanderHighLevelLandWithVelocity(const float height_m, const float velocity_m_s, bool relative) {
  landCalls++;
  landOrder = ++callOrder;
  landHeight = height_m;
  landVelocity = velocity_m_s;
  landRelative = relative;
  return 0;
}

static const uint32_t LOSS = 400;   // ticks are ms on the Crazyflie (configTICK_RATE_HZ 1000)

static setpoint_t positionSetpoint(uint32_t timestamp) {
  setpoint_t setpoint;
  memset(&setpoint, 0, sizeof(setpoint));
  setpoint.mode.x = modeAbs;
  setpoint.mode.y = modeAbs;
  setpoint.mode.z = modeAbs;
  setpoint.timestamp = timestamp;
  return setpoint;
}

void setUp(void) {
  flying = true;
  activePriority = COMMANDER_PRIORITY_CRTP;
  relaxCalls = landCalls = callOrder = relaxOrder = landOrder = 0;
}

void tearDown(void) {
  streamLossLandClear();   // leave the module idle for the next test
}

void testAStalePositionStreamWhileFlyingTriggers(void) {
  const setpoint_t setpoint = positionSetpoint(1000);
  TEST_ASSERT_TRUE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_CRTP, &setpoint, 1000 + LOSS + 1, LOSS));
}

void testAFreshStreamDoesNotTrigger(void) {
  const setpoint_t setpoint = positionSetpoint(1000);
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_CRTP, &setpoint, 1000 + LOSS, LOSS));
}

void testTheHighLevelCommanderDoesNotTrigger(void) {
  // After notifySetpointsStop or during a goTo the high-level commander has the priority, its setpoints are fresh
  const setpoint_t setpoint = positionSetpoint(1000);
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_HIGHLEVEL, &setpoint, 5000, LOSS));
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_LOWEST, &setpoint, 5000, LOSS));
}

void testAnAttitudeOrVelocityStreamKeepsTheSupervisorsBehavior(void) {
  setpoint_t attitude = positionSetpoint(1000);
  attitude.mode.x = modeDisable;
  attitude.mode.y = modeDisable;
  setpoint_t hover = positionSetpoint(1000);
  hover.mode.x = modeVelocity;
  hover.mode.y = modeVelocity;
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_CRTP, &attitude, 5000, LOSS));
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_CRTP, &hover, 5000, LOSS));
}

void testNotWhenDisabledOnTheGroundOrAlreadyLanding(void) {
  const setpoint_t setpoint = positionSetpoint(1000);
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(false, true, false, COMMANDER_PRIORITY_CRTP, &setpoint, 5000, LOSS));
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, false, false, COMMANDER_PRIORITY_CRTP, &setpoint, 5000, LOSS));
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, true, true, COMMANDER_PRIORITY_CRTP, &setpoint, 5000, LOSS));
}

void testTheAgeIsRightAcrossTheTickCounterWrap(void) {
  const setpoint_t setpoint = positionSetpoint(UINT32_MAX - 100);
  TEST_ASSERT_FALSE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_CRTP, &setpoint, 200, LOSS));
  TEST_ASSERT_TRUE(streamLossLandShouldTrigger(true, true, false, COMMANDER_PRIORITY_CRTP, &setpoint, 400, LOSS));
}

void testUpdateRelaxesThenLandsOnceFromWhereTheDroneIs(void) {
  const setpoint_t setpoint = positionSetpoint(1000);

  streamLossLandUpdate(&setpoint, 1000 + LOSS + 1);
  streamLossLandUpdate(&setpoint, 1000 + LOSS + 2);   // the next tick: no second landing

  TEST_ASSERT_TRUE(streamLossLandIsActive());
  TEST_ASSERT_EQUAL_INT(1, relaxCalls);
  TEST_ASSERT_EQUAL_INT(1, landCalls);
  TEST_ASSERT_LESS_THAN_INT(landOrder, relaxOrder);   // relax tells the planner the state the landing starts from
  TEST_ASSERT_EQUAL_FLOAT(0.05f, landHeight);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, landVelocity);
  TEST_ASSERT_FALSE(landRelative);
}

void testTheLatchHoldsAfterTheLandingUntilTheHostClearsIt(void) {
  const setpoint_t setpoint = positionSetpoint(1000);
  streamLossLandUpdate(&setpoint, 1000 + LOSS + 1);
  TEST_ASSERT_TRUE(streamLossLandIsActive());

  // Landed: a host that still streams its route must not make the drone take off again
  flying = false;
  streamLossLandUpdate(&setpoint, 9000);
  TEST_ASSERT_TRUE(streamLossLandIsActive());

  // notifySetpointsStop or a takeoff clears it
  streamLossLandClear();
  TEST_ASSERT_FALSE(streamLossLandIsActive());
  TEST_ASSERT_EQUAL_INT(1, landCalls);
}
