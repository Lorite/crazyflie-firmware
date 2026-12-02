// File under test commander.c
#include "commander.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "unity.h"

#include "FreeRTOS.h"
#include "queue.h"

// commanderGetInactivityTime() runs in the power manager task (priority 0), which shuts the
// Crazyflie down when the result exceeds PM_SYSTEM_SHUTDOWN_TIMEOUT (5 min) on battery.
// lastUpdate is stored by commanderGetSetpoint() in the stabilizer task (priority 5), which
// preempts the power manager at any instruction. These tests drive that interleaving
// deterministically with a fake tick counter and a hook that runs inside xTaskGetTickCount().

static uint32_t fakeTick;
static setpoint_t queuedSetpoint;
// When set, the next xTaskGetTickCount() call returns the current tick and then, before the
// caller can use the value, a tick passes and the stabilizer copies a setpoint set in that tick.
static bool preemptAfterTickRead;

static void stabilizerCopiesASetpointSetNow(void) {
  queuedSetpoint.timestamp = fakeTick;
  setpoint_t setpoint;
  state_t state;
  memset(&state, 0, sizeof(state));
  commanderGetSetpoint(&setpoint, &state);
}

uint32_t xTaskGetTickCount(void) {
  const uint32_t now = fakeTick;
  if (preemptAfterTickRead) {
    preemptAfterTickRead = false;
    fakeTick += 1;                       // the tick interrupt
    stabilizerCopiesASetpointSetNow();   // lastUpdate = now + 1
  }
  return now;
}

// The CRTP commanders used by commander.c (not under test)
void crtpCommanderInit(void) {}
void crtpCommanderHighLevelInit(void) {}
int crtpCommanderHighLevelStop(void) { return 0; }
void crtpCommanderHighLevelTellState(const state_t *state) { (void)state; }

// FreeRTOS queue functions used by commander.c
// commanderInit() creates two queues. The fake handle is the item size, so a peek copies the right item: the
// priority (an int) or the setpoint. A handle that was never created (NULL) is the setpoint queue, as before.
static int queuedPriority;

BaseType_t xQueuePeek(QueueHandle_t xQueue, void * const pvBuffer, TickType_t xTicksToWait) {
  (void)xTicksToWait;
  if ((uintptr_t)xQueue == sizeof(int)) {
    memcpy(pvBuffer, &queuedPriority, sizeof(queuedPriority));
  } else {
    memcpy(pvBuffer, &queuedSetpoint, sizeof(queuedSetpoint));
  }
  return pdTRUE;
}

static int queueSends;

BaseType_t xQueueGenericSend(QueueHandle_t xQueue, const void * const pvItemToQueue, TickType_t xTicksToWait, const BaseType_t xCopyPosition) {
  (void)xQueue; (void)pvItemToQueue; (void)xTicksToWait; (void)xCopyPosition;
  queueSends++;
  return pdPASS;
}

// stream_loss_land.c (not under test): a landing it started makes commanderSetSetpoint() drop streamed setpoints
static bool streamLossLandActive;
bool streamLossLandIsActive(void) { return streamLossLandActive; }

QueueHandle_t xQueueGenericCreateStatic(const UBaseType_t uxQueueLength, const UBaseType_t uxItemSize, uint8_t *pucQueueStorage, StaticQueue_t *pxStaticQueue, const uint8_t ucQueueType) {
  (void)uxQueueLength; (void)pucQueueStorage; (void)pxStaticQueue; (void)ucQueueType;
  return (QueueHandle_t)(uintptr_t)uxItemSize;
}

void setUp(void) {
  preemptAfterTickRead = false;
  memset(&queuedSetpoint, 0, sizeof(queuedSetpoint));
  queuedPriority = COMMANDER_PRIORITY_DISABLE;
  queueSends = 0;
  streamLossLandActive = false;
}

void tearDown(void) {
}

void testInactivityIsTheTimeSinceTheLastSetpoint(void) {
  // Fixture
  fakeTick = 5000;
  stabilizerCopiesASetpointSetNow();
  fakeTick += 250;

  // Test & Assert
  TEST_ASSERT_EQUAL_UINT32(250, commanderGetInactivityTime());
}

void testInactivityAcrossTheTickCounterWrap(void) {
  // Fixture
  fakeTick = UINT32_MAX - 10;
  stabilizerCopiesASetpointSetNow();
  fakeTick += 20;  // wraps to 9

  // Test & Assert
  TEST_ASSERT_EQUAL_UINT32(20, commanderGetInactivityTime());
}

void testNoHugeInactivityWhenASetpointArrivesBetweenTheTickReadAndTheLastUpdateRead(void) {
  // Fixture: a setpoint 1 ms ago
  fakeTick = 5000;
  stabilizerCopiesASetpointSetNow();
  fakeTick += 1;
  // The power manager is preempted right after it read the tick count. A tick passes and the
  // stabilizer stores lastUpdate = 5002 before the power manager reads it.
  preemptAfterTickRead = true;

  // Test
  const uint32_t actual = commanderGetInactivityTime();

  // Assert: a setpoint just arrived. Before the fix the result was 5001 - 5002 = 4294967295 ticks,
  // above PM_SYSTEM_SHUTDOWN_TIMEOUT, and pmTask() would call pmSystemShutdown().
  TEST_ASSERT_FALSE(preemptAfterTickRead);
  TEST_ASSERT_LESS_OR_EQUAL_UINT32(1, actual);
}

void testAStreamedSetpointIsQueuedNormally(void) {
  commanderInit();
  queueSends = 0;
  // Fixture
  setpoint_t setpoint;
  memset(&setpoint, 0, sizeof(setpoint));

  // Test
  commanderSetSetpoint(&setpoint, COMMANDER_PRIORITY_CRTP);

  // Assert
  TEST_ASSERT_GREATER_THAN_INT(0, queueSends);
}

void testAStreamedSetpointIsDroppedWhileALostStreamLands(void) {
  commanderInit();
  queueSends = 0;
  // Fixture: stream_loss_land.c handed a lost stream to a high-level landing, and the link came back
  setpoint_t setpoint;
  memset(&setpoint, 0, sizeof(setpoint));
  streamLossLandActive = true;

  // Test
  commanderSetSetpoint(&setpoint, COMMANDER_PRIORITY_CRTP);

  // Assert: neither the setpoint nor the priority changed, so the landing goes on
  TEST_ASSERT_EQUAL_INT(0, queueSends);
}

void testTheLandingItselfIsNotDropped(void) {
  commanderInit();
  queueSends = 0;
  // Fixture
  setpoint_t setpoint;
  memset(&setpoint, 0, sizeof(setpoint));
  streamLossLandActive = true;

  // Test
  commanderSetSetpoint(&setpoint, COMMANDER_PRIORITY_HIGHLEVEL);

  // Assert
  TEST_ASSERT_GREATER_THAN_INT(0, queueSends);
}
