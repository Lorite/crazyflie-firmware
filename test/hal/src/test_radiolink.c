// File under test radiolink.c
// @BUILD_LIB RADIOLINK
#include "radiolink.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "unity.h"
#include "mock_syslink.h"
#include "mock_configblock.h"
#include "mock_ledseq.h"
#include "mock_crtp.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "autoconf.h"

#ifdef CONFIG_DEBUG_QUEUE_MONITOR
// allyesconfig (CI kbuild-targets) enables the queue monitor, and radiolinkInit() registers its
// queues with it. The test links all of radiolink.c, so it provides the registration as a no-op.
void qmRegisterQueue(xQueueHandle* xQueue, char* fileName, char* queueName) {
  (void)xQueue;
  (void)fileName;
  (void)queueName;
}
#endif

// The link is "connected" while a radio packet arrived less than RADIO_ACTIVITY_TIMEOUT_MS ago.
// radiolinkIsConnected() runs in the caller's task (log.c calls it through crtpIsConnected() from
// the worker task, priority 2), while radiolinkSyslinkDispatch() stores lastPacketTick in the
// syslink task (priority 3), which preempts the caller. These tests drive that interleaving
// deterministically with a fake tick counter and a hook that runs inside xTaskGetTickCount().

// LED sequences referenced by radiolink.c (ledseq.c is mocked)
ledseqContext_t seq_linkUp;
ledseqContext_t seq_linkDown;

static uint32_t fakeTick;
// When set, the next xTaskGetTickCount() call returns the current tick and then, before the
// caller can use the value, a tick passes and the syslink task dispatches one radio packet.
static bool preemptAfterTickRead;

static void dispatchRadioPacket(void) {
  SyslinkPacket slp;
  memset(&slp, 0, sizeof(slp));
  slp.type = SYSLINK_RADIO_RAW;
  slp.length = 2;
  radiolinkSyslinkDispatch(&slp);
}

uint32_t xTaskGetTickCount(void) {
  const uint32_t now = fakeTick;
  if (preemptAfterTickRead) {
    preemptAfterTickRead = false;
    fakeTick += 1;          // the tick interrupt
    dispatchRadioPacket();  // the syslink task stores lastPacketTick = now + 1
  }
  return now;
}

// FreeRTOS queue functions used by radiolink.c (the queues are never created in these tests)
BaseType_t xQueueGenericSend(QueueHandle_t xQueue, const void * const pvItemToQueue, TickType_t xTicksToWait, const BaseType_t xCopyPosition) {
  (void)xQueue; (void)pvItemToQueue; (void)xTicksToWait; (void)xCopyPosition;
  return pdPASS;
}

BaseType_t xQueueReceive(QueueHandle_t xQueue, void * const pvBuffer, TickType_t xTicksToWait) {
  (void)xQueue; (void)pvBuffer; (void)xTicksToWait;
  return pdFALSE;
}

BaseType_t xQueueGenericReset(QueueHandle_t xQueue, BaseType_t xNewQueue) {
  (void)xQueue; (void)xNewQueue;
  return pdPASS;
}

QueueHandle_t xQueueGenericCreateStatic(const UBaseType_t uxQueueLength, const UBaseType_t uxItemSize, uint8_t *pucQueueStorage, StaticQueue_t *pxStaticQueue, const uint8_t ucQueueType) {
  (void)uxQueueLength; (void)uxItemSize; (void)pucQueueStorage; (void)pxStaticQueue; (void)ucQueueType;
  return (QueueHandle_t)1;
}

static bool isConnected(void) {
  return radiolinkGetLink()->isConnected();
}

void setUp(void) {
  preemptAfterTickRead = false;
  ledseqRun_IgnoreAndReturn(true);
  syslinkSendPacket_IgnoreAndReturn(true);
}

void tearDown(void) {
}

void testConnectedRightAfterAPacket(void) {
  // Fixture
  fakeTick = 5000;
  dispatchRadioPacket();

  // Test & Assert
  TEST_ASSERT_TRUE(isConnected());
}

void testDisconnectedAfterTheTimeout(void) {
  // Fixture
  fakeTick = 5000;
  dispatchRadioPacket();
  fakeTick += M2T(CONFIG_RADIO_ACTIVITY_TIMEOUT_MS);

  // Test & Assert
  TEST_ASSERT_FALSE(isConnected());
}

void testConnectedJustBeforeTheTimeout(void) {
  // Fixture
  fakeTick = 5000;
  dispatchRadioPacket();
  fakeTick += M2T(CONFIG_RADIO_ACTIVITY_TIMEOUT_MS) - 1;

  // Test & Assert
  TEST_ASSERT_TRUE(isConnected());
}

void testConnectedAcrossTheTickCounterWrap(void) {
  // Fixture
  fakeTick = UINT32_MAX - 10;
  dispatchRadioPacket();
  fakeTick += 20;  // wraps to 9

  // Test & Assert
  TEST_ASSERT_TRUE(isConnected());
}

void testConnectedWhenAPacketArrivesBetweenTheTickReadAndTheLastPacketRead(void) {
  // Fixture: a healthy link, the last packet 1 ms ago
  fakeTick = 5000;
  dispatchRadioPacket();
  fakeTick += 1;
  // The caller is preempted right after it read the tick count. A tick passes and the
  // syslink task stores lastPacketTick = 5002 before the caller reads it.
  preemptAfterTickRead = true;

  // Test
  const bool actual = isConnected();

  // Assert: a packet just arrived, so the link is connected. Before the fix the caller computed
  // 5001 - 5002 = 4294967295 on unsigned ticks, reported "not connected", and log.c deleted
  // every log block (logRunBlock: logReset() and crtpReset()).
  TEST_ASSERT_FALSE(preemptAfterTickRead);
  TEST_ASSERT_TRUE(actual);
}
