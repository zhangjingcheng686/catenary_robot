#ifndef HOST_TEST_OS_H
#define HOST_TEST_OS_H
#include <stdint.h>
typedef void *osThreadId_t;
typedef void *osMessageQueueId_t;
#define osFlagsWaitAny 0U
#define osOK 0
int osMessageQueueGet(osMessageQueueId_t queue, void *message, uint8_t *priority, uint32_t timeout);
uint32_t osMessageQueueGetCapacity(osMessageQueueId_t queue);
uint32_t osMessageQueueGetMsgSize(osMessageQueueId_t queue);
osThreadId_t osThreadGetId(void);
uint32_t osThreadGetStackSpace(osThreadId_t thread);
uint32_t osThreadFlagsSet(osThreadId_t thread, uint32_t flags);
uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout);
void osDelay(uint32_t ticks);
#endif
