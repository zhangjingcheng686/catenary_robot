#ifndef TEST_CMSIS_OS2_H
#define TEST_CMSIS_OS2_H
#include <stdint.h>
typedef void *osMessageQueueId_t;
typedef void *osThreadId_t;
#define osOK 0
int osMessageQueueGet(osMessageQueueId_t queue, void *message, uint8_t *priority, uint32_t timeout);
osThreadId_t osThreadGetId(void);
uint32_t osThreadGetStackSpace(osThreadId_t thread);
#endif
