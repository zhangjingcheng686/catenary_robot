#include "cmsis_os2.h"
typedef void *QueueHandle_t;
int xQueueOverwrite(QueueHandle_t queue, const void *message);
