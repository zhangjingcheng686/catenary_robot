#ifndef TEST_MOTOR_DM_H
#define TEST_MOTOR_DM_H
#include <stdint.h>
#include <stdbool.h>
typedef struct { uint32_t unused; } DM_motor_t;
typedef enum { CAN1_PORT, CAN2_PORT, CAN3_PORT } can_port_t;
#endif
