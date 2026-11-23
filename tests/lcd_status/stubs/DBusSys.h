#ifndef TEST_DBUSSYS_H
#define TEST_DBUSSYS_H
#include "main.h"
typedef struct { uint16_t online; struct { int16_t ch[16]; } rc; } TestRemote_t;
extern TestRemote_t remoter;
#endif
