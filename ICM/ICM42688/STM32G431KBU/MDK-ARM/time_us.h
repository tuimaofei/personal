#ifndef __TIME_US_H
#define __TIME_US_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

void TimeUs_Init(void);
uint32_t TimeUs_Get(void);

#ifdef __cplusplus
}
#endif

#endif /* __TIME_US_H */
