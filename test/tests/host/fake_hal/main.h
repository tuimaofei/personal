#ifndef MAIN_H
#define MAIN_H
#include "stm32f4xx_hal.h"
extern GPIO_TypeDef fake_cs_port;
#define ICM45686_CS_GPIO_Port (&fake_cs_port)
#define ICM45686_CS_Pin 4U
#endif
