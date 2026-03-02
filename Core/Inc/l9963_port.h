#ifndef L9963_PORT_H
#define L9963_PORT_H

#include "L9963E_interface.h"

L9963E_IfTypeDef L9963_PORT_BuildInterface(void);

/*
 * BNE mode:
 * 0 = normal read
 * 1 = inverted read
 * 2 = force high (diagnostic fallback)
 */
void L9963_PORT_SetBneMode(uint8_t mode);
uint8_t L9963_PORT_GetBneMode(void);

#endif
