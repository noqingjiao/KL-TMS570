/*
 * rti_delay.h
 *
 *  Created by: liubofei
 *      Author:
 */

#ifndef INCLUDE_RTI_DELAY_H_
#define INCLUDE_RTI_DELAY_H_

#include "HL_rti.h"

uint32 rtiGetMyTick(uint32 compare);
void rtiDelay_ms(uint32_t msec);
void rtiDelay_us(uint32_t msec);

#endif /* INCLUDE_RTI_DELAY_H_ */
