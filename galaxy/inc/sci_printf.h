#ifndef __SCI_PRINTF_H__
#define __SCI_PRINTF_H__

#include "HL_sci.h"
#if 0
//For HDK Board
#define UART            sciREG1 //sciREG1                         // ���� sci �˿ڼĴ���
#else
//For YH Board
#define UART            sciREG3 //sciREG1                         // ���� sci �˿ڼĴ���
#endif

#define MAX_BUFFER_LEN  512

void sciDisplayText(sciBASE_t *sci, uint8 *text,uint32 length);
int32_t sci_printf(const char* format, ...);
void hexDump(char *desc, void *addr, int len);

#endif
