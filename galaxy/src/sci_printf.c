#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "sci_printf.h"

#define DEBUG
//#undef DEBUG
#ifdef DEBUG
#define DBG(x...) sci_printf(x)
#else
#define DBG(x...)
#endif

void inline my_usleep( void )
{
    int i=0;
    for(i=0;i<0x10000;i++);
}

void inline wait_forever( void )
{
	while(1);
}

void sciDisplayText(sciBASE_t *sci, uint8 *text,uint32 length)
{
	while(length--)
	{
		while ((UART->FLR & 0x4) == 4); /* wait until busy */
		sciSendByte(sci,*text++);      /* send out text   */
	};
}

int32_t sci_vprintf(const char* format, va_list argList)
{
	char str1[MAX_BUFFER_LEN];
	int length1 = -1;

	length1 = vsnprintf(str1, sizeof(str1), format, argList);

	if(length1 > 0) {
		// According to the C stdlib about vsnprintf:
		// If the resulting string would be longer than n-1 characters, the
		// remaining characters are discarded and not stored, but counted
		// for the value returned by the function.
		// In consequence we need to trim the value if larger than buffer.
		if(length1 > sizeof(str1)) {
			length1 = sizeof(str1);
		}
		sciDisplayText(UART, (uint8_t*)str1, length1);
	}
	return length1;
}

int32_t sci_printf(const char* format, ...)
{
	int length = -1;
	va_list argList;
	va_start(argList, format);
	length = sci_vprintf(format, argList);
	va_end(argList);

	return length;
}

void hexDump(char *desc, void *addr, int len) 
{
	int i;
	unsigned char buff[17];
	unsigned char *pc = (unsigned char*)addr;

	// Output description if given.
	if (desc != NULL)
		DBG ("%s:\n", desc);

	// Process every byte in the data.
	for (i = 0; i < len; i++) {
		// Multiple of 16 means new line (with line offset).

		if ((i % 16) == 0) {
			// Just don't print ASCII for the zeroth line.
			if (i != 0)
				DBG("  %s\n", buff);

			// Output the offset.
			DBG("  %04X ", i);
		}

		// Now the hex code for the specific character.
		DBG(" %02X", pc[i]);

		// And store a printable ASCII character for later.
		if ((pc[i] < 0x20) || (pc[i] > 0x7e)) {
			buff[i % 16] = '.';
		} else {
			buff[i % 16] = pc[i];
		}

		buff[(i % 16) + 1] = '\0';
	}

	// Pad out last line if not exactly 16 characters.
	while ((i % 16) != 0) {
		DBG("   ");
		i++;
	}

	// And print the final ASCII bit.
	DBG("  %s\n", buff);
}
