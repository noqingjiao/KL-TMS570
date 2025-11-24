#include "HL_emif.h"
#include "HL_gio.h"
#include "HL_pinmux.h"
#include "HL_sys_common.h"
#include "HL_sys_mpu.h"

/* USER CODE BEGIN (1) */

#define ASYNC_CS2_BASE_ADDRESS 0x60000000
#define ASYNC_CS2_TAIL_ADDRESS 0x63FFFFFF

#define ASYNC_CS3_BASE_ADDRESS 0x64000000
#define ASYNC_CS3_TAIL_ADDRESS 0x67FFFFFF

#define ASYNC_CS4_BASE_ADDRESS 0x68000000
#define ASYNC_CS4_TAIL_ADDRESS 0x6BFFFFFF

#define MRAM_SIZE (1*1024*1024*4)

#define MRAM1_BASE_ADDRESS ASYNC_CS2_BASE_ADDRESS
#define MRAM1_TAIL_ADDRESS (MRAM1_BASE_ADDRESS + MRAM_SIZE - 1)

#define MRAM2_BASE_ADDRESS ASYNC_CS3_BASE_ADDRESS
#define MRAM2_TAIL_ADDRESS (MRAM2_BASE_ADDRESS + MRAM_SIZE - 1)

#define XY_03
#define DEBUG_OPEN

#if defined(DEBUG_OPEN)
    #define dbug_log(...)     sci_printf("DEBUG: "__VA_ARGS__)
#else
    #define dbug_log(...)
#endif

int memtest(int start_addr, int end_addr, int addr_inc, int pattern_out);
int run_memtest1();
int run_memtest2();
void thread_1(void);
