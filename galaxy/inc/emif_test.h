#define TMS570LC43
#if defined (RM57) || defined (TMS570LC43)
#include "HL_het.h"
#include "HL_emif.h"
#include "HL_gio.h"
#include "HL_sci.h"
#include "HL_system.h"
#include "HL_sys_common.h"
#include "HL_sys_core.h"
#include "HL_sys_mpu.h"
#else
#include "het.h"
#include "emif.h"
#include "sci.h"
#include "gio.h"
#include "system.h"
#include "sys_common.h"
#include "sys_core.h"
#include "sys_mpu.h"
#endif


#define SDRAM_BASE              0x80000000//((volatile uint32_t*)0x80000000)  // SDRAM ��ʼ��ַ
#define MRAM1_BASE              0x60000000//((volatile uint32_t*)0x60000000)  // MRAM ��ʼ��ַ
#define FLASH1_BASE             0x00180020//((volatile uint32_t*)0x80000000)  // FLASH1 ��ʼ��ַ
#define FLASH_RAM_BASE          0x08019000//((volatile uint32_t*)0x80000000)  // FLASH1 ��ʼ��ַ
#define WAIT_TIMEOUT            0x100000   //Timeout=1.003 seconds

#define ASYNC_CS0_BASE_ADDRESS 0x80000000
#define ASYNC_CS0_TAIL_ADDRESS 0x87FFFFFE

#define ASYNC_CS2_BASE_ADDRESS 0x60000000
#define ASYNC_CS2_TAIL_ADDRESS 0x63FFFFFF

#define ASYNC_CS3_BASE_ADDRESS 0x64000000
#define ASYNC_CS3_TAIL_ADDRESS 0x67FFFFFF

#define ASYNC_CS4_BASE_ADDRESS 0x68000000
#define ASYNC_CS4_TAIL_ADDRESS 0x6BFFFFFF

#define MRAM_SIZE (1*1024*1024*4)
#define SDRAM_SIZE (1*1024*1024*32)

#define MRAM1_BASE_ADDRESS ASYNC_CS2_BASE_ADDRESS
#define MRAM1_TAIL_ADDRESS (MRAM1_BASE_ADDRESS + MRAM_SIZE - 1)

//#define MRAM2_BASE_ADDRESS ASYNC_CS3_BASE_ADDRESS
//#define MRAM2_TAIL_ADDRESS (MRAM2_BASE_ADDRESS + MRAM_SIZE - 1)

#define SDRAM_BASE_ADDRESS ASYNC_CS0_BASE_ADDRESS
#define SDRAM_TAIL_ADDRESS (SDRAM_BASE_ADDRESS + SDRAM_SIZE - 1)

int parse_string_emif(const char *buffer);
void download2update(uint32 appxaddr, uint8_t chn, uint32_t total_len);
void run_test( void );
int memtest(int start_addr, int end_addr, int addr_inc, int pattern_out);
int run_memtest1(int end_addr, int data);
int run_memtest2(int end_addr, int data);
int run_memtest3(int end_addr, int data);
void run_test( void );
void jump_load_app(uint32 appxaddr);
int fpga_rs422_r(uint8_t chn);

