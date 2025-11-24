#ifndef GALAXY_INC_MCU_UPDATE_H_
#define GALAXY_INC_MCU_UPDATE_H_

#include "emif_test.h"

#define  IMAGE_LEN_REG       (MRAM1_BASE+0x3000)
#define  BOOTLOADER_CRC_REG  (MRAM1_BASE+0x3004)
#define  BOOT_CNT_REG        (MRAM1_BASE+0x3008)
#define  IMAGE_SRC_REG       (MRAM1_BASE+0x300C)
#define  IMAGE_ADDR0         (MRAM1_BASE+0x100000)
#define  IMAGE_ADDR1         (MRAM1_BASE+0x14B000)
#define  IMAGE_ADDR2         (MRAM1_BASE+0x196000)

#define  FLASH1_APP_ADDR     0x00200020 // FLASH1 起始地址
#define  SRAM_BASE           0x08019000 // 程序运行内存起始地址

#define  FLASH_IMAGE_LEN     120576
#define  RING_BUF_LEN        2048

typedef struct{
    uint16_t wptr;
    uint16_t rptr;
    uint16_t len;
    uint8_t buf[RING_BUF_LEN];
}ring_buf;

extern uint32_t g_u32_update_data_len;
extern uint32_t g_u32_flash_image_len;
extern uint16_t g_u16_image_m_crc[3];
extern uint16_t g_u16_image_flash_crc;
extern ring_buf g_buf_image_buf;
extern uint8_t g_u8_update_sta;

void rs422_image_recv(void);
void mcu_update(void);





#endif

