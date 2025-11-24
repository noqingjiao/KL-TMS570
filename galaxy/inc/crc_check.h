#include "emif_test.h"

#define CRC_INIT        (0x0000)  //
#define CRC_POLY        (0x1021)  // CRC-16/Modem ����ʽ
#define XOR_OUT         (0x0000)  // ������ֵ

uint16_t lib_crc16(uint16_t crc_init, const uint8_t *buffer, uint32_t length);
uint16_t crc16_emif_unaligned(volatile uint32_t* data, uint32_t byte_len);
void copy_unaligned_data(volatile uint32_t* src_word, volatile uint32_t* dest_word, uint32_t byte_len);
uint8_t check_data(volatile uint32_t* src_word, volatile uint32_t* dest_word, uint32_t byte_len);
