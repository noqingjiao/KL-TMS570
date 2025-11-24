/************************************* CRC *********************************************
*   Creat by liubofei For check data
***************************************************************************************/
#include "crc_check.h"


uint16_t lib_crc16(uint16_t crc_init, const uint8_t *buffer, uint32_t length) {
    uint16_t crc = crc_init;
    uint8_t i = 0;

    while (length--)
    {
        crc ^= (uint16_t)(*buffer++) << 8;  // ��ǰ�ֽ�������8λ
        for (i = 0; i < 8; i++)
        {
            crc = (crc & 0x8000) ? (crc << 1) ^ CRC_POLY : (crc << 1);
        }
    }
    return crc ^ XOR_OUT;
}


uint16_t crc16_emif_unaligned(volatile uint32_t* data, uint32_t byte_len)
{
    uint16_t crc = CRC_INIT;
    const uint8_t *byte_ptr = (const uint8_t *)data;
    uint32_t word_count = byte_len / 4;  // ���� 32 λ������
    uint32_t remain_bytes = byte_len % 4; // ʣ���ֽ��� (0~3)
    uint32_t i = 0, j = 0, k = 0;

    // ���������� 32 λ��
    for (i = 0; i < word_count; i++)
    {
        for (j = 0; j < 4; j++)
        {  // С���򣺰��ֽ�˳����
            crc ^= (uint16_t)byte_ptr[i * 4 + j] << 8;
            for (k = 0; k < 8; k++)
            {
                crc = (crc & 0x8000) ? (crc << 1) ^ CRC_POLY : (crc << 1);
            }
        }
        gioToggleBit(gioPORTA, 5);//喂狗
    }

    // ����ʣ�� 1~3 ���ֽ�
    for (i = 0; i < remain_bytes; i++)
    {
        crc ^= (uint16_t)byte_ptr[word_count * 4 + i] << 8;
        for (j = 0; j < 8; j++)
        {
            crc = (crc & 0x8000) ? (crc << 1) ^ CRC_POLY : (crc << 1);
        }
        gioToggleBit(gioPORTA, 5);//喂狗
    }

    return crc ^ XOR_OUT;
}


void copy_unaligned_data(volatile uint32_t* src_word, volatile uint32_t* dest_word, uint32_t byte_len)
{
    uint32_t i = 0;
    uint32_t word_len = byte_len / 4;
    uint32_t remain_bytes = byte_len % 4;

    if(remain_bytes > 0)
        word_len += 1; //ʣ���ֽ�,4�ֽڶ���

    for (i = 0; i < word_len; i++)
    {
        dest_word[i] = src_word[i];
    }
/*
    if(remain_bytes > 0)
    {
        // ����ʣ���ֽ�, 4�ֽڶ���
        dest_word[i] = src_word[i];
    }
*/
}

uint8_t check_data(volatile uint32_t* src_word, volatile uint32_t* dest_word, uint32_t byte_len)
{
    uint32_t i = 0;
    uint32_t word_len = byte_len / 4;
    uint32_t remain_bytes = byte_len % 4;

    if(remain_bytes > 0)
        word_len += 1; //ʣ���ֽ�,4�ֽڶ���

    for(i = 0; i < word_len; i++)
    {
       if((src_word[i] != dest_word[i])) //*(src_word+i) !=  *(dest_word+i);
           return 0;
    }

    return 1;
}
/**********************************************************************************/
