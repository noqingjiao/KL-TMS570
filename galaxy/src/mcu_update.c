/*
 * update.c
 *
 *  Created on: 2025年8月27日
 *      Author: chengeng1
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "xy_euart.h"
#include "1553B_test.h"
#include <tctm_1553B.h>
#include "sci_printf.h"
#include "mcu_update.h"
#include "crc_check.h"


uint16_t g_u16_buf_B1553_update_cmd[4] = {0};
uint8_t g_u8_recv_update_cmd_flag = 0;
uint32_t g_u32_update_data_len = 0;
uint32_t g_u32_flash_image_len = 0;
uint16_t g_u16_update_data_total_packnum = 0;
uint16_t g_u16_update_data_crc = 0;
uint8_t g_u8_update_sta = 0;

ring_buf g_buf_image_buf;
uint16_t pack_seq = 0;
uint16_t pack_seq_old = 0;
uint32_t image_data_tmp[60] = {0};
uint16_t g_u16_image_m_crc[3] = {0};
uint16_t g_u16_image_flash_crc = 0x0000;

void save_image_to_mram(uint32_t offset_addr,uint32_t *buf,uint8_t len)
{
    uint16_t i = 0;
    volatile uint32_t* image_addr0 = (uint32_t*)(IMAGE_ADDR0+offset_addr);
    volatile uint32_t* image_addr1 = (uint32_t*)(IMAGE_ADDR1+offset_addr);
    volatile uint32_t* image_addr2 = (uint32_t*)(IMAGE_ADDR2+offset_addr);

    if((offset_addr<0x04B000)&&(len<=60))
    {
        for(i=0;i<len;i++)
        {
            *(image_addr0+i) = buf[i];
            *(image_addr1+i) = buf[i];
            *(image_addr2+i) = buf[i];
            gioToggleBit(gioPORTA, 5); // watch dog
        }
    }
}

void rs422_image_recv(void)
{
    uint32_t len = 0;
    uint32_t i = 0;
    uint8_t *buf = NULL;
    len = euart_rxfifo_len(EUART_RS422_1);
    if(len>=256)//>=256
    {
        buf = malloc(256);
        if(buf == NULL)
        {
            return;
        }
//        sci_printf("len = %d\r\n", len);
        len = euart_recv(EUART_RS422_1, buf, 256);
        for(i=0;i<len;i++)
        {
            g_buf_image_buf.buf[g_buf_image_buf.wptr] = buf[i];
            g_buf_image_buf.wptr = (g_buf_image_buf.wptr + 1)%RING_BUF_LEN;
        }
        g_buf_image_buf.len = g_buf_image_buf.len + len;
        free(buf);
        buf = NULL;
    }
}
#if 0
void rs422_image_proc(void)
{
    uint16_t i = 0, j = 0, remain_len = 0;
    uint16_t header_index = 0;
    uint32_t offset_addr = 0;
    uint8_t header_flag = 0;
    uint16_t cmd_id = 0;
    uint16_t pack_len = 0;
    uint16_t xor_t = 0;
    uint16_t cmd_flag = 0;
    uint8_t pack_seq_flag = 0;
    uint16_t image_m0_crc = 0, image_m1_crc = 0, image_m2_crc = 0;

    while(rs422_recv_len >= 256)
    {
        //查找帧头 0x16A0
        header_flag = 0;
        for(i=0;i<rs422_recv_len-1;i++)
        {
            if((g_u8_rs422_recv_buf[i] == 0x16)&&(g_u8_rs422_recv_buf[i+1] == 0xA0))
            {
                header_index = i;
                header_flag = 0xff;
                break;
            }
        }
        if(header_flag == 0xff)
        {
            if(rs422_recv_len-header_index>=256)//存在一个完整帧
            {
                pack_len = ((g_u8_rs422_recv_buf[header_index+4]&0x3f)<<8)|(g_u8_rs422_recv_buf[header_index+5]);
                //单包校验
                xor_t = 0;
                for(j=0;j<pack_len;j=j+2)
                {
                    xor_t ^= ((g_u8_rs422_recv_buf[header_index+6+j]<<16)|g_u8_rs422_recv_buf[header_index+7+j]);
                }
                if(xor_t == 0)//校验成功
                {
                    g_str_slow_tm_data.tm.update_tm.pack_check_flag = 0;
                    remain_len = rs422_recv_len - header_index - 256;

                    pack_seq_flag = g_u8_rs422_recv_buf[header_index+2]&0xC0;
                    pack_seq_old = pack_seq;
                    pack_seq = ((g_u8_rs422_recv_buf[header_index+2]&0x3f)<<8)|(g_u8_rs422_recv_buf[header_index+3]);
                    if(pack_seq - pack_seq_old == 1)
                    {
                        g_str_slow_tm_data.tm.update_tm.pack_num_cont_recv = pack_seq;
                        g_str_slow_tm_data.tm.update_tm.pack_cont_flag = 0x03;
                    }
                    else
                    {
                        g_str_slow_tm_data.tm.update_tm.pack_cont_flag = 0x02;
                        sci_printf("pack_seq is not continue\r\n");
//                            sci_printf("pack_seq_old: %d, pack_seq: %d\r\n",pack_seq_old,pack_seq);
                    }
                    g_str_slow_tm_data.tm.update_tm.pack_cnt_right_recv++;
                    g_str_slow_tm_data.tm.update_tm.pack_num_right_recv = pack_seq;
                    cmd_id = (g_u8_rs422_recv_buf[header_index+6]<<8)|g_u8_rs422_recv_buf[header_index+7];
                    cmd_flag = (g_u8_rs422_recv_buf[header_index+8]<<8)|g_u8_rs422_recv_buf[header_index+9];
                    sci_printf("pack_seq_old: %d, pack_seq: %d,pack_cnt:%d\r\n",pack_seq_old,pack_seq,g_str_slow_tm_data.tm.update_tm.pack_cnt_right_recv);
                    if((cmd_id == 0x0004) && (cmd_flag == 0x0000))
                    {
//                            offset_addr = (rs422_recv_buf[header_index+10]<<24)|(rs422_recv_buf[header_index+11]<<16)
//                                         |(rs422_recv_buf[header_index+12]<<8)|rs422_recv_buf[header_index+13];
                        memcpy((uint8 *)&offset_addr,&g_u8_rs422_recv_buf[header_index+10],4);
                        memcpy((uint8 *)image_data_tmp,&g_u8_rs422_recv_buf[header_index+14],240);
//                        sci_printf("offset_addr:%d\r\n",offset_addr);
                        if(pack_seq_flag == 0x40)//首包
                        {
                            g_str_slow_tm_data.tm.update_tm.update_sta = 0x02;
                            if(pack_seq == 1)
                            {
//                                sci_printf("offset_addr: %d\r\n",offset_addr);
                                save_image_to_mram(0,image_data_tmp,60);
                            }
                        }
                        else if(pack_seq_flag == 0x00)//中间包
                        {
                            g_str_slow_tm_data.tm.update_tm.update_sta = 0x02;
                            if(offset_addr==(pack_seq-1)*240)
                            {
                                save_image_to_mram(offset_addr,image_data_tmp,60);
                            }
                        }
                        else if(pack_seq_flag == 0x80)//末包
                        {
                            //末包存储
                            if(offset_addr==(pack_seq-1)*240)
                            {
                                save_image_to_mram(offset_addr,image_data_tmp,60);
                                g_str_slow_tm_data.tm.update_tm.update_sta = 0x03;
                            }
                            //CRC校验
                            image_m0_crc = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR0,g_u32_update_data_len);
                            image_m1_crc = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR1,g_u32_update_data_len);
                            image_m2_crc = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR2,g_u32_update_data_len);
                            g_str_slow_tm_data.tm.update_tm.update_image_crc = image_m0_crc;
                        }
                        else if(pack_seq_flag == 0xC0)//独立包
                        {
                            ;/* no deal with */
                        }
                        else
                        {
                            ; /* no deal with */
                        }
                    }
                    memmove(g_u8_rs422_recv_buf,&g_u8_rs422_recv_buf[header_index+256],remain_len);
                }
                else
                {
                    //单包校验失败，丢掉2字节帧头，保留剩余数据
                    g_str_slow_tm_data.tm.update_tm.pack_check_flag = 0x3;
                    remain_len = rs422_recv_len - header_index - 2;
                    memmove(g_u8_rs422_recv_buf,&g_u8_rs422_recv_buf[header_index+2],remain_len);
                    sci_printf("check error!\r\n");
                }
            }
            else
            {
                remain_len = rs422_recv_len-header_index;
                memmove(g_u8_rs422_recv_buf,&g_u8_rs422_recv_buf[header_index],remain_len);
            }
            rs422_recv_len = remain_len;
        }
        else
        {
            g_u8_rs422_recv_buf[0] = g_u8_rs422_recv_buf[rs422_recv_len-1];
            rs422_recv_len = 1;
            sci_printf("no header,save one data\r\n");
        }

    }
}
#endif

void rs422_image_proc(void)
{
    uint16_t i = 0, j = 0, remain_len = 0,buf_len = 0;
    uint16_t header_index = 0;
    uint32_t offset_addr = 0;
    uint8_t header_flag = 0;
    uint16_t cmd_id = 0;
    uint16_t pack_len = 0;
    uint16_t xor_t = 0;
    uint16_t cmd_flag = 0;
    uint8_t pack_seq_flag = 0;
    uint16_t rptr = 0,rptr_next = 0;
    uint8_t *buf = NULL;
    buf = malloc(256);
    if(buf == NULL)
    {
        return;
    }

    buf_len = g_buf_image_buf.len;
    while(buf_len >= 256)
    {
        //查找帧头 0x16A0
        header_flag = 0;
        rptr = g_buf_image_buf.rptr;
        remain_len = buf_len;
//        sci_printf("buf_len=%d,recv data:\r\n",buf_len);
        for(i=0;i<buf_len-1;i++)
        {
            rptr_next = (rptr+1)%RING_BUF_LEN;
            if((g_buf_image_buf.buf[rptr] == 0x16)&&(g_buf_image_buf.buf[rptr_next] == 0xA0))
            {
                header_index = rptr;
                header_flag = 0xff;
                break;
            }
            rptr = (rptr+1)%RING_BUF_LEN;
            remain_len--;
        }
//        sci_printf("\r\n header_flag = %02x\r\n",header_flag);
        if(header_flag == 0xff)
        {
            if(remain_len>=256)//存在一个完整帧
            {
                for(j=0;j<256;j++)
                {
                    buf[j] = g_buf_image_buf.buf[(header_index+j)%RING_BUF_LEN];
                }
                pack_len = ((buf[4]&0x3f)<<8)|(buf[5]);
                //单包校验
                xor_t = 0;
                for(j=0;j<pack_len;j=j+2)
                {
                    xor_t ^= ((buf[6+j]<<16)|buf[7+j]);
                }
                if(xor_t == 0)//校验成功
                {
                    g_str_slow_tm_data.tm.sys_tm.pack_check_flag = 0;

                    pack_seq_flag = buf[2]&0xC0;
                    pack_seq_old = pack_seq;
                    pack_seq = ((buf[2]&0x3f)<<8)|(buf[3]);
                    if(pack_seq - pack_seq_old == 1)
                    {
                        g_str_slow_tm_data.tm.sys_tm.pack_num_cont_recv = pack_seq;
                        g_str_slow_tm_data.tm.sys_tm.pack_cont_flag = 0x03;
                    }
                    else
                    {
                        g_str_slow_tm_data.tm.sys_tm.pack_cont_flag = 0x02;
                        sci_printf("pack_seq is not continue\r\n");
//                            sci_printf("pack_seq_old: %d, pack_seq: %d\r\n",pack_seq_old,pack_seq);
                    }
                    g_str_slow_tm_data.tm.sys_tm.pack_cnt_right_recv++;
                    g_str_slow_tm_data.tm.sys_tm.pack_num_right_recv = pack_seq;
                    cmd_id = (buf[6]<<8)|buf[7];
                    cmd_flag = (buf[8]<<8)|buf[9];
                    sci_printf("pack_seq_old: %d, pack_seq: %d,pack_cnt:%d\r\n",pack_seq_old,pack_seq,g_str_slow_tm_data.tm.sys_tm.pack_cnt_right_recv);
                    if((cmd_id == 0x0004) && (cmd_flag == 0x0000))
                    {
//                            offset_addr = (rs422_recv_buf[header_index+10]<<24)|(rs422_recv_buf[header_index+11]<<16)
//                                         |(rs422_recv_buf[header_index+12]<<8)|rs422_recv_buf[header_index+13];
                        memcpy((uint8 *)&offset_addr,&buf[10],4);
                        memcpy((uint8 *)image_data_tmp,&buf[14],240);
//                        sci_printf("offset_addr:%d\r\n",offset_addr);
                        if(pack_seq_flag == 0x40)//首包
                        {
                            g_str_slow_tm_data.tm.sys_tm.update_sta = 0x02;
                            if(pack_seq == 1)
                            {
//                                sci_printf("offset_addr: %d\r\n",offset_addr);
                                save_image_to_mram(0,image_data_tmp,60);
                            }
                        }
                        else if(pack_seq_flag == 0x00)//中间包
                        {
                            g_str_slow_tm_data.tm.sys_tm.update_sta = 0x02;
                            if(offset_addr==(pack_seq-1)*240)
                            {
                                save_image_to_mram(offset_addr,image_data_tmp,60);
                            }
                        }
                        else if(pack_seq_flag == 0x80)//末包
                        {
                            //末包存储
                            if(offset_addr==(pack_seq-1)*240)
                            {
                                save_image_to_mram(offset_addr,image_data_tmp,60);
                                g_str_slow_tm_data.tm.sys_tm.update_sta = 0x03;
                                *(uint32_t*)IMAGE_LEN_REG = g_u32_update_data_len;
                                g_u8_update_sta = 0x66;//开始校验
                            }
                        }
                        else if(pack_seq_flag == 0xC0)//独立包
                        {
                            ;/* no deal with */
                        }
                        else
                        {
                            ; /* no deal with */
                        }
                    }
                    g_buf_image_buf.len = g_buf_image_buf.len - 256;
                    g_buf_image_buf.rptr = (header_index+256)%RING_BUF_LEN;
                    buf_len = buf_len - 256;
                }
                else
                {
                    //单包校验失败，丢掉2字节帧头，保留剩余数据
                    g_str_slow_tm_data.tm.sys_tm.pack_check_flag = 0x3;
                    g_buf_image_buf.len = g_buf_image_buf.len - buf_len + remain_len - 2;
                    g_buf_image_buf.rptr = (header_index+2)%RING_BUF_LEN;
                    buf_len = remain_len - 2;
                    sci_printf("check error!\r\n");
                }
            }
            else//存在帧头但帧长度不够，将读指针指向本次找到的帧头
            {
                g_buf_image_buf.rptr = header_index;
                g_buf_image_buf.len = g_buf_image_buf.len - buf_len + remain_len;
                buf_len = remain_len;
            }
        }
        else//无帧头，保留本次处理的最后一个字节
        {
//            g_u8_rs422_recv_buf[0] = g_u8_rs422_recv_buf[rs422_recv_len-1];
//            rs422_recv_len = 1;
            g_buf_image_buf.rptr = (g_buf_image_buf.rptr + buf_len - 1)%RING_BUF_LEN;
            g_buf_image_buf.len = g_buf_image_buf.len - buf_len + 1;
            buf_len = 1;
            sci_printf("no header,save one data\r\n");
        }

    }
    free(buf);
}

void mcu_update(void)
{
    if(g_u8_recv_update_cmd_flag == 0xFF)
    {
        g_u8_recv_update_cmd_flag = 0;
        if(g_u16_buf_B1553_update_cmd[1] == 0x5555)//启动重构
        {
            g_u32_update_data_len = (g_u16_buf_B1553_update_cmd[2]<<16)|g_u16_buf_B1553_update_cmd[3];
            euart_init(EUART_RS422_1, EUART_BAUD_921600, EUART_PRTY_ODD, EUART_STOP_1); // 奇校验
            memset((uint8_t *)&g_buf_image_buf,0x00,sizeof(ring_buf));
            pack_seq = 0;
            pack_seq_old = 0;
            g_u8_update_sta = 0x33;//启动重构
            g_str_slow_tm_data.tm.sys_tm.pack_cnt_right_recv = 0;
            g_str_slow_tm_data.tm.sys_tm.pack_num_right_recv = 0;
            g_str_slow_tm_data.tm.sys_tm.pack_num_cont_recv = 0;
            g_str_slow_tm_data.tm.sys_tm.pack_cont_flag = 0x00;
            g_str_slow_tm_data.tm.sys_tm.pack_total = ceil(g_u32_update_data_len/240.0);
            g_str_slow_tm_data.tm.sys_tm.update_sta = 0x1;
            g_str_slow_tm_data.tm.sys_tm.update_image_crc = 0;
        }
        else if(g_u16_buf_B1553_update_cmd[1] == 0xAAAA)//CRC校验
        {
            g_u16_update_data_crc = g_u16_buf_B1553_update_cmd[3];
            g_u8_update_sta = 0x66;//开始校验
        }
        else
        {
            ; /* no deal with */
        }
    }

    switch(g_u8_update_sta)
    {
        case 0x33://启动重构，接收并处理RS422的数据
            rs422_image_proc();
            break;
        case 0x66://开始校验，计算重构数据的CRC校验
            if(g_u32_update_data_len == 0)
            {
                g_u32_update_data_len = *(uint32_t*)IMAGE_LEN_REG;
            }
            sci_printf("g_u32_update_data_len = %d,start crc0 calc...\r\n",g_u32_update_data_len);
            if(g_u32_update_data_len<=150*1024)
            {
                g_u16_image_m_crc[0] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR0,g_u32_update_data_len);
                g_u8_update_sta = 0x99;//校验1完成
            }
            else
            {
                g_str_slow_tm_data.tm.sys_tm.update_image_crc = 0;
                g_u8_update_sta = 0xEE;//跳过更新区image校验
            }
            break;
        case 0x99:
            sci_printf("g_u32_update_data_len = %d,start crc1 calc...\r\n",g_u32_update_data_len);
            g_u16_image_m_crc[1] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR1,g_u32_update_data_len);
            g_u8_update_sta = 0xCC;//校验2完成
            break;
        case 0xCC:
            sci_printf("g_u32_update_data_len = %d,start crc2 calc...\r\n",g_u32_update_data_len);
            g_u16_image_m_crc[2] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR2,g_u32_update_data_len);
            sci_printf("crc calc over...\r\n");
            if((g_u16_image_m_crc[0]^g_u16_image_m_crc[1]) || (g_u16_image_m_crc[1]^g_u16_image_m_crc[2]) || (g_u16_image_m_crc[2]^g_u16_image_m_crc[0]))
            {
                g_str_slow_tm_data.tm.sys_tm.update_image_crc = (g_u16_image_m_crc[0]&g_u16_image_m_crc[1])^
                                                                   (g_u16_image_m_crc[1]&g_u16_image_m_crc[2])^
                                                                   (g_u16_image_m_crc[2]&g_u16_image_m_crc[0]);
            }
            else
            {
                g_str_slow_tm_data.tm.sys_tm.update_image_crc = g_u16_image_m_crc[0];
            }
            g_u8_update_sta = 0xEE;//校验完成
            break;
        case 0xEE:
            g_u32_flash_image_len = FLASH_IMAGE_LEN;
            g_u16_image_flash_crc = crc16_emif_unaligned((uint32_t*)FLASH1_APP_ADDR,g_u32_flash_image_len);
            g_str_slow_tm_data.tm.sys_tm.raw_image_crc = g_u16_image_flash_crc;
            g_u8_update_sta = 0xFF;//校验完成
            break;
        default:
            break;
    }

}


