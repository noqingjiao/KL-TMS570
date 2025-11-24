#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <tctm_1553B.h>
#include "1553B_test.h"
#include "rti_delay.h"
#include "tctm_fpga.h"
#include "MrGlobal.h"
#include "mcu_update.h"
#include "crc_check.h"
#include "xy_euart.h"

typedef struct RTRecvMsg_t
{
    RTMsgDesc_t rtMessageBlock;
    uint16_t data[32];
} RTRecvMsg_t;


rx_info_from_bc g_str_rx_data_from_bc;
slow_tm_t g_str_slow_tm_data;
fast_tm_t g_str_fast_tm_data;
tc_back_t g_str_tc_back_data;
b1553_tc_Queue g_str_tc_queue;
sys_time_t recv_smu_sys_time;

uint16_t g_buf_B1553_station_pos_cmd[8] = {0};



#ifdef TEST
//test
//uint16_t tc_back_data[6] = {0};
uint16_t mem_down_data[128] = {0};
#endif

uint16_t emif_1553B_read(uint32_t addr)
{
    uint16_t *fpga_ptr = (uint16_t*)(FPGA_BASE_ADDR + (FPGA_1553B_REG_BASE << 2 ));
#if 1
    //新版 emif <-> FPGA 地址线是从 A0 开始
    fpga_ptr = fpga_ptr + (addr << 1);
#else
    fpga_ptr = fpga_ptr + (addr << 2); //适配主份的 FPGA 300 地址线是从 A1 开始
#endif
//    sci_printf("READ FROM 0x%08X  0x%04X\r\n", fpga_ptr, addr);

#if 0
    uint16_t data = 0x0;
    data = *fpga_ptr;
    // 交换高低字节
    data = ((data & 0xFF) << 8) | ((data >> 8) & 0xFF);
    return data;
#else
    return (*fpga_ptr);
#endif
}

void emif_1553B_write(uint32_t addr, uint16_t data)
{
    uint16_t *fpga_ptr = (uint16_t*)(FPGA_BASE_ADDR + (FPGA_1553B_REG_BASE << 2));
#if 1
    //新版 emif <-> FPGA 地址线是从 A0 开始
    fpga_ptr = fpga_ptr + (addr << 1);
#else
    fpga_ptr = fpga_ptr + (addr << 2); //适配主份的 FPGA 300
#endif
//    sci_printf("WRITE TO ADDR:  0x%08X  0x%04X Data: 0x%04X\r\n", fpga_ptr, addr, data);

#if 0
    // 交换交换高低字节
    data = ((data & 0xFF) << 8) | ((data >> 8) & 0xFF); // 交换:
#endif

    *fpga_ptr = data;
}

static inline uint16_t fpga_1553B_read_reg(const uint32_t reg_off)
{
    return emif_1553B_read((reg_off) & 0x0000FFFF);
}

static inline void fpga_1553B_write_reg(const uint32_t reg_off, uint16_t val)
{
//  DBG("REG:0x%08X, VAL:0x%08X\n", reg_off, val);
    emif_1553B_write((reg_off & 0x0000FFFF), val);
}


/*static inline uint16_t fpga_1553B_read_mem(const uint32_t reg_off)*/
uint16_t fpga_1553B_read_mem(const uint32_t reg_off)
{
    return emif_1553B_read((MEM_BASE_ADDR + reg_off) & 0x0000FFFF);
}

static inline void fpga_1553B_write_mem(const uint32_t reg_off, uint16_t val)
{
//    DBG("REG:0x%08X, VAL:0x%08X\n", reg_off, val);
    emif_1553B_write(((MEM_BASE_ADDR + reg_off) & 0x0000FFFF), val);
}

static inline void fpga_1553B_read_mem_block(const uint32_t reg_off_start,uint16_t len,uint16_t *buf)
{
    uint16_t i = 0;
    for(i=0;i<len;i++)
    {
        buf[i] = emif_1553B_read((MEM_BASE_ADDR + reg_off_start + i) & 0x0000FFFF);
    }
}

#if 1
void fpga_1553B_read_mem_block_test(const uint32_t reg_off_start,uint16_t len,uint16_t *buf)
{
    uint16_t i = 0;
    for(i=0;i<len;i++)
    {
        buf[i] = emif_1553B_read((MEM_BASE_ADDR + reg_off_start + i) & 0x0000FFFF);
    }
}
#endif

static inline void fpga_1553B_write_mem_block(const uint32_t reg_off_start, const uint32_t reg_off_end, uint16_t val, uint8_t flag)
{
    uint16_t i = 0;
    for(i = 0; i < (reg_off_end - reg_off_start + 1); i++)
    {
        if(ADDR_DATA_ADD == flag)
        {
            emif_1553B_write(((MEM_BASE_ADDR + reg_off_start + i) & 0x0000FFFF), (val)+i);
        }
        else
        {
            emif_1553B_write(((MEM_BASE_ADDR + reg_off_start + i) & 0x0000FFFF), (val));
        }
    }
}

uint8_t timebroadcast_buf[15] = {0};
void send_time_to_fpga(uint32_t sec_t, uint32_t ns20_t)
{
    uint8_t i=0;
    //组包 时间数据发送给 FPGA
    timebroadcast_buf[0]=0xEB;timebroadcast_buf[1]=0x90;
    timebroadcast_buf[2]=0x03;timebroadcast_buf[3]=0x0A;
    timebroadcast_buf[4]=0x0E;timebroadcast_buf[5]=0xA1;
    memcpy(&timebroadcast_buf[6],&sec_t,4);
    memcpy(&timebroadcast_buf[10],&ns20_t,4);

    timebroadcast_buf[14] = 0;
    for(i=2;i<14;i++)
    {
        timebroadcast_buf[14] += timebroadcast_buf[i];
    }

    euart_send(EUART_FPGA, timebroadcast_buf, 15);
}

//向BC发送数据
//uint16_t *buf--待发送数据缓冲区指针
//uint16_t len--待发送数据长度，单位：字（16b）
//unint8_t type--待发送数据类型，0x33:慢遥；0x66:快遥；0x99:遥控指令返回；0xCC:内存下卸
//返回值0--发送成功；-1--发送失败，需重新发送
int send_data_to_bc(uint16_t *buf,uint16_t len,uint8_t type)
{
    uint16_t i = 0;
//    uint8_t ret_cnt = 0;
    tx_vector_word_t tx_vector_word_tmp;
    uint8_t send_busy = 0;
    tx_vector_word_tmp.val = fpga_1553B_read_mem(0x0120);

//    g_1553b_mode_test_send_start ++;

    send_busy = 0;
    if(type == 0x33)
    {
        if(tx_vector_word_tmp.bits.slow_tm == 0)
        {
            for(i=0;i<len;i++)
            {
                fpga_1553B_write_mem(SUBADDR3_SLOWTM_PTR+i,buf[i]);
            }
            tx_vector_word_tmp.bits.slow_tm = 1;
        }
        else
        {
//            fpga_1553B_write_mem(0x0120,tx_vector_word_tmp.val);//置矢量字
//            fpga_1553B_write_reg(0x0001, 0x8D80);//置服务请求
//            return -1;
            send_busy = 0xff;
        }
    }
    else if(type == 0x66)
    {
        if(tx_vector_word_tmp.bits.fast_tm == 0)
        {
            for(i=0;i<len;i++)
            {
                fpga_1553B_write_mem(SUBADDR4_FASTTM_PTR+i,buf[i]);
            }
            tx_vector_word_tmp.bits.fast_tm = 1;
        }
        else
        {
//            fpga_1553B_write_mem(0x0120,tx_vector_word_tmp.val);//置矢量字
//            fpga_1553B_write_reg(0x0001, 0x8D80);//置服务请求
//            return -1;
            send_busy = 0xff;
        }
    }
    else if(type == 0x99)
    {
        if(tx_vector_word_tmp.bits.tc_back == 0)
        {
            for(i=0;i<len;i++)
            {
                fpga_1553B_write_mem(SUBADDR1_TCBACK_PTR+i,buf[i]);
            }
            tx_vector_word_tmp.bits.tc_back = 1;
        }
        else
        {
//            fpga_1553B_write_mem(0x0120,tx_vector_word_tmp.val);//置矢量字
//            fpga_1553B_write_reg(0x0001, 0x8D80);//置服务请求
//            return -1;
            send_busy = 0xff;
        }
    }
    else if(type == 0xCC)
    {
        if(tx_vector_word_tmp.bits.mem_download == 0)
        {
            for(i=0;i<len;i++)
            {
                fpga_1553B_write_mem(SUBADDR7_MEMDOWNLOAD_PTR+i,buf[i]);
            }
            tx_vector_word_tmp.bits.mem_download = 1;
        }
        else
        {
//            fpga_1553B_write_mem(0x0120,tx_vector_word_tmp.val);//置矢量字
//            fpga_1553B_write_reg(0x0001, 0x8D80);//置服务请求
//            return -1;
            send_busy = 0xff;
        }
    }
    else
    {
        return -1; //发送数据类型错误，函数返回
    }

    fpga_1553B_write_reg(0x0001, 0x8D80);//置服务请求
    if(send_busy == 0x00)
    {
        fpga_1553B_write_mem(0x0120,tx_vector_word_tmp.val);//置矢量字
        return 0;
    }
    else
    {
        return -1;
    }
//    g_tx_vector_word_tmp = tx_vector_word_tmp.val;
//    fpga_1553B_write_mem(0x0120,tx_vector_word_tmp.val);//置矢量字


//    if(g_1553b_mode_test_send > 0xFFF)
//        g_1553b_mode_test_send = 0;
//    else
//        g_1553b_mode_test_send ++;

//    return 0;
}


void rt_isr(void)
{
    static intMaskReg_t int_reg;
//    static cfgReg1_t cfgReg1;
    static RTRecvMsg_t recv_msg;
    static int16_t rt_cmd_stack_ptr = 0;
    uint8_t i = 0;
    uint16_t data_tmp = 0;
    uint16_t xor_t = 0;
    uint16_t len = 0;
    tx_vector_word_t tx_vector_word_tmp;

//    DBG_1553B("\r\n rt_isr() ... ...\r\n");

    // 读中断状态
    int_reg.val = fpga_1553B_read_reg(INT_STAT_REG);
    msg_val_INT = int_reg.val;

//    if (int_reg.bits.msg_end) // 判断消息结束
    //当前配置下，接收到方式指令时，int_reg b1和b0均置位
    if (int_reg.bits.rt_circ_buffer_flip || int_reg.bits.msg_ctrl_word_end || int_reg.bits.bc_sts_set_rt_mode_trigger_mt)
    {
//        DBG_1553B("int_reg.bits.msg_end ...\r\n");
//        DBG_1553B("int_reg.val: 0x%x ...\r\n",int_reg.val);

        rt_cmd_stack_ptr = fpga_1553B_read_reg(RT_STACK_POINTER_REG); // 读 RT 命令栈指针寄存器，当前 RT 块状态字 指针

        // 读“配置寄存器#1”确定当前消息通道是来自 A 或 B
//        cfgReg1.val = fpga_1553B_read_reg(CFG_REG1);
        recv_msg.rtMessageBlock.blockStatusWord.val = fpga_1553B_read_mem(rt_cmd_stack_ptr);    // 块状态字 A/B 通道
        recv_msg.rtMessageBlock.cmdWord.val = fpga_1553B_read_mem(rt_cmd_stack_ptr+3);      // RT 上一个命令字，接收的命令字 //读出 RT子地址, 数据长度
        recv_msg.rtMessageBlock.timeTagWord = fpga_1553B_read_mem(rt_cmd_stack_ptr+1);      // 时标寄存器
        recv_msg.rtMessageBlock.dataBlockPtr = fpga_1553B_read_mem(rt_cmd_stack_ptr+2);     // 读RT/MT数据栈地址寄存器,数据块指针

        if(recv_msg.rtMessageBlock.blockStatusWord.channel_b_a) //B_/A 通道
        {
            g_str_slow_tm_data.tm.sys_tm.a_b_bus_id = 0x0;//遥测，B总线
        }
        else
        {
            g_str_slow_tm_data.tm.sys_tm.a_b_bus_id = 0xF;//遥测，A总线
        }

        tx_vector_word_tmp.val = fpga_1553B_read_mem(0x0120);

        if (recv_msg.rtMessageBlock.cmdWord.dir == 1)  //RT发送
        {
            if(recv_msg.rtMessageBlock.cmdWord.subAddr == 0x00)//方式指令
            {
                if(recv_msg.rtMessageBlock.cmdWord.len == 0x03)//启动自测试
                {
                    fpga_1553B_write_reg(0x0003, 0x0480); //b10置1清除自测试状态寄存器，b7置1启动自测试
                    DBG_1553B("mode code 0x03...\r\n");
                }
                else if(recv_msg.rtMessageBlock.cmdWord.len == 0x13)//发送自测试字
                {
                    ; /* no deal with */
                    DBG_1553B("mode code 0x13...\r\n");
                    data_tmp = fpga_1553B_read_reg(RT_BIT_STATUS_REG);
//                    DBG_1553B("RT_BIT_STATUS_REG: 0x%X ...\r\n",data_tmp);
                }
                else if(recv_msg.rtMessageBlock.cmdWord.len == 0x02)//发送状态字
                {
                    /////////////////////////////////liubofei
                    DBG_1553B("mode code 0x02...\r\n");

//                    if(g_1553b_mode_test_send > 0xFFF)
//                        g_1553b_mode_test_rt_isr = 0;
//                    else
//                        g_1553b_mode_test_rt_isr ++;

                    //判断是否置服务请求，若矢量字不为0，则继续置服务请求
                    //向配置寄存器1 bit9写0，置服务请求
#if 0
                    //暂时注释掉
                    if(tx_vector_word_tmp.val > 0)
                    {
                        fpga_1553B_write_reg(0x0001, 0x8D80);//置服务请求
                    }
#endif
                }
                else if(recv_msg.rtMessageBlock.cmdWord.len == 0x10)//发送矢量字
                {
                    DBG_1553B("(mode code 0x10...\r\n");
                }
                else
                {
                    ; /* no deal with */
                }
            }
            else //子地址发送数据完成
            {
                switch(recv_msg.rtMessageBlock.cmdWord.subAddr)
                {
                    case 0x01://遥控返回
                        DBG_1553B("subaddr 1 trans over..... \r\n");
                        //清待发送子地址的矢量字
                        tx_vector_word_tmp.bits.tc_back = 0;
                        g_1553b_mode_test_tc_recv ++;
                        break;
                    case 0x03://慢遥
                        DBG_1553B("subaddr 3 trans over..... \r\n");
                        fpga_1553B_write_mem(0x0163, SUBADDR3_SLOWTM_PTR);//子地址3--慢遥202B //0xC7F-0x65+1
                        //清待发送子地址的矢量字
                        tx_vector_word_tmp.bits.slow_tm = 0;
                        break;
                    case 0x04://快遥
                        DBG_1553B("subaddr 4 trans over..... \r\n");
                        //清待发送子地址的矢量字
                        tx_vector_word_tmp.bits.fast_tm = 0;
                        break;
                    case 0x07://内存下卸
                        DBG_1553B("subaddr 7 trans over..... \r\n");
                        //清待发送子地址的矢量字
                        tx_vector_word_tmp.bits.mem_download = 0;
                        break;
                    case 0x0F://长抱环
                        DBG_1553B("long ring back over..... \r\n");
                        //1553B接口协议要求发送完成后将数据块内容清0
                        fpga_1553B_write_mem(0x0860,0x00);
                        break;
                    default:
                        break;
                }
                //清矢量字
                fpga_1553B_write_mem(0x0120, tx_vector_word_tmp.val);
            }
        }
        else //RT接收
        {
            len = recv_msg.rtMessageBlock.cmdWord.len;
            len = (len == 0) ? 32 : len;
            switch(recv_msg.rtMessageBlock.cmdWord.subAddr)
            {
                case 0x02://遥控
                    DBG_1553B("subaddr 2 recv %d word:\n",len);
                    DBG_1553B("cir_ptr=0x%04X \r\n",recv_msg.rtMessageBlock.dataBlockPtr);
                    data_tmp = fpga_1553B_read_mem(0x0142);
                    DBG_1553B("subaddr2_lookup table 0x014C:0x%04X \r\n",data_tmp);
                    fpga_1553B_read_mem_block(SUBADDR2_TC_PTR,128,g_str_rx_data_from_bc.tc_data);
                    g_str_rx_data_from_bc.update_flag |= 0x03;
//#ifdef TEST
//                    send_data_to_bc(tc_back_data,6,0x66);
//#endif
#if 1
                    //For To Test
                    g_1553b_subaddr2_2_isr ++;
#endif
                    break;
                case 0x05://程控
                    DBG_1553B("subaddr 5 recv %d word:\n",len);
                    DBG_1553B("cir_ptr=0x%04X \r\n",recv_msg.rtMessageBlock.dataBlockPtr);
                    data_tmp = fpga_1553B_read_mem(0x0145);
                    DBG_1553B("subaddr5_lookup table 0x014C:0x%04X \r\n",data_tmp);
                    fpga_1553B_read_mem_block(SUBADDR15_LR_PTR,128,g_str_rx_data_from_bc.sc_data);
                    g_str_rx_data_from_bc.update_flag |= (0x03<<2);
//#ifdef TEST
//                    send_data_to_bc(tc_back_data,6,0x66);
//#endif
                    break;
                case 0x0F://长抱环
                    DBG_1553B("long ring recv over..... \r\n");
                    data_tmp = fpga_1553B_read_mem(recv_msg.rtMessageBlock.dataBlockPtr);
                    fpga_1553B_write_mem(recv_msg.rtMessageBlock.dataBlockPtr,~data_tmp);
                    g_str_rx_data_from_bc.long_ring_test_flag = 0xff;
                    g_1553b_mode_test_long_state ++;
                    DBG_1553B("long ring recv data:%X..... \r\n",data_tmp);
                    break;
                case 0x0C://姿态数据128B=64W
                    DBG_1553B("subaddr 12 recv %d word:\n",len);
                    DBG_1553B("cir_ptr=0x%04X \r\n",recv_msg.rtMessageBlock.dataBlockPtr);
                    data_tmp = fpga_1553B_read_mem(0x014C);
                    DBG_1553B("subaddr12_lookup table 0x014C:0x%04X \r\n",data_tmp);
                    fpga_1553B_read_mem_block(SUBADDR12_ATTI_PTR,64,g_str_rx_data_from_bc.attitude_data); //姿态数据
                    g_str_rx_data_from_bc.update_flag |= (0x03<<4);
                    //memcpy(g_attitude_data, &g_str_rx_data_from_bc.attitude_data[3], 30);
                    assign_attitude_data(&MrdrRadio, &g_str_rx_data_from_bc.attitude_data[3]); // 只在接收到广播时，解析数据, 从时间开始 //liubofei
                    //128字循环缓冲模式接收64字数据完成后，再次初始化查询表，从规定的起始地址0x0740开始存储数据，而不是从0x0700开始
                    fpga_1553B_write_mem(0x014C, SUBADDR12_ATTI_PTR);//子地址12--姿态数据128B，循环缓冲模式则占4个数据块
                    break;
                case 0x0D://系统时间码
                    DBG_1553B("subaddr 13 recv %d word:\n",len);
                    if(len == 4)
                    {
                        fpga_1553B_read_mem_block(recv_msg.rtMessageBlock.dataBlockPtr,len,g_str_rx_data_from_bc.sys_time_code);
                        //将系统时间校验完成后发送给FPGA
                        xor_t = 0;
                        for(i=0;i<4;i++)
                        {
                            xor_t ^= g_str_rx_data_from_bc.sys_time_code[i];
                        }
                        if(xor_t == 0)
                        {
                           // recv_smu_sys_time.sys_time = ((uint64_t)(g_str_rx_data_from_bc.sys_time_code[0])<<32) | ((uint64_t)(g_str_rx_data_from_bc.sys_time_code[1])<<16) | g_str_rx_data_from_bc.sys_time_code[2];
                           // recv_smu_sys_time.sys_time_sec = recv_smu_sys_time.sys_time/1e4;
                           // recv_smu_sys_time.sys_time_20ns = (recv_smu_sys_time.sys_time-recv_smu_sys_time.sys_time_sec*1e4)*5000;//单位为20ns
                          //  send_time_to_fpga(recv_smu_sys_time.sys_time_sec,recv_smu_sys_time.sys_time_20ns); //closed by liubofei For to test
                        }
                        g_str_rx_data_from_bc.update_flag |= (0x03<<6);
                    }
                    break;
                case 0x0E://系统同步
                    DBG_1553B("subaddr 14 recv %d word:\n",len);
                    data_tmp = fpga_1553B_read_mem(recv_msg.rtMessageBlock.dataBlockPtr+i);
                    DBG_1553B("0x%04X\r\n",data_tmp);
                    g_str_rx_data_from_bc.sys_sync_flag = 0xff;
                    if(data_tmp == 0x146F)
                    {
//                        init_1553B();
                        sub_addr_ctrl_config();
                    }
                    break;
                case 0x10://导航时间码
                    DBG_1553B("subaddr 16 recv %d word:\n",len);
                    if(len == 5)
                    {
                        fpga_1553B_read_mem_block(recv_msg.rtMessageBlock.dataBlockPtr,len,g_str_rx_data_from_bc.nav_time_code);
                        g_str_rx_data_from_bc.update_flag |= (0x03<<8);
                    }
                    break;
                case 0x11://导航定位信息64B=32W
                    DBG_1553B("subaddr 17 recv %d word:\n",len);
                    if(len == 32)
                    {
                        fpga_1553B_read_mem_block(recv_msg.rtMessageBlock.dataBlockPtr,len,g_str_rx_data_from_bc.nav_pos_info);
                        g_str_rx_data_from_bc.update_flag |= (0x03<<10);
                    }
                    break;
                case 0x12://导航定轨信息
                    DBG_1553B("subaddr 18 recv %d word:\n",len);
                    if(len == 32)
                    {
                        fpga_1553B_read_mem_block(recv_msg.rtMessageBlock.dataBlockPtr,len,g_str_rx_data_from_bc.nav_orb_info);
                        g_str_rx_data_from_bc.update_flag |= (0x03<<12);
                    }
                    break;
                case 0x13://它星轨道递推数据
                    DBG_1553B("subaddr 19 recv %d word:\n",len);
                    DBG_1553B("cir_ptr=0x%04X \r\n",recv_msg.rtMessageBlock.dataBlockPtr);
                    data_tmp = fpga_1553B_read_mem(0x0153);
                    DBG_1553B("subaddr12_lookup table 0x0153:0x%04X \r\n",data_tmp);
                    fpga_1553B_read_mem_block(SUBADDR19_OTHEROBR_PTR,84,g_str_rx_data_from_bc.other_orb_info);
                    g_str_rx_data_from_bc.update_flag |= (0x03<<14);
                    //128字循环缓冲模式接收84字数据完成后，再次初始化查询表，从规定的起始地址0x0A2C开始存储数据，而不是从0x0A00开始
                    fpga_1553B_write_mem(0x0153, SUBADDR19_OTHEROBR_PTR);//子地址19--它星轨道递推168B，循环缓冲模式则占6个数据块
                    break;
                default:
                    break;
            }
        }
    }
}

void sub_addr_ctrl_config(void)
{
    //子地址31--用于广播
    //每个地址码可以存1个字，1个数据块占32字寻地址空间，存储64B数据
    //单消息模式子地址占1个数据块的寻址空间，双缓冲模式子地址占2个数据块的寻址空间
    fpga_1553B_write_mem(0x0142, SUBADDR2_TC_PTR);//子地址2--遥控数据转发256B=4个数据块，循环缓冲模式占4个数据块
    fpga_1553B_write_mem(0x0145, SUBADDR5_SC_PTR);//子地址5--程控指令256B=4个数据块，循环缓冲模式占4个数据块
    fpga_1553B_write_mem(0x014F, SUBADDR15_LR_PTR);//子字地址15--长抱环测试2B，单消息模式占1个数据块
    //不隔离广播数据
    fpga_1553B_write_mem(0x014C, SUBADDR12_ATTI_PTR);//子地址12--姿态数据128B，循环缓冲模式则占2个数据块
    fpga_1553B_write_mem(0x014D, SUBADDR13_BCTIME_PTR);//字地址13--BC广播时间8B，双缓冲模式则占2个数据块
    fpga_1553B_write_mem(0x014E, SUBADDR14_SYNC_PTR);//子地址14--系统同步地址2B，单消息模式占1个数据块
    fpga_1553B_write_mem(0x0150, SUBADDR16_NAVTIME_PTR);//子地址16--导航时间码8B，双缓冲模式则占2个数据块
    fpga_1553B_write_mem(0x0151, SUBADDR17_NAVPOS_PTR);//子地址17--导航定位信息64B，双缓冲模式则占2个数据块
    fpga_1553B_write_mem(0x0152, SUBADDR18_NAVOBR_PTR);//子地址18--导航定轨信息64B，双缓冲模式则占2个数据块
    fpga_1553B_write_mem(0x0153, SUBADDR19_OTHEROBR_PTR);//子地址19--它星轨道递推168B，循环缓冲模式则占3个数据块

    //发送数据
    fpga_1553B_write_mem(0x0161, SUBADDR1_TCBACK_PTR);//子地址1--遥控指令返回20B
    fpga_1553B_write_mem(0x0163, SUBADDR3_SLOWTM_PTR);//子地址3--慢遥202B //0xC7F-0x65+1
    fpga_1553B_write_mem(0x0164, SUBADDR4_FASTTM_PTR);//子地址4--快遥38B
    fpga_1553B_write_mem(0x0167, SUBADDR7_MEMDOWNLOAD_PTR);//子地址7--内存下卸256B
    fpga_1553B_write_mem(0x016F, SUBADDR15_LR_PTR);//子地址15--长抱环测试2B

    fpga_1553B_write_mem_block(0x0240, 0x0247, 0x0000, ADDR_DATA_N_ADD);
    fpga_1553B_write_mem_block(0x0300, 0x03FF, 0x0000, ADDR_DATA_N_ADD);   //ILLEGALIZATION RAM MAP

    fpga_1553B_write_mem_block(0x01A0, 0x01BF, 0x0000, ADDR_DATA_N_ADD);

    // 配置子地址控制字，使能消息结束中断
    fpga_1553B_write_mem(0x1A1, 0x4000); // 子地址1，发送12B，单消息模式，使能发送消息结束中断
    fpga_1553B_write_mem(0x1A3, 0x2400); // 子地址3，发送202B，128W循环缓冲模式，使能循环缓冲中断
    fpga_1553B_write_mem(0x1A4, 0x4000); // 子地址4，发送38B，单消息模式，使能发送消息结束中断
    fpga_1553B_write_mem(0x1A7, 0x2400); // 子地址7，发送256B，128W循环缓冲模式，使能循环缓冲中断

    fpga_1553B_write_mem(0x1A2, 0x0120); // 子地址2，接收256B，128W循环缓冲模式，使能循环缓冲中断
    fpga_1553B_write_mem(0x1A5, 0x0120); // 子地址5，接收256B，128W循环缓冲模式，使能循环缓冲中断
    fpga_1553B_write_mem(0x1AF, 0x4200); // 子地址15，单一消息模式，使能收发消息结束中断
    //不隔离广播
    fpga_1553B_write_mem(0x1AC, 0x0120); // 子地址12，128B,128W循环缓冲模式，使能循环缓冲中断
    fpga_1553B_write_mem(0x1AD, 0x8200); // 子地址13，8B，双缓冲模式，使能消息结束中断
    fpga_1553B_write_mem(0x1AE, 0x0200); // 子地址14，2B，单一消息模式，使能消息结束中断
    fpga_1553B_write_mem(0x1B0, 0x8200); // 子地址16，8B，双缓冲模式，使能消息结束中断
    fpga_1553B_write_mem(0x1B1, 0x8200); // 子地址17，64B，双缓冲模式，使能消息结束中断
    fpga_1553B_write_mem(0x1B2, 0x8200); // 子地址18，64B，双缓冲模式，使能消息结束中断
    fpga_1553B_write_mem(0x1B3, 0x0120); // 子地址19，168B，128W循环缓冲模式，使能循环缓冲中断
}

void init_1553B(void)
{
    uint16_t i = 0;

    fpga_1553B_write_reg(0x0003, 0x0001); // 软复位
    //for(i=20000;i>0;i--);
    rtiDelay_ms(5); //100

    fpga_1553B_write_reg(0x0003, 0x0001); // 软复位
    //for(i=20000;i>0;i--);
    rtiDelay_ms(5); //100

    //配置寄存器3
    fpga_1553B_write_reg(0x0007, 0x8000); // RT增强模式
    fpga_1553B_write_reg(0x0000, 0x0032); // 使能RT循环缓冲区翻转中断、BC控制字/RT子地址控制字消息结束 RT方式码中断      b0=1时所有消息结束均会产生中断
    //配置寄存器2
    fpga_1553B_write_reg(0x0002, 0xB816); // 0xB816：增强型中断, 使能忙查询表, 使能RX SA 双缓存器, 写覆盖无效数据，增强型RT 存储器管理，不分离广播数据 中断触发信号为低脉冲 【bit4 中断状态自动清除】 bit2 收到发送矢量字时，服务请求自动清除
//    rtiDelay_ms(100);
//    i = fpga_1553B_read_reg(0x02);
//    sci_printf("\r\nreg[02]_val=0x%04X\r\n", i);
//    rtiDelay_ms(100);

    fpga_1553B_write_reg(0x0007, 0x809D); // Bit15:使能增强模式, Bit7:禁止非法化, Bit4:禁止非法的RX 传送, Bit3:禁止忙RX 传送, Bit2:使能打包, Bit0:增强型模式码处理
//    rtiDelay_ms(100);
//    i = fpga_1553B_read_reg(0x07);
//    sci_printf("\r\nreg[07]_val=0x%04X\r\n", i);
//    rtiDelay_ms(100);

    fpga_1553B_write_reg(0x0008, 0x2008); // Bit3:和配臵寄存器#5 一起锁存RT 地址 [09h 寄存器]
//    rtiDelay_ms(100);
//    i = fpga_1553B_read_reg(0x08);
//    sci_printf("\r\nreg[08]_val=0x%04X\r\n", i);
//    rtiDelay_ms(100);

    fpga_1553B_write_reg(0x0009, 0x0855); // Bit11:使能扩展的过零点, Bit9=0:不使能间隔检查 Bit5~bit1:RT终端地址为 10 ，Bit0:校验 为 0
//    rtiDelay_ms(100);
//    i = fpga_1553B_read_reg(0x09);
//    sci_printf("\r\nreg[09]_val=0x%04X\r\n", i);
//    rtiDelay_ms(100);

    fpga_1553B_write_mem_block(0x0000, 0x00FF, 0x0000, ADDR_DATA_N_ADD);
    fpga_1553B_write_mem(0x0100, 0x0000); // 区域A栈指针 指向的 A栈地址为 0x0000, 则读取块状态字从 mem 0x0000 开始读取


    //方式码中断选择性表配置
    //发送状态字0x02  不带字发送
    //启动自测试0x03  不带字发送
    //发送矢量字0x10  带字发送
    //发送自测试字0x13 带字发送
    fpga_1553B_write_mem(0x108, 0x0000);
    fpga_1553B_write_mem(0x109, 0x0000);
    fpga_1553B_write_mem(0x10A, 0x000C); //发送状态字0x02  启动自测试0x03，不带字发送方式码中断选择按照table123设置
    fpga_1553B_write_mem(0x10B, 0x0009); //发送矢量字0x10  发送自测试字0x13
    //方式码数据
    //*矢量字* b3--快遥请求发送，b4--慢遥请求发送，b5--遥控指令返回数据请求发送，b6--内存下卸数据请求发送
    fpga_1553B_write_mem(0x0120, 0x0000); // 发送矢量字初始化为0

    //初始化RT查询表
    for(i=0;i<0x80;i++)
    {
        fpga_1553B_write_mem(0x0140+i, 0x0F40);
    }

    sub_addr_ctrl_config();


    fpga_1553B_write_reg(0x0001, 0x8F80);

    sci_printf("init_1553B over... [SUBADDR3_SLOWTM_PTR=0x%04X]\r\n", SUBADDR3_SLOWTM_PTR);
#if 0
//For to test
    fpga_1553B_write_mem(0x0120,0x0018);
#endif
}

void tc_proc(void)
{
    uint16_t update_flag = 0;
    uint16_t i = 0;
    uint16_t operator = 0x03;
    uint16_t cmd_len = 0;
    uint16_t xor_t = 0;
    uint16_t function_id = 0;

    update_flag = g_str_rx_data_from_bc.update_flag;

    if((update_flag&operator) == 0x03)
    {
        sci_printf(" --######--[tc_proc] subaddr 2 recv tc: --######--\r\n");
        for(i=0;i<128;i++)
        {
            sci_printf("%04X ",g_str_rx_data_from_bc.tc_data[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~operator;

        g_str_tc_back_data.content.tc_recv_num++;
        if((g_str_rx_data_from_bc.tc_data[0]&0x07FF) == 0x06A0)
        {
            g_str_tc_back_data.content.tc_recv_sta = 0x00; // APID 正确判定 赋值  [指令返回包数据格式] //08-15
            cmd_len = (g_str_rx_data_from_bc.tc_data[2]+1)>>1;
            xor_t = 0;
            for(i=0;i<cmd_len;i++)
            {
                xor_t ^= g_str_rx_data_from_bc.tc_data[3+i];
            }
            if((cmd_len > 0) && (xor_t == 0))
            {
                function_id = g_str_rx_data_from_bc.tc_data[3];
                if((function_id == 0x0000) || (function_id == 0x0003) ||
                   ((function_id >= 0x00A0) && (function_id <= 0x00AE)) ||
                   ((function_id >= 0x00B0) && (function_id <= 0x00C2)) || // changed by liubofei 2025/10/29
                   ((function_id >= 0x00C4) && (function_id <= 0x00CD)) )
                {
                    B1553_tc_Enqueue(&g_str_rx_data_from_bc.tc_data[3]);
                }
                else if(function_id == 0x0004)//在轨重构指令包
                {
                    g_u16_buf_B1553_update_cmd[0] = g_str_rx_data_from_bc.tc_data[3];
                    g_u16_buf_B1553_update_cmd[1] = g_str_rx_data_from_bc.tc_data[4];
                    g_u16_buf_B1553_update_cmd[2] = g_str_rx_data_from_bc.tc_data[5];
                    g_u16_buf_B1553_update_cmd[3] = g_str_rx_data_from_bc.tc_data[6];
                    g_u8_recv_update_cmd_flag = 0xFF;
                }
                else if(function_id == 0x00C3)// 地面站上注指令 add by liubofei 2025/10/29
                {
                    sci_printf("[1553] #### CMD: 0x00C3 ####\r\n");

                    B1553_tc_Enqueue(&g_str_rx_data_from_bc.tc_data[3]);
                    memcpy(g_buf_B1553_station_pos_cmd, &g_str_rx_data_from_bc.tc_data[3], 16);
                }
                else
                {
                    g_str_tc_back_data.content.tc_recv_sta = 0x33;
                }
            }
            else
            {
                g_str_tc_back_data.content.tc_recv_sta = 0x22;
            }
        }
        else
        {
            g_str_tc_back_data.content.tc_recv_sta = 0x11;
        }

        send_data_to_bc(g_str_tc_back_data.val,6,0x99);
    }
    if(((update_flag>>2)&operator) == 0x03)
    {
        sci_printf("subaddr 5 recv sc: \r\n");
        for(i=0;i<128;i++)
        {
            DBG_1553B("%04X ",g_str_rx_data_from_bc.sc_data[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~(operator<<2);

        g_str_tc_back_data.content.sc_recv_num++;
        if((g_str_rx_data_from_bc.tc_data[0]&0x07FF) == 0x06A0)
        {
            g_str_tc_back_data.content.sc_recv_sta = 0x00; // APID 正确判定 赋值  [指令返回包数据格式] //08-15
            cmd_len = (g_str_rx_data_from_bc.sc_data[2]+1)>>1;
            xor_t = 0;
            for(i=0;i<cmd_len;i++)
            {
                xor_t ^= g_str_rx_data_from_bc.sc_data[3+i];
            }
            if((cmd_len > 0) && (xor_t == 0))
            {
                function_id = g_str_rx_data_from_bc.sc_data[3];  //过滤 功能标识 码
                if((function_id == 0x0000) || (function_id == 0x0003) ||
                   ((function_id >= 0x00A0) && (function_id <= 0x00AE)) ||
                   ((function_id >= 0x00B0) && (function_id <= 0x00C2)) || // changed by liubofei 2025/10/29
                   ((function_id >= 0x00C4) && (function_id <= 0x00CD)) )
                {
                    B1553_tc_Enqueue(&g_str_rx_data_from_bc.sc_data[3]);
                }
                else if(function_id == 0x0004)//在轨重构指令包
                {
                    g_u16_buf_B1553_update_cmd[0] = g_str_rx_data_from_bc.tc_data[3];
                    g_u16_buf_B1553_update_cmd[1] = g_str_rx_data_from_bc.tc_data[4];
                    g_u16_buf_B1553_update_cmd[2] = g_str_rx_data_from_bc.tc_data[5];
                    g_u16_buf_B1553_update_cmd[3] = g_str_rx_data_from_bc.tc_data[6];
                    g_u8_recv_update_cmd_flag = 0xFF;
                }
                else if(function_id == 0x00C3)// 地面站上注指令 add by liubofei 2025/10/29
                {
                    B1553_tc_Enqueue(&g_str_rx_data_from_bc.sc_data[3]);
                    memcpy(g_buf_B1553_station_pos_cmd, &g_str_rx_data_from_bc.tc_data[3], 16);
                }
                else
                {
                    g_str_tc_back_data.content.sc_recv_sta = 0x33;
                }
            }
            else
            {
                g_str_tc_back_data.content.sc_recv_sta = 0x22;
            }
        }
        else
        {
            g_str_tc_back_data.content.sc_recv_sta = 0x11;
        }

        send_data_to_bc(g_str_tc_back_data.val,6,0x99);
    }
    if(((update_flag>>4)&operator) == 0x03)
    {
        sci_printf("subaddr 12 recv attitude: \r\n");
        for(i=0;i<64;i++)
        {
            DBG_1553B("%04X ",g_str_rx_data_from_bc.attitude_data[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~(operator<<4);
    }
    if(((update_flag>>6)&operator) == 0x03)
    {
        sci_printf("subaddr 13 recv sys_time_code: \r\n");
        for(i=0;i<4;i++)
        {
            sci_printf("%04X ",g_str_rx_data_from_bc.sys_time_code[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~(operator<<6);
    }
    if(((update_flag>>8)&operator) == 0x03)
    {
        sci_printf("subaddr 16 recv nav_time_code: \r\n");
        for(i=0;i<5;i++)
        {
            DBG_1553B("%04X ",g_str_rx_data_from_bc.nav_time_code[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~(operator<<8);
    }
    if(((update_flag>>10)&operator) == 0x03)
    {
        sci_printf("subaddr 17 recv nav_pos_info: \r\n");
        for(i=0;i<32;i++)
        {
            DBG_1553B("%04X ",g_str_rx_data_from_bc.nav_pos_info[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~(operator<<10);
    }
    if(((update_flag>>12)&operator) == 0x03)
    {
        sci_printf("subaddr 18 recv nav_orb_info: \r\n");
        for(i=0;i<32;i++)
        {
            DBG_1553B("%04X ",g_str_rx_data_from_bc.nav_orb_info[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~(operator<<12);
    }
    if(((update_flag>>14)&operator) == 0x03)
    {
        sci_printf("subaddr 19 recv other_orb_info: \r\n");
        for(i=0;i<84;i++)
        {
            DBG_1553B("%04X ",g_str_rx_data_from_bc.other_orb_info[i]);
        }
        sci_printf("\r\n");
        g_str_rx_data_from_bc.update_flag &= ~(operator<<14);
    }
    if(g_str_rx_data_from_bc.long_ring_test_flag == 0xff)
    {
        sci_printf("long ring test\r\n");
        g_str_rx_data_from_bc.long_ring_test_flag = 0x00;
    }
    if(g_str_rx_data_from_bc.sys_sync_flag == 0xff)
    {
        sci_printf("sys sync...\r\n");
        g_str_rx_data_from_bc.sys_sync_flag = 0x00;
    }

}

/* 入队列 */
void B1553_tc_Enqueue(uint16_t *data)
{
    if(g_str_tc_queue.size == 20)
    {
        return;
    }
//    memcpy(g_str_tc_queue.data[g_str_tc_queue.rear], data, 6);
//    sci_printf("[B1553_tc_Enqueue] data[0]:0x%04X, data[1]:0x%04X, data[2]:0x%04X\r\n", data[0], data[1], data[2]);
    g_str_tc_queue.data[g_str_tc_queue.rear][0] = data[0];
    g_str_tc_queue.data[g_str_tc_queue.rear][1] = data[1];
    g_str_tc_queue.data[g_str_tc_queue.rear][2] = data[2];
    /* 队尾指针溢出则复位 */
    g_str_tc_queue.rear = (g_str_tc_queue.rear+1)%20;

    g_str_tc_queue.size++;
}

/* 出队列 */
void B1553_tc_Dequeue(uint16_t *data)
{
    if (g_str_tc_queue.size == 0)
    {
        return;
    }
//    memcpy(data, g_str_tc_queue.data[g_str_tc_queue.front], 3);
    data[0] = g_str_tc_queue.data[g_str_tc_queue.front][0];
    data[1] = g_str_tc_queue.data[g_str_tc_queue.front][1];
    data[2] = g_str_tc_queue.data[g_str_tc_queue.front][2];
    /* 队首指针溢出则复位 */
    g_str_tc_queue.front = (g_str_tc_queue.front+1)%20;

    g_str_tc_queue.size--;
}


void emif_update_raw_crc(void)
{
     //耗时 emif  Mram  3份
    if(g_u32_update_data_len <= 150*1024)//150KB
    {
        g_u16_image_m_crc[0] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR0,g_u32_update_data_len);
        g_u16_image_m_crc[1] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR1,g_u32_update_data_len);
        g_u16_image_m_crc[2] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR2,g_u32_update_data_len);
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
    }
    else
    {
        g_str_slow_tm_data.tm.sys_tm.update_image_crc = 0;
    }

}


void tctm_data_init(void)
{
    uint32_t mcu_src = 0xff;

    memset(&g_str_slow_tm_data, 0, sizeof(slow_tm_t));
    memset(&g_str_fast_tm_data, 0, sizeof(fast_tm_t));
    memset(&g_str_tc_back_data, 0, sizeof(tc_back_t));

    g_str_slow_tm_data.tm.board_tm.ver = 0;
    g_str_slow_tm_data.tm.board_tm.type = 0;
    g_str_slow_tm_data.tm.board_tm.aux_header_flag = 0;
    g_str_slow_tm_data.tm.board_tm.apid = 0x06A2;
    g_str_slow_tm_data.tm.board_tm.group_flag = 0x3;
    g_str_slow_tm_data.tm.board_tm.src_pak_num = 0;
    g_str_slow_tm_data.tm.board_tm.data_len = TM_SLOW_BOARD_LEN;

    g_str_slow_tm_data.tm.sys_tm.ver = 0;
    g_str_slow_tm_data.tm.sys_tm.type = 0;
    g_str_slow_tm_data.tm.sys_tm.aux_header_flag = 0;
    g_str_slow_tm_data.tm.sys_tm.apid = 0x06A3;
    g_str_slow_tm_data.tm.sys_tm.group_flag = 0x3;
    g_str_slow_tm_data.tm.sys_tm.src_pak_num = 0;
    g_str_slow_tm_data.tm.sys_tm.data_len = TM_SLOW_SYS_LEN;


    g_str_slow_tm_data.tm.ver_tm.ver = 0;
    g_str_slow_tm_data.tm.ver_tm.type = 0;
    g_str_slow_tm_data.tm.ver_tm.aux_header_flag = 0;
    g_str_slow_tm_data.tm.ver_tm.apid = 0x06A4;
    g_str_slow_tm_data.tm.ver_tm.group_flag = 0x3;
    g_str_slow_tm_data.tm.ver_tm.src_pak_num = 0;
    g_str_slow_tm_data.tm.ver_tm.data_len = TM_SLOW_VER_LEN;

    mcu_src = *(uint32_t *)IMAGE_SRC_REG;
    if(mcu_src == 0xFFFF)//更新区
    {
        g_str_slow_tm_data.tm.sys_tm.mcu_src = 0x03;
    }
    else//基础区
    {
        g_str_slow_tm_data.tm.sys_tm.mcu_src = 0x00;
    }

    g_str_slow_tm_data.tm.sys_tm.mcu_load_cnt = 1;
    g_str_slow_tm_data.tm.sys_tm.mcu_rst_cnt = 0;
    g_str_slow_tm_data.tm.sys_tm.update_sta = 0;

    g_str_slow_tm_data.tm.sys_tm.bootloader_check_flag = 0;
    g_str_slow_tm_data.tm.sys_tm.bootloader_crc = 0xAABB;
    g_str_slow_tm_data.tm.sys_tm.raw_image_crc = 0xCCDD;
    g_str_slow_tm_data.tm.sys_tm.update_image_crc = 0x0000;

    g_u32_flash_image_len = FLASH_IMAGE_LEN;
    g_u16_image_flash_crc = crc16_emif_unaligned((uint32_t*)FLASH1_APP_ADDR,g_u32_flash_image_len);
    g_str_slow_tm_data.tm.sys_tm.raw_image_crc = g_u16_image_flash_crc;

    g_u32_update_data_len = *(uint32_t*)IMAGE_LEN_REG;

    /*
     //耗时 emif  Mram  3份
    if(g_u32_update_data_len <= 150*1024)//150KB
    {
        g_u16_image_m_crc[0] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR0,g_u32_update_data_len);
        g_u16_image_m_crc[1] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR1,g_u32_update_data_len);
        g_u16_image_m_crc[2] = crc16_emif_unaligned((uint32_t*)IMAGE_ADDR2,g_u32_update_data_len);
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
    }
    else
    {
        g_str_slow_tm_data.tm.sys_tm.update_image_crc = 0;
    }
    */


    memset(g_str_slow_tm_data.tm.sys_tm.res,0x00,2);
    memset(g_str_slow_tm_data.tm.sys_tm.res3,0x00,19);
    memset(g_str_slow_tm_data.tm.sys_tm.res4,0x00,10);

    /*************************************************************/
    g_str_slow_tm_data.tm.sys_tm.kp = 0.1;
    g_str_slow_tm_data.tm.sys_tm.ki = 0.2;
    g_str_slow_tm_data.tm.sys_tm.kd = 0.3;
    g_str_slow_tm_data.tm.sys_tm.int_amp_th = 1.0;
    g_str_slow_tm_data.tm.sys_tm.angle_vel_th_coef = 1.2;
    g_str_slow_tm_data.tm.sys_tm.angle_vel_th = -1.4;
    g_str_slow_tm_data.tm.sys_tm.angle_acc_th = 10.8;
    g_str_slow_tm_data.tm.sys_tm.x_min_search_angle = 320.8;
    g_str_slow_tm_data.tm.sys_tm.y_min_search_angle = 23.1;
    g_str_slow_tm_data.tm.sys_tm.x_v_th = 567.89;
    g_str_slow_tm_data.tm.sys_tm.y_v_th = -567.89;
    g_str_slow_tm_data.tm.sys_tm.x_angle_th = 300;
    g_str_slow_tm_data.tm.sys_tm.y_angle_th = 200;
    /*************************************************************/

    /************************************************************/
    g_str_slow_tm_data.tm.sys_tm.switch_step = 1.0; //某一轴最大连续搜索步数
    g_str_slow_tm_data.tm.sys_tm.fai_err_min = 1.0;
    g_str_slow_tm_data.tm.sys_tm.theta_err_min = 1.0;
    g_str_slow_tm_data.tm.sys_tm.pre_point_time = 1.0;
    g_str_slow_tm_data.tm.sys_tm.signal_power_low = 1.0;
    g_str_slow_tm_data.tm.sys_tm.signal_power_high = 1.0;
    /************************************************************/

    //////////////////////////////////////////////////////////////////////////////////////////////////

    g_str_fast_tm_data.tm.eng_tm.ver = 0;
    g_str_fast_tm_data.tm.eng_tm.type = 0;
    g_str_fast_tm_data.tm.eng_tm.aux_header_flag = 0;
    g_str_fast_tm_data.tm.eng_tm.apid = 0x06A0;
    g_str_fast_tm_data.tm.eng_tm.group_flag = 0x3;
    g_str_fast_tm_data.tm.eng_tm.src_pak_num = 0;
    g_str_fast_tm_data.tm.eng_tm.data_len = TM_FAST_ENG_DATA_LEN;

    g_str_fast_tm_data.tm.time_tm.ver = 0;
    g_str_fast_tm_data.tm.time_tm.type = 0;
    g_str_fast_tm_data.tm.time_tm.aux_header_flag = 0;
    g_str_fast_tm_data.tm.time_tm.apid = 0x06A1;
    g_str_fast_tm_data.tm.time_tm.group_flag = 0x3;
    g_str_fast_tm_data.tm.time_tm.src_pak_num = 0;
    g_str_fast_tm_data.tm.time_tm.data_len = TM_FAST_TIME_DATA_LEN;


    g_str_tc_back_data.content.ver = 0;
    g_str_tc_back_data.content.type = 0;
    g_str_tc_back_data.content.aux_header_flag = 0;
    g_str_tc_back_data.content.apid = 0x06A0;
    g_str_tc_back_data.content.group_flag = 0x3;
    g_str_tc_back_data.content.src_pak_num = 0;
    g_str_tc_back_data.content.data_len = 5;//6-1

//    sci_printf("\r\n tctm_data_init End... ... \r\n");
}

