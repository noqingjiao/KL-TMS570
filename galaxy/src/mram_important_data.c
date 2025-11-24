/*
 * 版本:1.00
 * 时间:2025
 * 说明:Mram 关键数据
 * 编写:liubofei
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <mram_important_data.h>
#include "sci_printf.h"
#include "MrGlobal.h"
#include "HL_gio.h"

#define DEBUG
//#undef DEBUG
#ifdef DEBUG
#define DBG(x...) sci_printf(x)
#else
#define DBG(x...)
#endif

//void mram_data_write(uint32 appxaddr, void * val)
void mram_data_write(uint32_t appxaddr, uint32_t val)
{
    volatile uint32_t* addrPtr = (uint32_t*)appxaddr;

    *addrPtr = val;
}

void mram_data_write_all_area(uint32_t appxaddr, uint32_t val, uint32_t addr_offset)
{
    volatile uint32_t* main_ptr = (uint32_t*)appxaddr;
    volatile uint32_t* backup1_ptr = (uint32_t*)(appxaddr + addr_offset);
    volatile uint32_t* backup2_ptr = (uint32_t*)(appxaddr + 2 * addr_offset);

    *main_ptr = val;
    *backup1_ptr = val;
    *backup2_ptr = val;
}

uint32_t mram_data_read(uint32_t appxaddr)
{
    uint32_t data_tmp;
    volatile uint32_t* addrPtr = (uint32_t*)appxaddr;

    data_tmp = *addrPtr;

    return data_tmp;
}

uint32_t mram_data_read_and_tmr(uint32_t appxaddr, uint32_t addr_offset)
{
    uint32_t data_tmp, data0, data1, data2;
    volatile uint32_t* main_ptr = (uint32_t*)appxaddr;
    volatile uint32_t* backup1_ptr = (uint32_t*)(appxaddr + addr_offset);
    volatile uint32_t* backup2_ptr = (uint32_t*)(appxaddr + 2 * addr_offset);

    data0 = *main_ptr;
    data1 = *backup1_ptr;
    data2 = *backup2_ptr;

    if((data0^data1) || (data1^data2) || (data0^data2))
    {
//        sci_printf("Different !!!! \n");

        data_tmp = (data0&data1)^(data1&data2)^(data0&data2);

        if (data_tmp != data0)
        {
            *main_ptr = data_tmp; //数据回写
        }
        if (data_tmp != data1)
        {
            *backup1_ptr = data_tmp;
        }
        if (data_tmp != data2)
        {
            *backup2_ptr = data_tmp;
        }
    }
    else
    {
//        sci_printf("Same !!!! \n");
        data_tmp = data0;
    }

    return data_tmp;
}

void read_mram_data_to_str_init(void)
{
    uint8_t i;
    /*零位角*/
    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_FAI_THETA_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_FAI_THETA(0), MRAM_BACKUP_OFFSET);

        MrdrParam.fai_zero = (float)(converter_data.u_val >> 16) * 360 / 65536;
        MrdrParam.theta_zero = (float)(converter_data.u_val & 0xFFFF) * 360 / 65536;

        sci_printf("[Mram Read Data fai] float: %f  \r\n", (float)(converter_data.u_val >> 16) * 360 / 65536);
        sci_printf("[Mram Read Data theta] float: %f \r\n", (float)(converter_data.u_val & 0xFFFF) * 360 / 65536);
    }


//    gioToggleBit(gioPORTA, 5);

    /*KP*/
    //放到 main() 开始，读取 MRAM 关键数据并赋值
    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_KP_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_KP(0), MRAM_BACKUP_OFFSET);
        MrdrParam.Kp = converter_data.f_val;
        sci_printf("[Mram Read Data [Kp] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    /*Ki*/
    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_KI_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_KI(0), MRAM_BACKUP_OFFSET);
        MrdrParam.Ki = converter_data.f_val;
        sci_printf("[Mram Read Data [Ki] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_KD_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_KD(0), MRAM_BACKUP_OFFSET);
        MrdrParam.Kd = converter_data.f_val;
        sci_printf("[Mram Read Data [Kd] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_UM_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_UM(0), MRAM_BACKUP_OFFSET);
        MrdrParam.Um = converter_data.f_val;
        sci_printf("[Mram Read Data [Um] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_W_LIM_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_W_LIM(0), MRAM_BACKUP_OFFSET);
        MrdrParam.w_lim = converter_data.f_val;
        sci_printf("[Mram Read Data [w_lim] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    gioToggleBit(gioPORTA, 5);

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_A_LIM_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_A_LIM(0), MRAM_BACKUP_OFFSET);
        MrdrParam.a_lim = converter_data.f_val;
        sci_printf("[Mram Read Data [a_lim] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_A_MAX_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_A_MAX(0), MRAM_BACKUP_OFFSET);
        MrdrParam.a_max = converter_data.f_val;
        sci_printf("[Mram Read Data [a_max] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }


    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_KW_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_KW_MAX(0), MRAM_BACKUP_OFFSET);
        MrdrParam.kw = converter_data.f_val;
        sci_printf("[Mram Read Data [kw] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_FAI_STEP_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_FAI_STEP(0), MRAM_BACKUP_OFFSET);
        MrdrParam.fai_step = converter_data.f_val;
        sci_printf("[Mram Read Data [fai_step] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_THETA_STEP_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_THETA_STEP(0), MRAM_BACKUP_OFFSET);
        MrdrParam.theta_step = converter_data.f_val;
        sci_printf("[Mram Read Data [fai_step] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    gioToggleBit(gioPORTA, 5);

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_FAI_STOP_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_FAI_STOP(0), MRAM_BACKUP_OFFSET);
        MrdrParam.fai_stop = converter_data.f_val;
        sci_printf("[Mram Read Data [fai_stop] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_THETA_STOP_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_THETA_STOP(0), MRAM_BACKUP_OFFSET);
        MrdrParam.theta_stop = converter_data.f_val;
        sci_printf("[Mram Read Data [theta_stop] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_FAI_MIN_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_FAI_MIN(0), MRAM_BACKUP_OFFSET);
        MrdrParam.fai_min = converter_data.f_val;
        sci_printf("[Mram Read Data [fai_min] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_THETA_MIN_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_THETA_MIN(0), MRAM_BACKUP_OFFSET);
        MrdrParam.theta_min = converter_data.f_val;
        sci_printf("[Mram Read Data [theta_min] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_SIGNAL_POWER_LOW_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_SIGNAL_POWER_LOW(0), MRAM_BACKUP_OFFSET);
        MrdrParam.signal_power_low = converter_data.f_val;
        sci_printf("[Mram Read Data [signal_power_low] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    gioToggleBit(gioPORTA, 5);

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_SIGNAL_POWER_HIGH_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_SIGNAL_POWER_HIGH(0), MRAM_BACKUP_OFFSET);
        MrdrParam.signal_power_high = converter_data.f_val;
        sci_printf("[Mram Read Data [signal_power_high] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_SWITCH_STEP_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_SWITCH_STEP(0), MRAM_BACKUP_OFFSET);
        MrdrParam.switch_step = converter_data.f_val;
        sci_printf("[Mram Read Data [switch_step] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_PRE_POINT_TIME_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_PRE_POINT_TIME(0), MRAM_BACKUP_OFFSET);
        MrdrParam.pre_point_time = converter_data.f_val;
        sci_printf("[Mram Read Data [pre_point_time] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_FAI_ERR_MIN_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_FAI_ERR_MIN(0), MRAM_BACKUP_OFFSET);
        MrdrParam.fai_err_min = converter_data.f_val;
        sci_printf("[Mram Read Data [fai_err_min] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_THETA_ERR_MIN_FLAG(0), MRAM_BACKUP_OFFSET))
    {
        converter_data.u_val = mram_data_read_and_tmr(DATA_THETA_ERR_MIN(0), MRAM_BACKUP_OFFSET);
        MrdrParam.theta_err_min = converter_data.f_val;
        sci_printf("[Mram Read Data [theta_err_min] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
    }

    gioToggleBit(gioPORTA, 5);

    for(i = 1; i <= 15; i++)
    {
        if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_STATION_POS_FLAG(0, i), MRAM_BACKUP_OFFSET))
        {
            converter_data.u_val = mram_data_read_and_tmr(DATA_STATION_POS_X(0, i), MRAM_BACKUP_OFFSET);
            E_R0_sta[i][0] = converter_data.f_val;

            converter_data.u_val = mram_data_read_and_tmr(DATA_STATION_POS_Y(0, i), MRAM_BACKUP_OFFSET);
            E_R0_sta[i][1] = converter_data.f_val;

            converter_data.u_val = mram_data_read_and_tmr(DATA_STATION_POS_Z(0, i), MRAM_BACKUP_OFFSET);
            E_R0_sta[i][2] = converter_data.f_val;

            sci_printf("[Mram Read Data [Station_pos[%d]] float: %f  %f  %f\r\n", i, E_R0_sta[i][0], E_R0_sta[i][1], E_R0_sta[i][2]);
        }
    }


}
