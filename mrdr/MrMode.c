/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrMode.c
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：模式
 * 修改
 */

#include <math.h>
#include <string.h>
#include "MrConf.h"
#include "sci_printf.h"
#include "YHInlToFixDcm.h"
#include "xy_euart.h"
#include "tctm_fpga.h"
#include "rti_delay.h"

#define DEBUG_PRI

static TypeMrdrMode MrdrMode;
extern void SmuMainBefore();
uint8_t buf_fpga_test[12] = {0};
TypeMrdrEngOut  g_msg;

/* 抓取模式阶段 */
uint32_tt MrFetchModeStage(void)
{
    return MrdrMode.stage;
} 

#if 1
// [ xy_axis: 0:X   1:Y ]   [close_open_loop: 0:close  1:open]
void SmuMainAfter_eng_close_open_loop(uint8_t xy_axis, uint8_t close_open_loop)
{
    uint16_t engaa_freq, engaa_step, engaa_angle;
    uint16_t engbb_freq, engbb_step, engbb_angle;

    uint16_t epdu_calc, epdu_calc_get;

    //读取结构体获取相关数据，
    MrEngOutFetch(&g_msg);

//    sci_printf("MrdrCollect.fai_m_xb=%f , MrdrCollect.theta_m_xb=%f\r\n", MrdrCollect.fai_m_xb, MrdrCollect.theta_m_xb);
//    sci_printf("XXXXX = %d   %f  %f  %d\r\n", msg.engaa_dir, msg.engaa_freq, msg.engaa_step, msg.engaa_mode);
//    sci_printf("YYYYY = %d   %f  %f  %d\r\n", msg.engbb_dir, msg.engbb_freq, msg.engbb_step, msg.engbb_mode);

    if((1 == xy_axis) &&  (0 == MrdrEngFlag.eng_f_bb))/* Y轴 */
    {
        //计算 频率, 步数
        engbb_freq = (uint16_t)(g_msg.engbb_freq * 256);
        engbb_step = (uint16_t)(g_msg.engbb_step);
        engbb_angle = (uint16_t)(g_msg.engbb_angle * 65536 / 360);

//        sci_printf("g_msg.engbb_angle = %f\r\n", g_msg.engbb_angle);

        /* Y轴 */
        buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
        buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
        //if(msg.engaa_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        if(g_msg.engbb_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        {
            MrdrEngFlag.eng_f_bb = 1;

            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xB2;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
        //else if(msg.engaa_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        else if(g_msg.engbb_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        {
            MrdrEngFlag.eng_f_bb = 1;

            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xB3;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
        else    /* 电机的速度模式 */
        {
//            sci_printf("YYYYY Speed Mode\r\n");

            if(g_msg.engbb_dir == ENG_DIR_POS)    /* 正向 */
            {
                if(0 == close_open_loop) //闭环
                {
                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xB4; //正向
                    buf_fpga_test[6]= (engbb_freq >> 8) & 0xFF ; buf_fpga_test[7]= engbb_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engbb_angle >> 8) & 0xFF ; buf_fpga_test[9]=engbb_angle & 0xFF; //电机绝对目标角度
                }
                else //开环
                {
                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xB6; //正向
                    buf_fpga_test[6]= (engbb_freq >> 8) & 0xFF ; buf_fpga_test[7]= engbb_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engbb_step >> 8) & 0xFF ; buf_fpga_test[9]=engbb_step & 0xFF; //步数
                }
            }
            else /* 反向 */
            {
                if(0 == close_open_loop) //闭环
                {
                   // sci_printf(engbb_angle

                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xB5; //反向
                    buf_fpga_test[6]= (engbb_freq >> 8) & 0xFF ; buf_fpga_test[7]= engbb_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engbb_angle >> 8) & 0xFF ; buf_fpga_test[9]=engbb_angle & 0xFF; //电机绝对目标角度
                }
                else
                {
                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xB7; //反向
                    buf_fpga_test[6]= (engbb_freq >> 8) & 0xFF ; buf_fpga_test[7]= engbb_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engbb_step >> 8) & 0xFF ; buf_fpga_test[9]=engbb_step & 0xFF; //步数
                }
            }
        }

        epdu_calc = GSPP_checksum_Fpga_Ctrl(&buf_fpga_test[2], 8);
        buf_fpga_test[10] = epdu_calc & 0xFF;

        euart_send(EUART_FPGA, buf_fpga_test, 11);

        hexDump("FPGA [ Y ] ", (void *)buf_fpga_test, 11);
    }
    else if((0 == xy_axis) && (0 == MrdrEngFlag.eng_f_aa))
    {
        //计算 频率, 步数
        engaa_freq = (uint16_t)(g_msg.engaa_freq * 256);
        engaa_step = (uint16_t)(g_msg.engaa_step);
        engaa_angle = (uint16_t)(g_msg.engaa_angle * 65536 / 360);

//        sci_printf("g_msg.engaa_angle = %f\r\n", g_msg.engaa_angle);

        /* X轴 */
        buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
        buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
    //    if(msg.engbb_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        if(g_msg.engaa_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        {
            MrdrEngFlag.eng_f_aa = 1;

            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xA2;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
    //    else if(msg.engbb_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        else if(g_msg.engaa_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        {
            MrdrEngFlag.eng_f_aa = 1;

            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xA3;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
        else    /* 电机的速度模式 */
        {
//            sci_printf("XXXXXX Speed Mode\r\n");

            if(g_msg.engaa_dir == ENG_DIR_POS)    /* 正向 */
            {
                if(0 == close_open_loop) //闭环
                {
                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xA4; //正向
                    buf_fpga_test[6]= (engaa_freq >> 8) & 0xFF ; buf_fpga_test[7]= engaa_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engaa_angle >> 8) & 0xFF ; buf_fpga_test[9]=engaa_angle & 0xFF; //电机绝对目标角度
                }
                else //开环
                {
                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xA6; //正向
                    buf_fpga_test[6]= (engaa_freq >> 8) & 0xFF ; buf_fpga_test[7]= engaa_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engaa_step >> 8) & 0xFF ; buf_fpga_test[9]=engaa_step & 0xFF; //步数
                }
            }
            else /* 反向 */
            {
                if(0 == close_open_loop) //闭环
                {
                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xA5; //反向
                    buf_fpga_test[6]= (engaa_freq >> 8) & 0xFF ; buf_fpga_test[7]= engaa_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engaa_angle >> 8) & 0xFF ; buf_fpga_test[9]=engaa_angle & 0xFF; //电机绝对目标角度
                }
                else
                {
                    buf_fpga_test[4]=0x0E;
                    buf_fpga_test[5] = 0xA7; //反向
                    buf_fpga_test[6]= (engaa_freq >> 8) & 0xFF ; buf_fpga_test[7]= engaa_freq & 0xFF; //频率
                    buf_fpga_test[8]= (engaa_step >> 8) & 0xFF ; buf_fpga_test[9]=engaa_step & 0xFF; //步数
                }
            }
        }

        epdu_calc = GSPP_checksum_Fpga_Ctrl(&buf_fpga_test[2], 8);
        buf_fpga_test[10] = epdu_calc & 0xFF;

        euart_send(EUART_FPGA, buf_fpga_test, 11);

        hexDump("FPGA [ X ] ", (void *)buf_fpga_test, 11);
    }
}
#endif

#if 1
/*
 // 遥测包数据结构
typedef struct {
    uint8_t header1;           // 帧头1: 0xEB
    uint8_t header2;           // 帧头2: 0x90
    uint8_t cmd_type;          // 指令类型: 0x00
    uint8_t data_length;       // 有效数据长度
    uint8_t machine_id;        // AB机标识: 0-A机, 1-B机
    uint8_t voltage_data[4];   // 电压强度信号(AD采集原始数据)
    uint8_t week_time[2];      // 当前时间-周(起点2025年1月1日)
    uint8_t ms_time[4];        // 当前时间-毫秒
    uint8_t voltage_count;     // 当前极值电压传输计数
    uint8_t checksum;          // 校验和
} __attribute__((packed)) telemetry_packet_t;
 */

// 主处理函数：检测并读取两个串口的数据
//uint8_t ad_rx_buffer[64];
#define AD_SEARCH_POWER_DATA_LEN    17
uint8_tt buf_test[256] = {0x0};
uint32_tt   adc_voltage = 0;

// 将4个8bit数据转换为十进制电压值
float adc_to_voltage(uint16_tt data)
{
    // 组合4个8bit数据为32位整数
    //uint32_t raw_value = (data1 << 24) | (data2 << 16) | (data3 << 8) | data4;
    uint16_tt raw_value = data;

    // 转换为电压值 (0-5V范围)
    float voltage = (raw_value / 65535.0) * 5.0;  // 2^32 - 1 = 4294967295 //2^16 - 1 = 65535

    return voltage;
}

void process_fpga_uart_data(void)
{
    uint8_tt len_a = 0, len_b = 0;
    uint8_tt i,j;
    uint8_t *buf = NULL;
    uint16_tt raw_data = 0x00;
    //float signal_power_tmp = 0.0;
    uint16_t epdu_calc, epdu_calc_get;;

#if 1
    for(i = 0; i < 3; i++)
    {
        len_a = euart_rxfifo_len(EUART_RS422_3);
        len_b = euart_rxfifo_len(EUART_RS422_4);

        sci_printf("\r\nlen_a=%d len_b=%d\r\n", len_a, len_b);

        if(((len_a >= AD_SEARCH_POWER_DATA_LEN) && (len_a < 32)) ||
           ((len_b >= AD_SEARCH_POWER_DATA_LEN) && (len_a < 32)) )
        {
            sci_printf("\r\n####################\r\n");
            buf = malloc(AD_SEARCH_POWER_DATA_LEN);

            if(buf == NULL)
            {
                return;
            }

            if(len_a >= AD_SEARCH_POWER_DATA_LEN)
            {
                len_a = euart_recv(EUART_RS422_3, buf, 17);
            #if 0
                epdu_calc = GSPP_checksum_Fpga_Ctrl(&buf[2], AD_SEARCH_POWER_DATA_LEN - 3);
                if(epdu_calc != &buf[16])
                {
                    sci_printf("#### Check Sum Error ####\r\n");
                    break;
                }
            #endif
                memcpy(&raw_data, &buf[7], 2); // 只取 低 16 bit

                //signal_power_tmp = adc_to_voltage(raw_data);

                MrdrParam.signal_power = adc_to_voltage(raw_data);
                MrdrParam.voltage_sta = 0x00;

                /*
                sci_printf("[UART_3] MrdrParam.signal_power=%f\r\n", MrdrParam.signal_power);
                for( j = 0; j < 16; j++)
                    sci_printf(" 0x%02X", buf[j]);
                */
            }
            else
            {
                len_b = euart_recv(EUART_RS422_4, buf, 17);
            #if 0
                epdu_calc = GSPP_checksum_Fpga_Ctrl(&buf[2], AD_SEARCH_POWER_DATA_LEN - 3);
                if(epdu_calc != &buf[16])
                {
                    sci_printf("#### Check Sum Error ####\r\n");
                    break;
                }
            #endif
                memcpy(&raw_data, &buf[7], 2); // 只取 低 16 bit

                //signal_power_tmp = adc_to_voltage(raw_data);

                MrdrParam.signal_power = adc_to_voltage(raw_data);
                MrdrParam.voltage_sta = 0x00;

                /*
                sci_printf("[UART_4] MrdrParam.signal_power=%f\r\n", MrdrParam.signal_power);

                for( j = 0; j < 16; j++)
                    sci_printf(" 0x%02X", buf[j]);
                */
            }

            free(buf);
            buf = NULL;

            break;
            //return;
        }
        else
        {
            rtiDelay_ms(1);
        }
    }
    /*
    if((signal_power_tmp >= 0.0) && (signal_power_tmp <= 5.0)) // 防止采集的数据异常,保证数据有效性, 不满足则保持上次的值，不更新，[使用4字节uint32 数据, 使用uint16 可以不使用]
    {
        MrdrParam.signal_power = signal_power_tmp;
    }
    */
    //复位RX fifo， 更新极值电压状态
    if((i >= 3) && ((len_a < AD_SEARCH_POWER_DATA_LEN) || (len_b < AD_SEARCH_POWER_DATA_LEN)))
    {
        MrdrParam.voltage_sta = 0xFF;
        //rst_euart_rxfifo_len(EUART_RS422_3);
        //rst_euart_rxfifo_len(EUART_RS422_4);
    }

#else
    //For To Test
    len_a = euart_rxfifo_len(EUART_RS422_3);
    len_b = euart_rxfifo_len(EUART_RS422_4);

    sci_printf("\r\nlen_a=%d len_b=%d\r\n", len_a, len_b);

    euart_recv(EUART_RS422_4, buf_test, 17);
    for( j = 0; j < 17; j++)
    {
        sci_printf(" 0x%02X ", buf_test[j]);
    }
    memset(&buf_test, 0, 17);

    sci_printf(" \r\n", buf_test[j]);
    /*
    if(len_a >= 17)
    {
        buf = malloc(len_a);
        euart_recv(EUART_RS422_3, buf, len_a);

        for( j = 0; j < len_a; j++)
            sci_printf(" 0x%02X", buf[j]);

    }
     else if(len_b >= 17)
     {
        buf = malloc(len_b);
        euart_recv(EUART_RS422_4, buf, len_b);

        for( j = 0; j < len_b; j++)
            sci_printf(" 0x%02X", buf[j]);
     }
    */
    free(buf);
    buf = NULL;
#endif

    return;

}
#endif

/* 模式暂存 */
void MrModeCached(void)
{
     MrdrRadio.track_mode_last = MrdrRadio.track_mode;
}

/* 每拍运行前的初始化 */
void MrPerRunInit(void)
{
    uint32_tt i = 0;

    /* 跟踪模式发生切换，进行初始化操作 */
    if (MrdrRadio.track_mode != MrdrRadio.track_mode_last)
    {
         MrdrRect.cyc_cnt = 0;
         //MrdrRect.ck_cnt = 0;   //程控首拍标志位清零
         //MrdrRect.ck_cnt_fai = 0;
         //MrdrRect.ck_cnt_theta = 0;
         memset(&MrdrMode, 0, sizeof(MrdrMode));
    }

    /* 控制输出初始化 */
    for (i = 0; i < 2; i++) {
        //MrdrCal.eng_mode[i] = ENG_MODE_STANDBY; //暂时关闭
        MrdrCal.eng_dir[i]  = ENG_DIR_POS;
        MrdrCal.eng_spdcmd[i] = 0.0;
        MrdrCal.eng_freq[i]   = 0.0;
        MrdrCal.eng_step[i]   = 0.0;
    }
    memset(&MrdrEngOut, 0, sizeof(MrdrEngOut));
}

/* 无控模式*/ /*待机模式*/
void MrModeNone(void)
{
    uint32_tt i = 0;

    for (i = 0; i < 2; i++) {
        MrdrCal.eng_mode[i] = ENG_MODE_STANDBY;
//        MrdrEngOut.eng_f_aa = 1;
//        MrdrEngOut.eng_f_bb = 1;

    }
}

#if 0
//原来算法
/* 程控跟踪模式 */
void MrModeProTrack(void)
{
    MrdrCal.fai_aim       = MrdrRadio.fai_cmd;
    MrdrCal.theta_aim     = MrdrRadio.theta_cmd;
    MrdrCal.eng_mode[0]   = ENG_MODE_SPEED;
    MrdrCal.eng_mode[1]   =  ENG_MODE_SPEED;

    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    /* 增加对程控跟踪角度限幅 */
    MrdrEngIn.ang_aim[0]  = DblLimitRange(MrdrEngIn.ang_aim[0], MrdrParam.fai_llim, MrdrParam.fai_hlim );
    MrdrEngIn.ang_aim[1]  = DblLimitRange(MrdrEngIn.ang_aim[1], MrdrParam.theta_llim, MrdrParam.theta_hlim );
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];
    
#if 1
    MrCtrlCmdCal_backup(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */
#else
    MrCtrlCmdCal(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */ 
#endif

    MrCtrlCmdPol(&MrdrEngIn, &MrdrParam, &MrdrCal);              /* 极性处理 */     
}
#else
/* 程控跟踪模式 */
void MrModeProTrack(void)
{
    uint32_tt i = 0, j = 0;
    double A_i2e[3][3];
    double t0_ms_temp = 0.0;

//    MrdrEngOut.eng_f_aa = 0;
//    MrdrEngOut.eng_f_bb = 0;
#ifdef DEBUG_PRI
    sci_printf("[6]data->current_orbit.a:  %.10f\r\n", MrdrRadio.current_orbit.a);  //%e 科学打印
    sci_printf("[6]data->current_orbit.e:  %.10f\r\n", MrdrRadio.current_orbit.e);
    sci_printf("[6]data->current_orbit.i:  %.10f\r\n", MrdrRadio.current_orbit.i);
    sci_printf("[6]data->current_orbit.OMG:  %.10f\r\n", MrdrRadio.current_orbit.OMG);
    sci_printf("[6]data->current_orbit.w:  %.10f\r\n", MrdrRadio.current_orbit.w);
    sci_printf("[6]data->current_orbit.f:  %.10f\r\n", MrdrRadio.current_orbit.f);
#endif
    // 轨道六根数计算 -> R0_sat, V0_sat
    orb2rv(MrdrRadio.current_orbit, MrdrRadio.R0_sat, MrdrRadio.V0_sat);  //验证OK

#ifdef DEBUG_PRI

    for(i = 0; i < 3; i++)
        sci_printf("R0_sat[%d]: %.10f  V0_sat[%d]:%.10f \r\n", i, MrdrRadio.R0_sat[i], i, MrdrRadio.V0_sat[i]);


    sci_printf("[4]MrdrRadio.Quaternion.W  %.10f\r\n", MrdrRadio.Quaternion.W);
    sci_printf("[4]MrdrRadio.Quaternion.Vec[0]:  %.10f\r\n", MrdrRadio.Quaternion.Vec[0]);
    sci_printf("[4]MrdrRadio.Quaternion.Vec[1]:  %.10f\r\n", MrdrRadio.Quaternion.Vec[1]);
    sci_printf("[4]MrdrRadio.Quaternion.Vec[2]:  %.10f\r\n", MrdrRadio.Quaternion.Vec[2]);

    sci_printf("\r\n");

    sci_printf("[3]MrdrRadio.wbi_deg[0]:  %.10f\r\n", MrdrRadio.wbi_deg[0]);
    sci_printf("[3]MrdrRadio.wbi_deg[1]:  %.10f\r\n", MrdrRadio.wbi_deg[1]);
    sci_printf("[3]MrdrRadio.wbi_deg[2]:  %.10f\r\n", MrdrRadio.wbi_deg[2]);

    sci_printf("\r\n");
#endif
    // 四元数 -> Ai2b
    QuatConvMatrix(MrdrRadio.Quaternion, MrdrRadio.Ai2b); //验证OK

#ifdef DEBUG_PRI
    for(i = 0; i < 3; i++)
    {
        for(j = 0; j < 3; j++)
            sci_printf("Ai2b[%d][%d]: %.10f ", i, j, MrdrRadio.Ai2b[i][j]);

        sci_printf("\r\n");
    }
#endif

    t0_ms_temp = MrdrRadio.t0_ms_double/10000 + 1230768000.0;  //1970年1月1日 <-> 2009年1月1日 差值
    sci_printf("\r\n MrdrRadio.t0_ms_double=%f, t0_ms_temp=%.10f\r\n", MrdrRadio.t0_ms_double, t0_ms_temp);
    // 计算 Ai2e
    //__YHInlToFixDcm(MrdrRadio.t0_ms_double, A_i2e);
    __YHInlToFixDcm(t0_ms_temp, A_i2e); // 验证OK

    //计算 Ai2e -> Ae2i
    MatrixTranspose(A_i2e, MrdrRadio.Ae2i); // 验证OK
#ifdef DEBUG_PRI
    //For To Show Log
    for(i = 0; i < 3; i++)
    {
        for(j = 0; j < 3; j++)
            sci_printf("Ae2i[%d][%d]: %.10f ", i, j, MrdrRadio.Ae2i[i][j]);

        sci_printf("\r\n");
    }
#endif
    //地固系下的信关站的位置矢量
    for(i = 0; i < 3; i++)
    {
        MrdrRadio.R0_sta[i]  = E_R0_sta[MrdrRadio.station_pos][i]; //暂时使用默认 编号1
        sci_printf(" R0_sta[%d]:%.10f  ", i,  MrdrRadio.R0_sta[i]);
    }
    sci_printf("\r\n");


    //MrdrSystMs = MrdrRadio.t0_ms_double + 200*10; //加200ms
    //MrdrSystMs = MrdrRadio.t0_ms_double; //系统时间暂时使用广播时间进行测试
    MrdrSystMs = (double)g_fpga_tm_data.bits.QVTimeS*10000 + (double)g_fpga_tm_data.bits.QVTimeU/5000;

    //测试期间，暂时关闭，算法仿真给过来的 pos_j2000 数据就是计算出来的 MrdrCal.rsat_i 值
    MrEpochTimeAlign(MrdrSystMs, MrdrRadio.t0_ms_double, MrdrParam.pre_point_time, MrdrRadio.R0_sat, MrdrRadio.V0_sat, MrdrCal.rsat_i);  // /* 星历时间补偿 */ /*本星*/

#ifdef DEBUG_PRI
    for(i = 0; i < 3; i++)
    {
        sci_printf("\r\n rsat_i[%d]=%.10f \r\n", i, MrdrCal.rsat_i[i]);
    }
#endif

    MrRsta_i(MrdrRadio.Ae2i, MrdrRadio.R0_sta,  MrdrCal.rsta_i); // /*计算当前时刻惯性系下的地面站的位置矢量*/ //-------------matlab 导出数据看一下

#ifdef DEBUG_PRI
    for(i = 0; i < 3; i++)
    {
        sci_printf("\r\n rsta_i[%d]=%.10f \r\n", i, MrdrCal.rsta_i[i]);
    }
#endif

    MrPointVecCal(MrdrSystMs, &MrdrRadio, &MrdrParam, &MrdrCal);                           /* 指向矢量计算 */

    MrPointAngCal(&MrdrParam, MrdrCal.rwb_aa2bb, &MrdrCal.fai_aim, &MrdrCal.theta_aim);   /* 指向角度计算 */

    sci_printf("MrdrCal.fai_aim =[ %.10f ]  MrdrCal.theta_aim = [ %.10f ]\r\n", MrdrCal.fai_aim, MrdrCal.theta_aim);

    MrdrEngOut.engaa_angle = MrdrCal.fai_aim + MrdrParam.fai_zero; //X轴 ， fai 方位、偏航
    MrdrEngOut.engbb_angle = MrdrCal.theta_aim + MrdrParam.theta_zero; //Y轴 ， theta 俯仰

    MrdrCal.eng_mode[0]   = ENG_MODE_SPEED;
    MrdrCal.eng_mode[1]   = ENG_MODE_SPEED;

    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];

    MrCtrlCmdCal(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);     /* 控制指令计算 */
    MrCtrlCmdPol(&MrdrEngIn, &MrdrParam, &MrdrCal);              /* 极性处理 */
}
#endif
/* 自主跟踪模式 */
void MrModeAutoTrack(void)
{
//    MrdrEngOut.eng_f_aa = 0;
//    MrdrEngOut.eng_f_bb = 0;
    uint32_tt i = 0, j = 0;
    double A_i2e[3][3];
    double t0_ms_temp = 0.0;

//    double fai_cmd = 0.0;
//    double theta_cmd = 0.0;
    float signal_power = 0;

#if 0
    MrEpochTimeAlign(MrdrSystMs, MrdrRadio.t0_ms, MrdrParam.pre_point_time, MrdrRadio.r0_aa, MrdrRadio.v0_aa, MrdrCal.ri_aa);   /* 星历时间补偿 */
    MrEpochTimeAlign(MrdrSystMs, MrdrRadio.t0_ms, MrdrParam.pre_point_time, MrdrRadio.r0_bb, MrdrRadio.v0_bb, MrdrCal.ri_bb);
    MrPointVecCal(MrdrSystMs, &MrdrRadio, &MrdrParam, &MrdrCal);                           /* 指向矢量计算 */
    MrPointAngCal(&MrdrParam, MrdrCal.rwb_aa2bb, &MrdrCal.fai_aim, &MrdrCal.theta_aim);            /* 指向角度计算 */
    
    if (MrdrParam.rect_allow == M_TRUE) {
        MrRecSearch(MrdrSignalPower, &MrdrCollect, &MrdrParam, &MrdrRect);              /* 矩形搜索 */
        if (MrdrRect.ok_flag == 1) {            /* 搜索成功 */   
            if (MrdrParam.rect_adj == M_TRUE) {
                MrdrRect.fai_mdy   = MrdrRect.fai_opt - MrdrCal.fai_aim;
                MrdrRect.theta_mdy = MrdrRect.theta_opt - MrdrCal.theta_aim;
            } else {
                MrdrRect.fai_mdy   = 0.0;
                MrdrRect.theta_mdy = 0.0;
            }
        } else if (MrdrRect.ok_flag == 0) {         /* 搜索ing */
            MrdrCal.fai_aim   = MrdrRect.fai_cmd;
            MrdrCal.theta_aim = MrdrRect.theta_cmd;
            MrdrRect.fai_mdy   = 0.0;
            MrdrRect.theta_mdy = 0.0;
        } else if (MrdrRect.ok_flag == 2) {          /* 搜索失败 */
            MrdrRect.fai_mdy   = MrdrRect.fai_opt - MrdrCal.fai_aim;
            MrdrRect.theta_mdy = MrdrRect.theta_opt - MrdrCal.theta_aim;
        } else {
            ;
        }
    } else {
        MrdrRect.cyc_cnt = 0;        /* 矩形搜索的拍数初始化 */
    }
    MrdrRect.fai_cmd   = MrdrRect.fai_cmd + MrdrRect.fai_mdy;
    MrdrRect.theta_cmd = MrdrRect.theta_cmd + MrdrRect.theta_mdy;

    MrdrCal.eng_mode[0]   = ENG_MODE_SPEED;
    MrdrCal.eng_mode[1]   =  ENG_MODE_SPEED;
    
    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];

    MrCtrlCmdCal(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);     /* 控制指令计算 */
    MrCtrlCmdPol(&MrdrEngIn, &MrdrParam, &MrdrCal);              /* 极性处理 */
#else
    #if 1
    // 轨道六根数计算 -> R0_sat, V0_sat
    orb2rv(MrdrRadio.current_orbit, MrdrRadio.R0_sat, MrdrRadio.V0_sat);  //验证OK
    // 四元数 -> Ai2b
    QuatConvMatrix(MrdrRadio.Quaternion, MrdrRadio.Ai2b); //验证OK

    t0_ms_temp = MrdrRadio.t0_ms_double/10000 + 1230768000.0;  //1970年1月1日 <-> 2009年1月1日 差值

    // 计算 Ai2e
    //__YHInlToFixDcm(MrdrRadio.t0_ms_double, A_i2e);
    __YHInlToFixDcm(t0_ms_temp, A_i2e); // 验证OK

    //计算 Ai2e -> Ae2i
    MatrixTranspose(A_i2e, MrdrRadio.Ae2i); // 验证OK

    //地固系下的信关站的位置矢量
    for(i = 0; i < 3; i++)
    {
        MrdrRadio.R0_sta[i]  = E_R0_sta[MrdrRadio.station_pos][i]; //暂时使用默认 编号1
        sci_printf(" R0_sta[%d]:%.10f  ", i,  MrdrRadio.R0_sta[i]);
    }
    sci_printf("\r\n");

    //MrdrSystMs = MrdrRadio.t0_ms_double + 200*10; //加200ms
    //MrdrSystMs = MrdrRadio.t0_ms_double; //系统时间暂时使用广播时间进行测试
    MrdrSystMs = (double)g_fpga_tm_data.bits.QVTimeS*10000 + (double)g_fpga_tm_data.bits.QVTimeU/5000;

    //测试期间，暂时关闭，算法仿真给过来的 pos_j2000 数据就是计算出来的 MrdrCal.rsat_i 值
    MrEpochTimeAlign(MrdrSystMs, MrdrRadio.t0_ms_double, MrdrParam.pre_point_time, MrdrRadio.R0_sat, MrdrRadio.V0_sat, MrdrCal.rsat_i);  // /* 星历时间补偿 */ /*本星*/

    MrRsta_i(MrdrRadio.Ae2i, MrdrRadio.R0_sta,  MrdrCal.rsta_i); // /*计算当前时刻惯性系下的地面站的位置矢量*/ //-------------matlab 导出数据看一下

    MrPointVecCal(MrdrSystMs, &MrdrRadio, &MrdrParam, &MrdrCal);                           /* 指向矢量计算 */

    MrPointAngCal(&MrdrParam, MrdrCal.rwb_aa2bb, &MrdrCal.fai_aim, &MrdrCal.theta_aim);   /* 指向角度计算 */

    sci_printf("MrdrCal.fai_aim =[ %.10f ]  MrdrCal.theta_aim = [ %.10f ]\r\n", MrdrCal.fai_aim, MrdrCal.theta_aim);
    #endif
    //FPGA 串口 获取 信号强度
    //fpga_ctrl_cmd(0x0EAA, 0x5555, 0xAAAA); //旋变采集指令
    process_fpga_uart_data(); //待验证
    sci_printf("MrdrParam.signal_power=%f\r\n", MrdrParam.signal_power);

    //极值搜索
    MrRecSearch(MrdrParam.signal_power, MrdrCal.fai_aim, MrdrCal.theta_aim,  &MrdrCollect, &MrdrRect, &MrdrParam); //fai_cmd_deg, theta_cmd_deg, double * fai_cmd, double *theta_cmd, int * search_flag
#if 1
#if 0
    MrdrEngOut.engaa_angle = MrdrCal.fai_aim + MrdrParam.fai_zero; //X轴 ， fai 方位、偏航  电机实际转动到的角度位置
    MrdrEngOut.engbb_angle = MrdrCal.theta_aim + MrdrParam.theta_zero; //Y轴 ， theta 俯仰
#else
    MrdrEngOut.engaa_angle = MrdrRect.fai_cmd + MrdrParam.fai_zero; //X轴 ， fai 方位、偏航  电机实际转动到的角度位置
    MrdrEngOut.engbb_angle = MrdrRect.theta_cmd + MrdrParam.theta_zero; //Y轴 ， theta 俯仰
#endif

    MrdrCal.eng_mode[0]   = ENG_MODE_SPEED;
    MrdrCal.eng_mode[1]   = ENG_MODE_SPEED;

    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];

    MrCtrlCmdCal(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);     /* 控制指令计算 */
    MrCtrlCmdPol(&MrdrEngIn, &MrdrParam, &MrdrCal);
#endif
#endif
}

/* 天线展开模式 */
void MrModeAntExpand(void)
{
    static double fai_lock = -90;

//    fpga_ctrl_cmd(0x0EA2, 0x0000, 0xAAAA); //电机X轴待机模式
//    fpga_ctrl_cmd(0x0EB2, 0x0000, 0xAAAA); //电机Y轴待机模式


    switch (MrdrMode.stage) {
#if 0
    //如果不执行 待机指令需要自己添加，待机的逻辑
    case 0:
        MrdrEngFlag.eng_f_aa = 0; //标志位初始
        MrdrEngFlag.eng_f_bb = 0; //标志位初始

        MrdrCal.eng_mode[0] = ENG_MODE_STANDBY;
        MrdrCal.eng_mode[1] = ENG_MODE_STANDBY;

        MrdrMode.stage = 1; //进行下一步

        break;
#endif
    case 0:
        MrdrCal.fai_aim = -85.0; // 基于零位 和 锁紧角度 正转 5度
        MrdrEngOut.engaa_angle = MrdrCal.fai_aim + MrdrParam.fai_zero; //X轴 ， fai 方位、偏航
//        MrdrEngOut.engbb_angle = MrdrCal.theta_aim + MrdrParam.theta_zero; //Y轴 ， fai 方位、偏航

        sci_printf("MrdrEngOut.engaa_angle = %f\r\n", MrdrEngOut.engaa_angle);

        MrdrEngFlag.eng_f_aa = 0; //标志位初始
        MrdrCal.eng_mode[0] = ENG_MODE_SPEED; //单个控制，单个赋值，下个模式重新  MrdrEngFlag.eng_f_aa = 0; MrdrEngFlag.eng_f_bb = 0; 再次进入 电机控制
//        MrdrCal.eng_mode[1] = ENG_MODE_KEEP;
#if 1
        if(0x1 == g_fpga_tm_data.bits.QV_X.Bits.Mode) //X轴运动状态 //等待电机转动到位 //0x1 保持 //最好先发送一条待机指令，在发送展开指令，防止电机一上来就是保持模式
        {
           if(MrdrCollect.fai_m - fai_lock) //基于锁紧角度计算出电机转动方向是否正确，  +5 则是正向是正确的 【点击实际值扣除零位角度的值 - 锁紧角度】 // // < 5.1 && > 4.9 【误差 0.1】
           {
               sci_printf("[Zhan Kai] ... Is Zheng Zhuan ...\r\n");

               MrdrCal.eng_mode[0] = ENG_MODE_KEEP; //转到位进入保持

               MrdrMode.stage = 1;
               EngOpenFlag.time_start = 1; //开始计时
           }
           else // > -5.1 && < -4.9 【误差 0.1】
           {
               sci_printf("[Zhan Kai] ... Is Fan Zhuan ... return\r\n");
               MrdrCal.eng_mode[0] = ENG_MODE_KEEP; //转到位进入保持
               MrdrMode.stage = 4; //退出
               MrdrCal.eng_mode[0] = ENG_MODE_STANDBY;
               MrdrCal.eng_mode[1] = ENG_MODE_STANDBY;
               return;
           }
        }
        else
        {
            sci_printf("Else else else ... X_Mode[0x%x]\r\n",  g_fpga_tm_data.bits.QV_X.Bits.Mode);
        }
#else
        if (fabs(MrdrCal.fai_aim - MrdrCollect.fai_m) < 0.009) { //精度的话可以在设置的小一点，但是程序执行周期时间要快，或者转动的慢一点，否则会在一个执行周期内，角度值直接超过了
            if (TICK2SEC(MrdrMode.stage_first_ticks) < 1) {
                MrdrMode.stage_first_ticks++;
            } else {
                MrdrMode.stage = 1;
                MrdrCal.eng_mode[0] = ENG_MODE_KEEP; //转到位进入保持

            }
        } else {
            MrdrMode.stage_first_ticks = 0;
        }
#endif
        break;

    case 1:
            if(5 == EngOpenFlag.time_cnt) //5s
            {
                MrdrMode.stage = 2;
                EngOpenFlag.time_start = 0; //清除开始计时标志
                EngOpenFlag.time_cnt = 0;
            }
            else
            {
                sci_printf("[Zhan Kai] ... Stage 1  waitting time ...\r\n");
            }
        break;

    case 2:
        MrdrCal.fai_aim = 0.0;
        MrdrEngOut.engaa_angle = MrdrCal.fai_aim + MrdrParam.fai_zero; //X轴 ， fai 方位、偏航

        sci_printf("MrdrEngOut.engaa_angle = %f\r\n", MrdrEngOut.engaa_angle);

        MrdrEngFlag.eng_f_aa = 0; //标志位初始
        MrdrCal.eng_mode[0] = ENG_MODE_SPEED; //单个控制，单个赋值，下个模式重新  MrdrEngFlag.eng_f_aa = 0; MrdrEngFlag.eng_f_bb = 0; 再次进入 电机控制

        if (fabs(MrdrCal.fai_aim - MrdrCollect.fai_m) < 0.009) { //精度的话可以在设置的小一点，但是程序执行周期时间要快，或者转动的慢一点，否则会在一个执行周期内，角度值直接超过了
            if (TICK2SEC(MrdrMode.stage_first_ticks) < 1) {
                MrdrMode.stage_first_ticks++;
            } else {
                MrdrMode.stage = 3;
                MrdrCal.eng_mode[0] = ENG_MODE_KEEP; //转到位进入保持

            }
        } else {
            MrdrMode.stage_first_ticks = 0;
        }

        break;

    case 3:
        MrdrCal.theta_aim = 0.0;
        MrdrEngOut.engbb_angle = MrdrCal.theta_aim + MrdrParam.theta_zero;  //Y轴 ， theta 俯仰

        sci_printf("MrdrEngOut.engbb_angle = %f\r\n", MrdrEngOut.engbb_angle);

//        MrdrCal.eng_mode[0] = ENG_MODE_KEEP;
        MrdrEngFlag.eng_f_bb = 0; //标志位初始
        MrdrCal.eng_mode[1] = ENG_MODE_SPEED;
        if (fabs(MrdrCal.theta_aim - MrdrCollect.theta_m) < 0.009) {
            if (TICK2SEC(MrdrMode.stage_second_ticks) < 1) {
                MrdrMode.stage_second_ticks++;
            } else {
                MrdrMode.stage = 4;
                MrdrCal.eng_mode[1] = ENG_MODE_KEEP;

            }
        } else {
            MrdrMode.stage_second_ticks = 0;
        }
        break;

    default:
        MrdrCal.eng_mode[0] = ENG_MODE_KEEP;
        MrdrCal.eng_mode[1] = ENG_MODE_KEEP;
//        MrdrEngOut.eng_f_aa = 1;
//        MrdrEngOut.eng_f_bb = 1;
        break;
    }

    if((MrdrCal.eng_mode[0] == ENG_MODE_KEEP) && (MrdrCal.eng_mode[1] == ENG_MODE_KEEP))
            return;

    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];

    //有待验证测试，是否使用原来的代码，进行操作 ?????
#if 0
    MrCtrlCmdCal_backup(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */
#else
    MrCtrlCmdCal(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */
#endif
    MrCtrlCmdPol(&MrdrEngIn, &MrdrParam, &MrdrCal);              /* 极性处理 */  
}

/* 天线收拢模式 */
void MrModeAntPack(void)
{
//    fpga_ctrl_cmd(0x0EA2, 0x0000, 0xAAAA); //电机X轴待机模式
//    fpga_ctrl_cmd(0x0EB2, 0x0000, 0xAAAA); //电机Y轴待机模式

    switch (MrdrMode.stage) {

    case 0:
        MrdrCal.theta_aim = 0.0;
        MrdrEngOut.engbb_angle = MrdrCal.theta_aim + MrdrParam.theta_zero; //Y轴 ， theta 俯仰

//        MrdrCal.eng_mode[0] = ENG_MODE_KEEP;
        MrdrEngFlag.eng_f_bb = 0; //标志位初始
        MrdrCal.eng_mode[1] = ENG_MODE_SPEED;
        if (fabs(MrdrCal.theta_aim - MrdrCollect.theta_m) < 0.009) {
            if (TICK2SEC(MrdrMode.stage_second_ticks) < 1) {
                MrdrMode.stage_second_ticks++;
            } else {
                MrdrMode.stage = 1;
                MrdrCal.eng_mode[1] = ENG_MODE_KEEP;

            }
        } else {
            MrdrMode.stage_second_ticks = 0;
        }
        break;

    case 1:
        MrdrCal.fai_aim = -87.0;
        MrdrEngOut.engaa_angle = MrdrCal.fai_aim + MrdrParam.fai_zero; //X轴 ， fai 方位、偏航

        MrdrEngFlag.eng_f_aa = 0; //标志位初始
        MrdrCal.eng_mode[0] = ENG_MODE_SPEED;
//        MrdrCal.eng_mode[1] = ENG_MODE_KEEP;
        if (fabs(MrdrCal.fai_aim - MrdrCollect.fai_m) < 0.009) {
            if (TICK2SEC(MrdrMode.stage_first_ticks) < 1) {
                MrdrMode.stage_first_ticks++;
            } else {
                MrdrMode.stage = 2;
                MrdrCal.eng_mode[0] = ENG_MODE_KEEP;
            }
        } else {
            MrdrMode.stage_first_ticks = 0;
        }
        break;


    default:
        MrdrCal.eng_mode[0] = ENG_MODE_KEEP;
        MrdrCal.eng_mode[1] = ENG_MODE_KEEP;
//        MrdrEngOut.eng_f_aa = 1;
//        MrdrEngOut.eng_f_bb = 1;
        break;
    }

    if((MrdrCal.eng_mode[0] == ENG_MODE_KEEP) && (MrdrCal.eng_mode[1] == ENG_MODE_KEEP) )
            return;

    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];

    //有待验证测试，是否使用原来的代码，进行操作 ?????
#if 0
    MrCtrlCmdCal_backup(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */
#else
    MrCtrlCmdCal(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */
#endif
    MrCtrlCmdPol(&MrdrEngIn, &MrdrParam, &MrdrCal);              /* 极性处理 */  
}

/* 保持模式 */
void MrModeKeep(void)
{
    uint32_tt i = 0;

//    MrdrEngFlag.eng_f_aa = 0;
//    MrdrEngFlag.eng_f_bb = 0;

    for (i = 0; i < 2; i++) {
        MrdrCal.eng_mode[i] = ENG_MODE_KEEP;
    }

    //MrdrRect.ck_cnt = 1;
}

/* 回零模式 */
void MrModeZero(void)
{
//    MrdrEngFlag.eng_f_aa = 0;
//    MrdrEngFlag.eng_f_bb = 0;

    MrdrCal.fai_aim   = 0.0;
    MrdrCal.theta_aim = 0.0;
    MrdrEngOut.engaa_angle = MrdrCal.fai_aim + MrdrParam.fai_zero; //X轴 ， fai 方位、偏航
    MrdrEngOut.engbb_angle = MrdrCal.theta_aim + MrdrParam.theta_zero; //Y轴 ， theta 俯仰

    sci_printf("MrdrEngOut.engaa_angle = %f\r\n", MrdrEngOut.engaa_angle);
    sci_printf("MrdrEngOut.engbb_angle = %f\r\n", MrdrEngOut.engbb_angle);

    MrdrCal.eng_mode[0]   = ENG_MODE_SPEED;
    MrdrCal.eng_mode[1]   = ENG_MODE_SPEED;

    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];

    if (fabs(MrdrCal.fai_aim - MrdrCollect.fai_m) < 0.009)
    {
        sci_printf("[ZERO] XXXXXXXX  ENG_MODE_KEEP\r\n");
        MrdrCal.eng_mode[0]   = ENG_MODE_KEEP;
    }
    if (fabs(MrdrCal.theta_aim - MrdrCollect.theta_m) < 0.009)
    {
        sci_printf("[ZERO] YYYYYYY  ENG_MODE_KEEP\r\n");
        MrdrCal.eng_mode[1]   = ENG_MODE_KEEP;
    }

    if((MrdrCal.eng_mode[0] == ENG_MODE_KEEP) && MrdrCal.eng_mode[1] == ENG_MODE_KEEP)
        return;

    MrdrEngIn.ang_aim[0]  = MrdrCal.fai_aim;
    MrdrEngIn.ang_aim[1]  = MrdrCal.theta_aim;
    MrdrEngIn.eng_mode[0] = MrdrCal.eng_mode[0];
    MrdrEngIn.eng_mode[1] = MrdrCal.eng_mode[1];

    //有待验证测试，是否使用原来的代码，进行操作 ?????
#if 0
    MrCtrlCmdCal_backup(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */
#else
    MrCtrlCmdCal(&MrdrEngIn, &MrdrCollect, &MrdrParam, MrdrCal.eng_spdcmd);      /* 通过广播的方位角，计算控制指令 */
#endif
    MrCtrlCmdPol(&MrdrEngIn, &MrdrParam, &MrdrCal);              /* 极性处理 */
}
