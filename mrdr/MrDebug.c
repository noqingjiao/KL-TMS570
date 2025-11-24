/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrDebug.c
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：调试
 * 修改
 */

#include "MrConf.h"
#include "xy_euart.h"

TypeDebugRadio DebugRadio = {
    .t0_ms = 200.0,               
    .track_mode = 100,  
    .fai_cmd = 25.5,  
    .theta_cmd = 45.7,  
    .r0_aa = {1.1, 2.2, 3.3},   
    .v0_aa = {4.4, 5.5, 6.6},  
    .r0_bb = {7.7, 8.8, 9.9},       
    .v0_bb = {1.1, 2.2, 3.3},     
    .wbi_deg = {1.1, 2.2, 3.3},   
    .Ai2b = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}},    
};

void MrSimCloseLoop(void) 
{
#if defined(SIM_OPEN)    
    MrdrCollect.fai_m_xb = MrdrCollect.fai_m_xb + MrdrCal.eng_spdcmd[0] * PER_SEC;
    MrdrCollect.theta_m_xb = MrdrCollect.theta_m_xb + MrdrCal.eng_spdcmd[1] * PER_SEC;
#endif

#if defined(LOG_OPEN)
    if (LOG == NULL) {
        LOG = fopen("log.txt", "w+");
    }
#endif
}

void DebugRadioTransfer(uint8_tt radio[])
{
    uint32_tt i = 0, j = 0;
    /* 平台广播戳 */
    DblCopyByte8(&DebugRadio.t0_ms, radio+0);
    
    /* 跟踪模式 */
    radio[8] = DebugRadio.track_mode;
    
    /* 偏航角指令、俯仰角指令 */
    SingleCopyByte4(&DebugRadio.fai_cmd, radio+9);
    SingleCopyByte4(&DebugRadio.theta_cmd, radio+13);


    /* 本星位置、速度矢量，邻星位置、速度矢量 */
    for (i = 0; i < 3; i++) {
        DblCopyByte8(&DebugRadio.r0_aa[i], radio+17+8*i);
    }

    for (i = 0; i < 3; i++) {
        DblCopyByte8(&DebugRadio.v0_aa[i], radio+41+8*i);
    }    

    for (i = 0; i < 3; i++) {
        DblCopyByte8(&DebugRadio.r0_bb[i], radio+65+8*i);
    }

    for (i = 0; i < 3; i++) {
        DblCopyByte8(&DebugRadio.v0_bb[i], radio+89+8*i);
    }  

    for (i = 0; i < 3; i++) {
        DblCopyByte8(&DebugRadio.wbi_deg[i], radio+113+8*i);
    }

    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            DblCopyByte8(&DebugRadio.Ai2b[i][j], radio+137+24*i+8*j);
        }
    }   
}

//int fputc(int ch, FILE *f)
//{
//   uint8_tt ch_u8 = (uint8_tt)ch;

//    sciDisplayText(UART, &ch_u8, 1);

//    return ch_u8;
//}





