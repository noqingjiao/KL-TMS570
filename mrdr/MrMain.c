/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrMain.c
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：主模块
 * 修改
 */
#include <string.h>
#include <math.h>
//#include <unistd.h>
#include "MrConf.h"
#include <xy_euart.h>

extern void  MrMain(void);

#if 0
int main(void)
{
    static uint32_tt val = 0;
    MrdrCal.fai_aim    = 20.0;
    MrdrCal.theta_aim  = -20.0;   
    MrdrCollect.fai_m_xb = 10.0;
    MrdrCollect.theta_m_xb = -10.0;

    MrdrRadio.track_mode = MRDR_MODE_EXPAND;
    
    while(1) {
        MrMain();
        usleep(PER_SEC*1.0e6);

        if (++val > 400) {
            MrdrRadio.track_mode = MRDR_MODE_PACK;
        }
    }

}
#endif

/* 时间更新 */
void MrSystUpdate(uint32_tt sec, uint16_tt ms)
{
    MrdrSystMs = (double)sec * 1000.0 + (double)ms;
}

/*  信号强度更新 */
void MrSignalPowerUpdate(float signal)
{
    MrdrSignalPower = signal;
}

/* 采集更新 */
void MrCollectUpdate(float fai, float theta)
{

    MrdrCollect.fai_m_xb = fai;
    MrdrCollect.theta_m_xb = theta;  

//    sci_printf("MrdrCollect.fai_m_xb [ fai ]=%f  MrdrCollect.theta_m_xb=%f \r\n", MrdrCollect.fai_m_xb, MrdrCollect.theta_m_xb); //OK

}

/* 跟踪时的指令角度 */
void MrProTrackCmdAng(float fai_cmd, float theta_cmd)
{
    MrdrRadio.fai_cmd = fai_cmd;
    MrdrRadio.theta_cmd = theta_cmd;

//    sci_printf("radio_rev is %f  %f  %f  %f\n", fai_cmd,  theta_cmd, MrdrRadio.fai_cmd, MrdrRadio.theta_cmd);

}

void MrEngOutFetch(TypeMrdrEngOut *out)
{
    memcpy(out, &MrdrEngOut, sizeof(MrdrEngOut));
}

/* 入口函数 */
void MrMain(void)
{   
    // MrSystUpdate();             /* 系统时间更新 */
    // MrSignalPowerUpdate();      /* 信号强度更新 */
    // MrRadioParse(uint8_tt *radio)            /* 平台广播流解析,星务调用 */
    // MrCollectParse(uint8_tt *collect)        /* 采集数据解析 */

//    sci_printf("[ MAIN : ]MrdrCollect.fai_m_xb [ fai ]=%f  MrdrCollect.theta_m_xb=%f \r\n", MrdrCollect.fai_m_xb, MrdrCollect.theta_m_xb); //OK

    MrSimCloseLoop();                        /* 软仿的闭环系统 */

    MrTcParse();                             /* 遥控解析 */
    
    MrPolZeroCal(&MrdrParam, &MrdrCollect);         /* 极性零位处理 */

    MrPerRunInit();            /* 每拍运行前的初始化 */
    
    /* 根据平台广播的不同模式，不同的处理 */
    switch (MrdrRadio.track_mode) {
    case MRDR_MODE_NONE:            /* 无控模式 */
        MrModeNone();
        break;

    case MRDR_MODE_PROTRACK:        /* 程控跟踪 */
        MrModeProTrack();
        break;

    case MRDR_MODE_AUTOTRACK:       /* 自主跟踪 */
        MrdrRect.search_cnt_cmd++;
        MrModeAutoTrack();
        break;

    case MRDR_MODE_EXPAND:       /* 天线展开 */
        MrModeAntExpand();
        break;

    case MRDR_MODE_PACK:         /* 天线收拢 */
        MrModeAntPack();
        break;

    case MRDR_MODE_KEEP:            /* 保持模式 */
        MrModeKeep();
        break;
    
    case MRDR_MODE_ZERO:            /* 回零模式 */
//        sci_printf("MRDR_MODE_ZERO ----- MRDR_MODE_ZERO\r\n");
        MrModeZero();
        break;
    
    default:
        break;
    }

    MrEngCtrlFrame();                /* 电机控制组帧，若电机模式是三个，就不在发送。在发送时候处理 */ /*MrdrEngOut 赋值*/

    MrRealtimeTmCreate();            /* 生成实时遥测 */

    MrRequestTmCreate();             /* 生成查询遥测 */

    MrModeCached();                  /* 保存上拍模式 */
#if 1
    SmuMainAfter_eng_close_open_loop(0,0);
    SmuMainAfter_eng_close_open_loop(1,0);
#endif
   // MrdrCal.fai_aim = 25.6;

#if 0
    sci_printf("[V1.0 2024-04-22]\r\n");
    sci_printf("radio_cmd is %f  %f\n", MrdrRadio.fai_cmd, MrdrRadio.theta_cmd);
    sci_printf("mode is %d\n", MrdrRadio.track_mode);
    sci_printf("cmd is %f, real is %f, spd is %f\n",MrdrCal.fai_aim, MrdrCollect.fai_m, MrdrCal.eng_spdcmd[0]);
    sci_printf("cmd is %f, real is %f, spd is %f\n", MrdrCal.theta_aim, MrdrCollect.theta_m, MrdrCal.eng_spdcmd[1]);
    sci_printf("mode is %d, dir is %d, step is %f, freq is %f\n", MrdrEngOut.engaa_mode, MrdrEngOut.engaa_dir, MrdrEngOut.engaa_step, MrdrEngOut.engaa_freq);
    sci_printf("mode is %d, dir is %d, step is %f, freq is %f\n", MrdrEngOut.engbb_mode, MrdrEngOut.engbb_dir, MrdrEngOut.engbb_step, MrdrEngOut.engbb_freq);
    sci_printf("stage is %d\n", MrFetchModeStage());
    sci_printf("cmd_num is %d\n",MrdrRequestTm.cmd_num);
    sci_printf("cmd_err_num is %d\n",MrdrRequestTm.cmd_err_num);
    sci_printf("cmd_tag is %d\n",MrdrRequestTm.cmd_tag);
#endif
}

