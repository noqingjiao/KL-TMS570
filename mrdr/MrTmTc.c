/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrTmTc.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：遥控遥测
 * 修改: liubofei
 */

#include <string.h>
#include "MrConf.h"
#include "xy_euart.h"
#include "1553B_test.h"
#include "sci_printf.h"
#include "mcu_update.h"
#include "mram_important_data.h"

static TypeMrdrTm MrdrTm;             /* 遥测 */

static TypeMrdrQueue MrdrTcQueue;     /* 遥控循环队列 */

TypeMrdrRealtimeTm MrdrRealtimeTm = {.seq = 0xc000};   /* 实时遥测 */

TypeMrdrRequestTm MrdrRequestTm = {.seq = 0xc000};     /* 请求遥测 */

static TypeMrdrCmdMsg   MrdrCmdMsg;

// 将两个16位值组合成32位浮点数（大端序）
float be16_to_float_tc(uint16_t high, uint16_t low)
{
    uint32_t combined = ((uint32_t)high << 16) | low;

    union {
        uint32_t i;
        float f;
    } converter;

    converter.i = combined;
    return converter.f;
}

/* 入队列 */
void MrEnqueue(uint8_tt *data)
{
    if (MrdrTcQueue.size == QUEUE_MAX_SIZE) {
        return;
    }
    memcpy(MrdrTcQueue.data[MrdrTcQueue.rear], data, 256);
    
    /* 队尾指针溢出则复位 */
    if (++MrdrTcQueue.rear == QUEUE_MAX_SIZE) {
        MrdrTcQueue.rear = 0;
    }
    MrdrTcQueue.size++;
}

/* 出队列 */
void MrDequeue(uint8_tt *data) 
{
    if (MrdrTcQueue.size == 0) {
        return;
    }
    memcpy(data, MrdrTcQueue.data[MrdrTcQueue.front], 256);

    /* 队首指针溢出则复位 */
    if (++MrdrTcQueue.front == QUEUE_MAX_SIZE) {
        MrdrTcQueue.front = 0;
    }
    MrdrTcQueue.size--;
}

/* 平台广播流解析 */
void MrRadioParse(uint8_tt *radio)
{
    uint32_tt i = 0, j = 0;

    /* 平台广播戳 */
    MrdrRadio.t0_ms = Byte8CopyDbl(radio+0);
    
    /* 跟踪模式 */
    MrdrRadio.track_mode = *(radio+8); 
    
    /* 偏航角指令、俯仰角指令 */
    if (SingleIsNor(radio+9) == M_TRUE) {
        MrdrRadio.fai_cmd = (double)Byte4CopySingle(radio+9);   
    }
    if (SingleIsNor(radio+13) == M_TRUE) {
        MrdrRadio.theta_cmd = (double)Byte4CopySingle(radio+13);
    }

    /* 本星位置、速度矢量，邻星位置、速度矢量 */
    if (DblArrIsNor(radio+17, 3) == M_TRUE) {
        for (i = 0; i < 3; i++) {
            MrdrRadio.r0_aa[i] = Byte8CopyDbl(radio+17+8*i);
        }
    }
    if (DblArrIsNor(radio+41, 3) == M_TRUE) {
        for (i = 0; i < 3; i++) {
            MrdrRadio.v0_aa[i] = Byte8CopyDbl(radio+41+8*i);
        }
    }
    if (DblArrIsNor(radio+65, 3) == M_TRUE) {
        for (i = 0; i < 3; i++) {
            MrdrRadio.r0_bb[i] = Byte8CopyDbl(radio+65+8*i);
        }
    }
    if (DblArrIsNor(radio+89, 3) == M_TRUE) {
        for (i = 0; i < 3; i++) {
            MrdrRadio.v0_bb[i] = Byte8CopyDbl(radio+89+8*i);
        }
    }

    /* 本体系相对惯性系的角速度 */
    if (DblArrIsNor(radio+113, 3) == M_TRUE) {
        for (i = 0; i < 3; i++) {
            MrdrRadio.wbi_deg[i] = Byte8CopyDbl(radio+113+8*i);
        }
    }

    /* 惯性系到本体系的姿态转换矩阵 */
    if ((DblArrIsNor(radio+137, 9) == M_TRUE) &&
        (DblArrIsZero(radio+137, 9)) == M_FALSE) {
        for (i = 0; i < 3; i++) {
            for (j = 0; j < 3; j++) {
                MrdrRadio.Ai2b[i][j] = Byte8CopyDbl(radio+137+24*i+8*j);
            }
        }
    }
}

/* 采集数据解析 */
void MrCollectParse(uint8_tt *collect)
{
    MrdrCollect.work_flag = collect[0];

    if (SingleArrIsNor(collect+1, 2) == M_TRUE) {
        MrdrCollect.fai_m_xb   = (double)Byte4CopySingle(collect+1);
        MrdrCollect.theta_m_xb = (double)Byte4CopySingle(collect+4);
    }
}

/* 遥测组帧 */
void MrTmFrame(void)
{
    uint16_tt apid = TM_CCSDS_APID;
    static uint16_tt seq  = 0xc000;
    uint16_tt len = 346;
    uint16_tt tmp = 0;

    Uint16EqualByte2(apid, MrdrTm.apid);
    Uint16EqualByte2(seq++, MrdrTm.seq);
    Uint16EqualByte2(len, MrdrTm.len);
    MrTmUserUpdate(MrdrTm.userdata);

    tmp = sizeof(MrdrTm);
}

/* 实时遥测 */
void MrRealtimeTmCreate(void)
{
    uint8_tt mode= 0;

    MrdrRealtimeTm.apid = REALTIME_TM_APID;
    if(++MrdrRealtimeTm.seq == 0x0) {
        MrdrRealtimeTm.seq = 0xc000;
    }
    MrdrRealtimeTm.len = 14;

    MrdrRealtimeTm.cmd_type = 0x00a5;

    switch (MrdrRadio.track_mode)
    {
    case MRDR_MODE_NONE:            /* 无控模式 */
        mode = 0b111;
        break;
    case MRDR_MODE_PROTRACK:        /* 程控跟踪 */
        mode = 0b100;
        break;
    case MRDR_MODE_AUTOTRACK:       /* 自主跟踪 */
        mode = 0b110;
        break;
    case MRDR_MODE_EXPAND:          /* 天线展开 */
        mode = 0;
        break;
    case MRDR_MODE_PACK:            /* 天线收拢 */
        mode = 0b001;
        break;
    case MRDR_MODE_KEEP:            /* 保持模式 */
        mode = 0b010;
        break;
    case MRDR_MODE_ZERO:            /* 回零模式 */
        mode = 0b011;
        break;
    default:
        break;
    }

    MrdrRealtimeTm.mode     = (mode << 4);

    MrdrRealtimeTm.spd_cmd[0] = (int16_tt)(MrdrCal.eng_spdcmd[0] / 0.001);
    MrdrRealtimeTm.spd_cmd[1] = (int16_tt)(MrdrCal.eng_spdcmd[1] / 0.001);
//    MrdrRealtimeTm.fai_m_xb   = (int16_tt)(MrdrCollect.fai_m_xb / 0.01);
//    MrdrRealtimeTm.theta_m_xb = (int16_tt)(MrdrCollect.theta_m_xb / 0.01); //liubofei
      MrdrRealtimeTm.fai_m   = (int16_tt)(MrdrCollect.fai_m / 0.01);
      MrdrRealtimeTm.theta_m = (int16_tt)(MrdrCollect.theta_m / 0.01);

    MrdrRealtimeTm.systSec    = (uint32_tt)(MrdrSystMs / 1000.0);
}

/* 请求遥测 */
void MrRequestTmCreate(void)
{
    MrdrRequestTm.apid = REQUEST_TM_APID;
    if(++MrdrRequestTm.seq == 0x0) {
        MrdrRequestTm.seq = 0xc000;
    }
    MrdrRequestTm.len = 39;

    MrdrRequestTm.cmd_type = 0x909a;
    MrdrRequestTm.sign     = 0x02;
    MrdrRequestTm.fai_hlim = (int16_tt)(MrdrParam.fai_hlim / 0.01);
    MrdrRequestTm.theta_hlim = (int16_tt)(MrdrParam.theta_hlim / 0.01);
    MrdrRequestTm.fai_llim   = (int16_tt)(MrdrParam.fai_llim / 0.01);
    MrdrRequestTm.theta_llim = (int16_tt)(MrdrParam.theta_llim / 0.01);
    MrdrRequestTm.fai_zero   = (int16_tt)(MrdrParam.fai_zero / 0.01);
    MrdrRequestTm.theta_zero = (int16_tt)(MrdrParam.theta_zero / 0.01);
    MrdrRequestTm.wfai_lim   = (int16_tt)(MrdrParam.wfai_lim / 0.001);
    MrdrRequestTm.wtheta_lim = (int16_tt)(MrdrParam.wtheta_lim / 0.001);

    MrdrRequestTm.cmd_num    = MrdrCmdMsg.cmd_num;          /* 指令计数 */
    MrdrRequestTm.cmd_status = MrdrCmdMsg.cmd_status;       /* 指令状态 */
    MrdrRequestTm.cmd_tag    = MrdrCmdMsg.cmd_tag;          /* 指令标签 */
    MrdrRequestTm.cmd_err_num = MrdrCmdMsg.cmd_err_num;     /* 错误指令计数 */
}

/* 抓取实时遥测，星务软件使用 */
void MrRealtimeTmFetch(uint8_tt *arr, uint16_tt *len)
{
    *len = MrdrRealtimeTm.len + 7;
    memcpy(arr, &MrdrRealtimeTm, *len);    
}

/* 抓取查询遥测，星务软件使用 */
void MrRequestTmFetch(uint8_tt *arr,  uint16_tt *len)
{
    *len = MrdrRequestTm.len + 7;
    memcpy(arr, &MrdrRequestTm, *len); 
}

/* 抓取遥测，星务软件使用 */
void MrFetchTm(uint8_tt *data, uint16_tt *len)
{
    *len = Byte2EqualUint16(MrdrTm.len) + 7;
    memcpy(data, &MrdrTm, *len);
}

/* 遥测组帧*/
void MrTmUserUpdate(uint8_tt *tm)
{
    uint32_tt i = 0, j = 0;
    float trans1 = 0.0, trans2 = 0.0;

    DblCopyByte8(&MrdrSystMs, tm);                                  /* 当前时刻 */
    DblCopyByte8(&MrdrRadio.t0_ms_double, tm+8);                           /* 平台广播的时间戳 */
    tm[16] = MrdrRadio.track_mode;                                  /* 平台广播的跟踪模式 */
    trans1 = (float)MrdrRadio.fai_cmd;
    trans2 = (float)MrdrRadio.theta_cmd;
    SingleCopyByte4(&trans1, tm+17);                                /* 平台广播的偏航角指令 */
    SingleCopyByte4(&trans2, tm+21);                                /* 平台广播的俯仰角指令 */
    for (i = 0; i < 3; i++) {
        DblCopyByte8(&MrdrRadio.r0_aa[i], tm+25+8*i);               /* 平台广播的惯性系下的本星位置矢量 */
        DblCopyByte8(&MrdrRadio.v0_aa[i], tm+49+8*i);               /* 平台广播的惯性系下的本星速度矢量 */
        DblCopyByte8(&MrdrRadio.r0_bb[i], tm+73+8*i);               /* 平台广播的惯性系下的邻星位置矢量 */
        DblCopyByte8(&MrdrRadio.v0_bb[i], tm+97+8*i);               /* 平台广播的惯性系下的邻星速度矢量 */
        DblCopyByte8(&MrdrRadio.wbi_deg[i], tm+121+8*i);            /* 平台广播的本体系相对惯性系的角速度 */
        for(j = 0; j < 3; j++) {
            DblCopyByte8(&MrdrRadio.Ai2b[i][j], tm+145+24*i+8*j);   /* 平台广播的惯性系到本体系的姿态转换矩阵 */
        }
    }

    trans1 = (float)MrdrSignalPower;
    SingleCopyByte4(&trans1, tm+217);                           /* 微波的信号处理强度 */
    tm[221] = MrdrCollect.work_flag;                            /* 驱动器的故障标志 */
    trans1 = (float)MrdrCollect.fai_m_xb;
    trans2 = (float)MrdrCollect.theta_m_xb; 
    SingleCopyByte4(&trans1, tm+222);                           /* 驱动器反馈的偏航角 */
    SingleCopyByte4(&trans2, tm+226);                           /* 驱动器反馈的俯仰角 */

    for (i = 0; i < 3; i++) {
        DblCopyByte8(&MrdrCal.ri_aa[i], tm+230+8*i);            /* 当前时刻惯性系下的本星位置矢量 */
        DblCopyByte8(&MrdrCal.ri_bb[i], tm+254+8*i);            /* 当前时刻惯性系下的邻星位置矢量 */
        DblCopyByte8(&MrdrCal.rwb_aa2bb[i], tm+278+8*i);          /* 微波雷达坐标系下的目标矢量 */
    }
    trans1 = (float)MrdrCal.fai_aim;
    trans2 = (float)MrdrCal.theta_aim;
    SingleCopyByte4(&trans1, tm+302);                           /* 计算的偏航角指令 */
    SingleCopyByte4(&trans2, tm+306);                           /* 计算的俯仰角指令 */

    tm[310] = MrdrRect.ok_flag;                                 /* 搜索成功标志 */
    trans1 = (float)MrdrRect.fai_opt;          
    trans2 = (float)MrdrRect.theta_opt;
    SingleCopyByte4(&trans1, tm+311);                           /* 搜索完成时的最优偏航角 */
    SingleCopyByte4(&trans2, tm+315);                           /* 所搜完成时最优俯仰角 */
    
    Uint32EqualByte4((uint32_tt)MrdrParam.rect_allow, tm+319);   /* 允许修正标志 */
    
    trans1 = (float)MrdrRect.fai_mdy;
    trans2 = (float)MrdrRect.theta_mdy;
    SingleCopyByte4(&trans1, tm+323);                           /* 偏航角修正值 */
    SingleCopyByte4(&trans2, tm+327);                           /* 俯仰角修正值 */
    Uint32EqualByte4((uint32_tt)MrdrParam.rect_adj, tm+331);     /* 允许修正标志 */

    tm[335] = MrdrEngOut.engaa_dir;                                /* 电机A的方向 */
    Uint16EqualByte2(MrdrEngOut.engaa_freq, tm+336);               /* 电机A的频率 */
    Uint16EqualByte2(MrdrEngOut.engaa_step, tm+338);               /* 电机A的步数 */
    tm[340] = MrdrEngOut.engaa_mode;                               /* 电机A的工作模式 */
                    
    tm[341] = MrdrEngOut.engbb_dir;                                /* 电机B的方向 */
    Uint16EqualByte2(MrdrEngOut.engbb_freq, tm+342);               /* 电机B的频率 */
    Uint16EqualByte2(MrdrEngOut.engbb_step, tm+344);               /* 电机B的步数 */
    tm[346] = MrdrEngOut.engbb_mode;                               /* 电机B的工作模式 */
}

/* 电机控制组帧 */
void MrEngCtrlFrame(void)
{
    MrdrEngOut.engaa_dir  = MrdrCal.eng_dir[0];
    MrdrEngOut.engaa_freq = MrdrCal.eng_freq[0];
    MrdrEngOut.engaa_step = MrdrCal.eng_step[0];
    MrdrEngOut.engaa_mode = MrdrCal.eng_mode[0];

    MrdrEngOut.engbb_dir  = MrdrCal.eng_dir[1];
    MrdrEngOut.engbb_freq = MrdrCal.eng_freq[1];
    MrdrEngOut.engbb_step = MrdrCal.eng_step[1];
    MrdrEngOut.engbb_mode = MrdrCal.eng_mode[1];
}

/* 天线展开控制 */
static void AntExpandTmk902a(void)
{
    MrdrRadio.track_mode = MRDR_MODE_EXPAND;
}

/* 天线收拢控制 */
static void AntPackTmk9035(void)
{
    MrdrRadio.track_mode = MRDR_MODE_PACK;
}

/* 天线待机控制 */ // 无控模式
static void AntStandbyTmk9030(void)
{
    MrdrRadio.track_mode = MRDR_MODE_NONE;
}

/* 天线保持控制 */
static void AntKeepTmk903a(void)
{
    MrdrRadio.track_mode = MRDR_MODE_KEEP;
}

/* 天线归零控制 */
static void AntZeroTmk9045(void)
{
    MrdrRadio.track_mode = MRDR_MODE_ZERO;
}

/* 天线程序跟踪控制 */
static void AntProTrackTmk904a(void)
{
    MrdrRadio.track_mode = MRDR_MODE_PROTRACK;
}

/* 天线自主跟踪控制 */
static void AntAutoTrackTmk9055(void)
{
    MrdrRadio.track_mode = MRDR_MODE_AUTOTRACK;
}

/* 零位角度修正 */
static void AngZeroTmk906a(uint8_tt *tc)
{
    uint16_tt fai_zero = 0, theta_zero = 0;
    fai_zero   = Byte2EqualInt16(tc);
    theta_zero = Byte2EqualInt16(tc+2);
    MrdrParam.fai_zero   = (double)fai_zero * 0.01;
    MrdrParam.theta_zero = (double)theta_zero * 0.01;
}

/* 天线上限角度 */ //基于零位角偏移，默认为正数
static void AnghlimTmk9075(uint8_tt *tc)
{
    uint16_tt fai_hlim = 0, theta_hlim = 0;

    fai_hlim   = Byte2EqualUint16(tc);
    theta_hlim = Byte2EqualUint16(tc+2);
    MrdrParam.fai_hlim   = (double)fai_hlim * 0.01;
    MrdrParam.theta_hlim = (double)theta_hlim * 0.01;

//    sci_printf("\r\n####### MrdrParam.fai_hlim=%f   MrdrParam.theta_hlim=%f #######\r\n", MrdrParam.fai_hlim, MrdrParam.theta_hlim);
}

/* 天线下限角度 */ //基于零位角偏移，默认为负数
static void AngllimTmk907a(uint8_tt *tc)
{
    uint16_tt fai_llim = 0, theta_llim = 0;

    fai_llim   = Byte2EqualUint16(tc);
    theta_llim = Byte2EqualUint16(tc+2);
    MrdrParam.fai_llim   = -((double)fai_llim * 0.01); //changed by liubofei  (double)fai_llim * 0.01 ->
    MrdrParam.theta_llim = -((double)theta_llim * 0.01);

//    sci_printf("\r\n####### MrdrParam.fai_llim=%f  MrdrParam.theta_llim=%f #######\r\n", MrdrParam.fai_llim, MrdrParam.theta_llim);

}

/* 天线角速度 */
void MrTcWlimTmk9085(uint8_tt *tc)
{
    uint16_tt wfai_lim = 0, wtheta_lim = 0;

    wfai_lim   = Byte2EqualUint16(tc);
    wtheta_lim = Byte2EqualUint16(tc+2);
    MrdrParam.wfai_lim   = (double)wfai_lim * 0.001;
    MrdrParam.wtheta_lim = (double)wtheta_lim * 0.001;
}

#if 0
/* 减速比上注 */
void MrTcReduTmka001(uint8_tt *tc)
{
    if (SingleIsNor(tc) == M_TRUE) {
        MrdrParam.redu_ratio = (double)Byte4CopySingle(tc);
    }
}

/* 步距角上注 */
void MrTcStepTmka002(uint8_tt *tc)
{
    if (SingleIsNor(tc) == M_TRUE) {
        MrdrParam.step_angle = (double)Byte4CopySingle(tc);
    }
}

/* 本体系到微波坐标系的转换矩阵上注 */
void MrTcAb2wbTmka003(uint8_tt *tc)
{
    if ((DblArrIsNor(tc, 9) == M_TRUE) &&
        (DblArrIsZero(tc, 9) == M_FALSE))
    {
        for (uint32_tt i = 0; i < 3; i++) {
            for (uint32_tt j = 0; j < 3; j++) {
                MrdrParam.Ab2wb[i][j] = Byte8CopyDbl(tc+24*i+8*j);
            }
        }
    }
}

/* 偏航角俯仰角上下限上注 */
void MrTcAngLimTmka004(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 4) == M_TRUE) {
        MrdrParam.fai_hlim = (double)Byte4CopySingle(tc);
        MrdrParam.fai_llim = (double)Byte4CopySingle(tc+4);
        MrdrParam.theta_hlim = (double)Byte4CopySingle(tc+8);
        MrdrParam.theta_llim   = (double)Byte4CopySingle(tc+12);
    }
}

/* 比列系数上注 */
void MrTcPiTmka005(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 3) == M_TRUE) {
        MrdrParam.Kp[0] = (double)Byte4CopySingle(tc);
        MrdrParam.Kp[1] = (double)Byte4CopySingle(tc);
        MrdrParam.Ki[0] = (double)Byte4CopySingle(tc+4);
        MrdrParam.Ki[1] = (double)Byte4CopySingle(tc+4);
        MrdrParam.Um[0] = (double)Byte4CopySingle(tc+8);
        MrdrParam.Um[1] = (double)Byte4CopySingle(tc+8);
    }
}

/* 控制角速度限幅上注 */
void MrTcWlimTmka006(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 2) == M_TRUE) {
        MrdrParam.wfai_lim   = (double)Byte4CopySingle(tc);
        MrdrParam.wtheta_lim = (double)Byte4CopySingle(tc+4);
    }
}

/* 零位角上注 */
void MrTcZeroTmka007(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 2) == M_TRUE) {
        MrdrParam.fai_zero   = (double)Byte4CopySingle(tc);
        MrdrParam.theta_zero = (double)Byte4CopySingle(tc+4);
    }
}

/* 允许搜索上注 */
void MrTcAllowTmka008(uint8_tt *tc)
{
    MrdrParam.rect_allow = (bool_tt)Byte4EqualUint32(tc);
}

/* 最小搜索角度上注 */
void MrTcStepTmka009(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 2) == M_TRUE) {
        MrdrParam.fai_step   = (double)Byte4CopySingle(tc);
        MrdrParam.theta_step = (double)Byte4CopySingle(tc+4);
    }
}

/* 停止角度上注 */
void MrTcStopTmka00a(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 2) == M_TRUE) {
        MrdrParam.fai_stop = (double)Byte4CopySingle(tc);
        MrdrParam.theta_stop = (double)Byte4CopySingle(tc+4);
    }
}

/* 判断阈值上注 */
void MrTcMinTMKa00b(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 2) == M_TRUE) {
        MrdrParam.fai_min = (double)Byte4CopySingle(tc);
        MrdrParam.theta_min = (double)Byte4CopySingle(tc+4);
    }
}

/* 信号阈值上注 */
void MrTcSignalTmka00c(uint8_tt *tc)
{
    if (SingleIsNor(tc) == M_TRUE) {
        MrdrParam.signal_power_lim = (double)Byte4CopySingle(tc);
    }
}

/* 修正值上注 */
void MrTcMdyTmka00d(uint8_tt *tc)
{
    if (SingleArrIsNor(tc, 2) == M_TRUE) {
        MrdrRect.fai_mdy = (double)Byte4CopySingle(tc);
        MrdrRect.theta_mdy = (double)Byte4CopySingle(tc+4);
    }
}

/* 最大搜索次数上注 */
void MrMaxTmka00e(uint8_tt *tc)
{
    MrdrParam.rect_max = Byte4EqualUint32(tc);
}

/* 允许修正标志上注 */
void MrAdjTmka00f(uint8_tt *tc)
{
    MrdrParam.rect_adj = (bool_tt)Byte4EqualUint32(tc);
}
#endif

uint16_tt GSPP_checksum_Fpga_Ctrl( void *MsgPtr ,uint8_t buflen )
{
    uint16_t wWordCheckSum = 0;
    uint16_t nLoops        = 0;
    uint8_t *pBuf          = NULL;

    if(NULL != MsgPtr)
    {
        pBuf       = (uint8_t *)MsgPtr;
        for(nLoops = 0;nLoops < buflen;nLoops=nLoops+1)
        {
            wWordCheckSum += (pBuf[nLoops]);
        }

    }

    return wWordCheckSum;
}

void fpga_ctrl_cmd(uint16_t cmd, uint16_t param1,  uint16_t param2)
{
    uint8_t tx_data[11] = {0xEB, 0x90, 0x02, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint16_t epdu_calc, epdu_calc_get;

    //switch (cmd)
    {
      //  case 0x0EA1; //电机运动使能 / 电机运动禁止

            tx_data[4]=((cmd >> 8) & 0xFF);
            tx_data[5]=(cmd & 0xFF);
            tx_data[6]=((param1 >> 8) & 0xFF);
            tx_data[7]=(param1 & 0xFF);
            tx_data[8]=((param2 >> 8) & 0xFF);
            tx_data[9]=(param2 & 0xFF);
            epdu_calc = GSPP_checksum_Fpga_Ctrl(&tx_data[2], 8);
            tx_data[10] = epdu_calc & 0xFF;

            hexDump("FpgaTcCtrl", (void *)tx_data, 11);
#if 0
            //For QSD's FPGA <-> MCU uart
            fpga_send(EUART_FPGA, tx_data, 11);
#else
            //For GYX's FPGA <-> MCU uart
            euart_send(EUART_FPGA, tx_data, 11);
#endif

    //        break;
    }
}

/* 遥控解析 */
void MrTcParse(void)
{   
    //uint8_t  arr[256];
    //uint16_t apid = 0, tag = 0;
    uint16_t arr[3];
    uint8_t num = 0;
    uint8_t queue_size = 0;
    uint16_t cmd_fun=0 , tag=0, param1=0, param2=0;
    uint32_t i;
    uint16_t temp;
    float test;

//    FloatUintConverter converter_data;

   // printf_term("TTTTTTTTTTTTTTTT\r\n");
    queue_size = g_str_tc_queue.size;

    for (i = 0; i < queue_size; i++) {
        //MrdrCmdMsg.cmd_num++;
        g_str_slow_tm_data.tm.board_tm.tc_recv_cnt++;
        memset(arr, 0, sizeof(arr));
//        MrDequeue(arr); //使用 uint16 的队列
//        apid = Byte2EqualUint16(arr);
//        tag  = Byte2EqualUint16(arr+6);

//        MrdrCmdMsg.cmd_tag = tag;

        B1553_tc_Dequeue(arr);

        cmd_fun = arr[0]; // 16bit

//        sci_printf("---- TC_TC CMD [0]:0x%04X  [1]:0x%04X  [2]:0x%04X ---- \r\n", arr[0], arr[1], arr[2]);

        switch (cmd_fun){
        case 0x0000: //遥控 立即指令
            tag  = arr[1];

            switch (tag){
                case 0x0001: // 电机运动使能
                    sci_printf("Motor Enable [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    fpga_ctrl_cmd(0x0EA1, 0x5555, 0xAAAA);
                    break;

                case 0x0002: // 电机运动禁止
                    sci_printf("Motor Disable [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    fpga_ctrl_cmd(0x0EA1, 0xAAAA, 0xAAAA);
                    break;

                case 0x0003: // 电机X轴待机模式
                    sci_printf("Motor X [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    fpga_ctrl_cmd(0x0EA2, 0x0000, 0xAAAA);
                    break;

                case 0x0004: // 电机X轴保持模式
                    sci_printf("Motor X [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    fpga_ctrl_cmd(0x0EA3, 0x0000, 0xAAAA);
                    break;

                case 0x0005: // 电机Y轴待机模式
                    sci_printf("Motor Y [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    fpga_ctrl_cmd(0x0EB2, 0x0000, 0xAAAA);
                    break;

                case 0x0006: // 电机Y轴保持模式
                    sci_printf("Motor Y [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    fpga_ctrl_cmd(0x0EB3, 0x0000, 0xAAAA);
                    break;

                case 0x0007: // 天线待机控制 ===========================
                    sci_printf("cmd:  QV Standby [0x%04X]\r\n", tag);
                    MrdrEngFlag.eng_f_aa = 0;
                    MrdrEngFlag.eng_f_bb = 0;
                    MrdrCal.track_mode = 0x00;
                    MrdrParam.voltage_sta = 0x55;

                    //MrModeNone(); //待机模式
                    AntStandbyTmk9030();

                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0008: // 天线保持控制 ===========================
                    sci_printf("cmd: QV Hold [0x%04X]\r\n", tag);
                    MrdrEngFlag.eng_f_aa = 0;
                    MrdrEngFlag.eng_f_bb = 0;
                    MrdrCal.track_mode = 0x00;
                    MrdrParam.voltage_sta = 0x55;

					AntKeepTmk903a();           /* 天线保持控制 */
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0009: // 天线展开控制 ===========================
                    sci_printf("cmd: QV Open [0x%04X]\r\n", tag);
                    MrdrEngFlag.eng_f_aa = 0;
                    MrdrEngFlag.eng_f_bb = 0;
                    MrdrCal.track_mode = 0x00;
                    MrdrParam.voltage_sta = 0x55;

                    //fpga_ctrl_cmd(0x0EA1, 0x5555, 0xAAAA); //电机运动使能

					////MrdrCmdMsg.cmd_status = TCCMD_NORMAL;
		            MrdrRect.ck_cnt = 1;
		            //MrdrRect.ck_cnt_fai = 1;        //首拍
		            //MrdrRect.ck_cnt_theta = 1;        //首拍
		            AntExpandTmk902a();         /* 天线展开控制 */
				
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x000A: // 天线收拢控制  =========================
                    sci_printf("cmd: QV Close [0x%04X]\r\n", tag);	

                    MrdrEngFlag.eng_f_aa = 0;
                    MrdrEngFlag.eng_f_bb = 0;
                    MrdrCal.track_mode = 0x00;
                    MrdrParam.voltage_sta = 0x55;

                    MrdrRect.ck_cnt = 1;

                    //fpga_ctrl_cmd(0x0EA1, 0x5555, 0xAAAA); //电机运动使能
					//MrdrRect.ck_cnt_fai = 1;        //首拍
					//MrdrRect.ck_cnt_theta = 1;        //首拍
					AntPackTmk9035();           /* 天线收拢控制 */
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x000B: // 天线归零控制 =============================
                    sci_printf("cmd: QV Zero [0x%04X]\r\n", tag);
                    MrdrEngFlag.eng_f_aa = 0;
                    MrdrEngFlag.eng_f_bb = 0;
                    MrdrCal.track_mode = 0x00;
                    //fpga_ctrl_cmd(0x0EA1, 0x5555, 0xAAAA); //电机运动使能
                    MrdrParam.voltage_sta = 0x55;

					MrdrRect.ck_cnt = 1;
					//MrdrRect.ck_cnt_fai = 1;        //首拍
					//MrdrRect.ck_cnt_theta = 1;        //首拍
					AntZeroTmk9045();           /* 天线归零控制 */
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x000C: // 天线程序跟踪模式 ============================
                    sci_printf("cmd: QV ChengKong [0x%04X]\r\n", tag);
                    MrdrEngFlag.eng_f_aa = 0;
                    MrdrEngFlag.eng_f_bb = 0;
                    MrdrCal.track_mode = 0x01;
                    MrdrParam.voltage_sta = 0x55;

                    //fpga_ctrl_cmd(0x0EA1, 0x5555, 0xAAAA); //电机运动使能

		            MrdrRect.ck_cnt = 1;
		            //MrdrRect.ck_cnt_fai = 1;        //首拍
		            //MrdrRect.ck_cnt_theta = 1;        //首拍
		            AntProTrackTmk904a();       /* 天线程序跟踪控制 */
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x000D: // 天线自动跟踪模式 ============================
                    sci_printf("cmd: QV ZiGen [0x%04X]\r\n", tag);
                    MrdrEngFlag.eng_f_aa = 0;
                    MrdrEngFlag.eng_f_bb = 0;
                    MrdrCal.track_mode = 0x02;
                    //fpga_ctrl_cmd(0x0EA1, 0x5555, 0xAAAA); //电机运动使能

                    MrdrRect.ck_cnt = 1;
                    MrdrRect.ck_cnt_serch = 1;
		            //MrdrRect.ck_cnt_fai = 1;        //首拍
		            //MrdrRect.ck_cnt_theta = 1;        //首拍
		            AntAutoTrackTmk9055();      /* 天线自主跟踪 */
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x000E: // 软件上注
                    sci_printf("cmd: Shangzhu [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x000F: // 强制切换1553B总线A通道
                    sci_printf("cmd: 1553B -- A -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0010: // 强制切换1553B总线B通道
                    sci_printf("cmd: 1553B -- B -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0011: // 自主选择1553B总线通道
                    sci_printf("cmd: 1553B -- auto -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0012: // 1553B总线恢复指令
                    sci_printf("cmd: 1553B -- HuiFu -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0013: // 安全模式-1
                    sci_printf("cmd: Safe Mode -- 1 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0014: // 安全模式-2
                    sci_printf("cmd: Safe Mode -- 2 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0015: // 安全模式-3
                    sci_printf("cmd: Safe Mode -- 3 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0016: // 安全模式-4
                    sci_printf("cmd: Safe Mode -- 4 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0017: // 退出安全模式-1
                    sci_printf("cmd: Turn Off Safe Mode -- 1 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0018: // 退出安全模式-2
                    sci_printf("cmd: Turn Off Safe Mode -- 2 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x0019: // 退出安全模式-3
                    sci_printf("cmd: Turn Off Safe Mode -- 3 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x001A: // 退出安全模式-4
                    sci_printf("cmd: Turn Off Safe Mode -- 4 -- [0x%04X]\r\n", tag);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x001B: // 跟踪地面站1
                    sci_printf("cmd: Station_Pos1 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 1;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x001C: // 跟踪地面站2
                    sci_printf("cmd: Station_Pos2 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 2;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x001D: // 跟踪地面站3
                    sci_printf("cmd: Station_Pos3 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 3;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x001E: // 跟踪地面站4
                    sci_printf("cmd: Station_Pos4 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 4;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x001F: // 跟踪地面站5
                    sci_printf("cmd: Station_Pos5 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 5;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x0020: // 跟踪地面站6
                    sci_printf("cmd: Station_Pos6 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 6;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x0021: // 跟踪地面站7
                    sci_printf("cmd: Station_Pos7 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 7;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x0022: // 跟踪地面站8
                    sci_printf("cmd: Station_Pos8 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 8;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x0023: // 跟踪地面站9
                    sci_printf("cmd: Station_Pos9 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 9;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x0024: // 跟踪地面站10
                    sci_printf("cmd: Station_Pos10 [0x%04X]\r\n", tag);
                    MrdrRadio.station_pos = 10;
                    sci_printf(" station_pos[%d]   %f  %f  %f\r\n", MrdrRadio.station_pos, E_R0_sta[MrdrRadio.station_pos][0], E_R0_sta[MrdrRadio.station_pos][1], E_R0_sta[MrdrRadio.station_pos][2]);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                case 0x5500://从基础区加载MCU
                    sci_printf("cmd: load mcu from flash [0x%04X]\r\n", tag);
//                    *(uint32_t *)IMAGE_SRC_REG = 0;
                    fpga_ctrl_cmd(0x0EE1, 0x5555, 0xAAAA);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x5501://从更新基础区加载MCU
                    sci_printf("cmd: load mcu from mram [0x%04X]\r\n", tag);
//                    *(uint32_t *)IMAGE_SRC_REG = 1;
                    fpga_ctrl_cmd(0x0EE1, 0xAAAA, 0xAAAA);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x5502://复位MCU
                    sci_printf("cmd: reset mcu [0x%04X]\r\n", tag);
                    fpga_ctrl_cmd(0x0EA8, 0x5555, 0xAAAA);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;
                case 0x5503://MCU复位计数清零
                    sci_printf("cmd: mcu reset cnt clear [0x%04X]\r\n", tag);
                    fpga_ctrl_cmd(0x0EA9, 0x5555, 0xAAAA);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    break;

                default:
                    MrdrCmdMsg.cmd_err_num++;
                    sci_printf("---- TC_TC CMD_FUN ERROR ---- \r\n");
                    break;
            }

            break;

        case 0x00A0: //电机X轴正向闭环模式
            sci_printf("Motor X ZhengXiangBiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EA4, param1, param2);
            break;

        case 0x00A1: //电机X轴反向闭环模式
            sci_printf("Motor X FanXiangBiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EA5, param1, param2);
            break;

        case 0x00A2: //电机X轴正向开环模式
            sci_printf("Motor X ZhengXiangKaiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EA6, param1, param2);
            break;

        case 0x00A3: //电机X轴反向开环模式
            sci_printf("Motor X FanXiangKaiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EA7, param1, param2);
            break;

        case 0x00A4: //电机Y轴正向闭环模式
            sci_printf("Motor Y ZhengXiangBiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EB4, param1, param2);
            break;

        case 0x00A5: //电机Y轴反向闭环模式
            sci_printf("Motor Y FanXiangBiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EB5, param1, param2);
            break;

        case 0x00A6: //电机Y轴正向开环模式
            sci_printf("Motor Y ZhengXiangKaiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EB6, param1, param2);
            break;

        case 0x00A7: //电机Y轴反向开环模式
            sci_printf("Motor Y FanXiangKaiHuan [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EB7, param1, param2);
            break;

        case 0x00A8: //电机频率门限设置
            sci_printf("Motor Freq [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EBA, param1, param2);
            break;

        case 0x00A9: //X轴角度范围设置
            sci_printf("Motor X JiaoDuFanWei [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EC1, param1, param2);
            break;

        case 0x00AA: //Y轴角度范围设置
            sci_printf("Motor Y JiaoDuFanWei [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EC2, param1, param2);
            break;
/*
        case 0x00AB: //电机加速度频率门限设置 // 暂时预留
            g_str_fast_tm_data.tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];

            sci_printf("Motor JiaSuDu [Freq a] [0x%04X] [ 0x%04X  0x%04X ]\r\n", cmd_fun, param1, param2);

           // MrdrParam.a_lim = (float) param1 / 256; //数据类型暂时不确定，暂时配置 //给进来不除以系数 数值很大，电机转动会很快的
            break;
*/
        case 0x00AC: //零位角度注入
            sci_printf("Zero Input [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1]; //方位 fai X
            param2 = arr[2]; //俯仰 theta Y
            MrdrParam.fai_zero =  (double)param1 * 360 / 65536; // 方位 【Y】
            MrdrParam.theta_zero = (double)param2 * 360 / 65536; // 俯仰 [X]

            mram_data_write_all_area(DATA_FAI_THETA_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_FAI_THETA(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入
            /*
            mram_data_write_all_area(DATA_FAI(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入
            mram_data_write_all_area(DATA_THETA(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入
            */
            sci_printf("param1=0x%X, param2=0x%X\r\n", param1, param2);
            sci_printf("MrdrParam.fai_zero=%f, MrdrParam.theta_zero=%f\r\n", MrdrParam.fai_zero,  MrdrParam.theta_zero);

#if 0
            //放到 main() 开始，读取 MRAM 关键数据并赋值
            if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_FAI_THETA_FLAG(0), MRAM_BACKUP_OFFSET))
            {
                converter_data.u_val = mram_data_read_and_tmr(DATA_FAI_THETA(0), MRAM_BACKUP_OFFSET);

//                temp = (uint16_t)(converter_data.u_val >> 16);
//                test = (float)temp * 360 / 65536;
                sci_printf("[Mram Read Data fai] float: %f  hex: 0x%04X\r\n", (float)(converter_data.u_val >> 16) * 360 / 65536, temp);
                sci_printf("[Mram Read Data theta] float: %f  hex: 0x%04X\r\n", (float)(converter_data.u_val & 0xFFFF) * 360 / 65536, temp);

            }
            else
            {
                sci_printf("Don't Write Data To Mram Or Data Error\r\n");
            }
#endif
            break;

        case 0x00AD: //电机X轴当前步数设置
            sci_printf("Motor X Step [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EB8, param1, param2);
            break;

        case 0x00AE: //电机Y轴当前步数设置
            sci_printf("Motor Y Step [0x%04X]\r\n", cmd_fun);

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            fpga_ctrl_cmd(0x0EB9, param1, param2);
            break;

        case 0x00B0: //天线跟踪控制系数-Kp
            sci_printf("QV_KP [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.Kp = be16_to_float_tc(param1, param2);
            sci_printf("QV_KP = %f  hex: 0x%08X param1=0x%04X param2=0x%04X\r\n", MrdrParam.Kp, ((uint32_t)param1 << 16) | param2, param1, param2);


          //converter_data.f_val = MrdrParam.Kp;
            //write data to Mram
//            memcopy((void *)DATA_FAI_THETA_FLAG, &MrdrParam.Kp, 1);
            mram_data_write_all_area(DATA_KP_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_KP(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

//            sci_printf("QV_KP = %f  hex: 0x%08X\r\n", MrdrParam.Kp, ((uint32_t)param1 << 16) | param2);
#if 0
            //For To Test
            //放到 main() 开始，读取 MRAM 关键数据并赋值
            if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_KP_FLAG(0), MRAM_BACKUP_OFFSET))
            {
                converter_data.u_val = mram_data_read_and_tmr(DATA_KP(0), MRAM_BACKUP_OFFSET);
                sci_printf("[Mram Read Data] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
            }
            else
            {
                sci_printf("Don't Write Data To Mram Or Data Error\r\n");
            }
            break;
#endif
            break;
        case 0x00B1: //天线跟踪控制系数-Ki
            sci_printf("QV_Ki [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.Ki = be16_to_float_tc(param1, param2);
            sci_printf("QV_Ki = %f  hex: 0x%08X param1=0x%04X param2=0x%04X\r\n", MrdrParam.Ki, ((uint32_t)param1 << 16) | param2, param1, param2);

            mram_data_write_all_area(DATA_KI_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_KI(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

#if 0
            //For To Test
            //放到 main() 开始，读取 MRAM 关键数据并赋值
            if(MRAM_W_FLAG == mram_data_read_and_tmr(DATA_KI_FLAG(0), MRAM_BACKUP_OFFSET))
            {
                converter_data.u_val = mram_data_read_and_tmr(DATA_KI(0), MRAM_BACKUP_OFFSET);
                sci_printf("[Mram Read Data] float: %f  hex: 0x%08X\r\n", converter_data.f_val, converter_data.u_val);
            }
            else
            {
                sci_printf("Don't Write Data To Mram Or Data Error\r\n");
            }
#endif
            break;

        case 0x00B2: //天线跟踪控制系数-Kd
            sci_printf("QV_Kd [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.Kd = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_KD_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_KD(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00B3: //积分限幅
            sci_printf(" Um [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.Um = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_UM_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_UM(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00B4: //角速度限幅系数
            sci_printf(" kw [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.kw = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_KW_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_KW_MAX(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00B5: //角速度限幅
            sci_printf(" w_lim [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.w_lim = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_W_LIM_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_W_LIM(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00B6: //角加速度限幅
            sci_printf(" a_lim [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.a_lim = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_A_LIM_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_A_LIM(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00B7: //X轴最小搜索步距角
            sci_printf(" fai_step [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.fai_step = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_FAI_STEP_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_FAI_STEP(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00B8: //Y轴最小搜索步距角
            sci_printf(" theta_step [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.theta_step = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_THETA_STEP_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_THETA_STEP(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00B9: //X轴停止搜索时极值电压阈值
            sci_printf(" fai_stop [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.fai_stop = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_FAI_STOP_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_FAI_STOP(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00BA: //Y轴停止搜索时极值电压阈值
            sci_printf(" theta_stop [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.theta_stop = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_THETA_STOP_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_THETA_STOP(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00BB: //X轴搜索时运动角度判断阈值
            sci_printf(" fai_min [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.fai_min = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_FAI_MIN_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_FAI_MIN(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00BC: //Y轴搜索时运动角度判断阈值
            sci_printf(" theta_min [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.theta_min = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_THETA_MIN_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_THETA_MIN(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00BD: //自跟踪停止搜索时极值电压最小值
            sci_printf(" signal_power_low [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.signal_power_low = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_SIGNAL_POWER_LOW_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_SIGNAL_POWER_LOW(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00BE: //自跟踪停止搜索时极值电压最大值
            sci_printf(" signal_power_high [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.signal_power_high = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_SIGNAL_POWER_HIGH_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_SIGNAL_POWER_HIGH(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00BF: //某一轴最大连续搜索步数
            sci_printf(" rect_max [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            //MrdrParam.rect_max = be16_to_float_tc(param1, param2);
            MrdrParam.switch_step = be16_to_float_tc(param1, param2);


            //write data to Mram
            mram_data_write_all_area(DATA_SWITCH_STEP_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_SWITCH_STEP(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00C0: //X轴允许搜索的最小跟踪误差
            sci_printf(" fai_err_min [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.fai_err_min = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_FAI_ERR_MIN_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_FAI_ERR_MIN(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00C1: //Y轴允许搜索的最小跟踪误差
            sci_printf(" theta_err_min [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.theta_err_min = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_THETA_ERR_MIN_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_THETA_ERR_MIN(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;

        case 0x00C2: //天线跟踪控制前瞄时间
            sci_printf(" pre_point_time [0x%04X]\r\n", cmd_fun);
            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            param1 = arr[1];
            param2 = arr[2];
            MrdrParam.pre_point_time = be16_to_float_tc(param1, param2);

            //write data to Mram
            mram_data_write_all_area(DATA_PRE_POINT_TIME_FLAG(0), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
            mram_data_write_all_area(DATA_PRE_POINT_TIME(0), ((uint32_t)param1 << 16) | param2, MRAM_BACKUP_OFFSET); //源数据写入

            break;


        case 0x00C3: //地面站 上注指令
            num  = (uint8_t)arr[1];
/*
            sci_printf(" ####[111111] 0000000000000000000000000000 0x00C3\r\n");
            sci_printf("[TC] g_buf_B1553_station_pos_cmd[2] = 0x%04X, ", g_buf_B1553_station_pos_cmd[2]);
            sci_printf("[TC] g_buf_B1553_station_pos_cmd[3] = 0x%04X, ", g_buf_B1553_station_pos_cmd[3]);
            sci_printf("[TC] g_buf_B1553_station_pos_cmd[4] = 0x%04X, ", g_buf_B1553_station_pos_cmd[4]);
            sci_printf("[TC] g_buf_B1553_station_pos_cmd[5] = 0x%04X, ", g_buf_B1553_station_pos_cmd[5]);
*/
            if((num > 0) && (num <= 15))
            {
                E_R0_sta[num][0] = be16_to_float_tc(g_buf_B1553_station_pos_cmd[2], g_buf_B1553_station_pos_cmd[3]);
                E_R0_sta[num][1] = be16_to_float_tc(g_buf_B1553_station_pos_cmd[4], g_buf_B1553_station_pos_cmd[5]);
                E_R0_sta[num][2] = be16_to_float_tc(g_buf_B1553_station_pos_cmd[6], g_buf_B1553_station_pos_cmd[7]);

                sci_printf(" num [0x%X], Station_pos %f  %f  %f\r\n", num, E_R0_sta[num][0], E_R0_sta[num][1], E_R0_sta[num][2]);

                mram_data_write_all_area(DATA_STATION_POS_FLAG(0, num), MRAM_W_FLAG, MRAM_BACKUP_OFFSET);
                mram_data_write_all_area(DATA_STATION_POS_X(0, num), ((uint32_t)g_buf_B1553_station_pos_cmd[2] << 16) | g_buf_B1553_station_pos_cmd[3], MRAM_BACKUP_OFFSET); //源数据写入
                mram_data_write_all_area(DATA_STATION_POS_Y(0, num), ((uint32_t)g_buf_B1553_station_pos_cmd[4] << 16) | g_buf_B1553_station_pos_cmd[5], MRAM_BACKUP_OFFSET); //源数据写入
                mram_data_write_all_area(DATA_STATION_POS_Z(0, num), ((uint32_t)g_buf_B1553_station_pos_cmd[6] << 16) | g_buf_B1553_station_pos_cmd[7], MRAM_BACKUP_OFFSET); //源数据写入

            }
            else
            {
                sci_printf(" ERROR NUM ... num is [0x%X]\r\n", num);
            }

            g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
            break;

#if 0
        case 0x0004: // 软件上注指令
            tag  = arr[1];
            switch (tag){

                case 0x5555: // 在轨重构控制-启动重构
                    sci_printf(" 0x5555 [0x%04X]\r\n", cmd_fun);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    param1 = arr[1];
                    param2 = arr[2];
                    break;

                case 0xAAAA: // 在轨重构包-CRC校验值
                    sci_printf(" 0xAAAA [0x%04X]\r\n", cmd_fun);
                    g_str_fast_tm_data.tm.eng_tm.tc_exec_cnt++;
                    param1 = arr[1];
                    param2 = arr[2];
                    break;

                default:
                    break;
            }
#endif
        default:
            MrdrCmdMsg.cmd_err_num++;
            MrdrCmdMsg.cmd_status = TCCMD_REC_ERR;
            sci_printf("---- TC_TC CMD ERROR ---- [ 0x%04X ]\r\n", cmd_fun);
            break;
        }
    }
}
