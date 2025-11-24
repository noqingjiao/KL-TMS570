/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrTmTc.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：遥控遥测
 * 修改
 */

#ifndef MRTMTC_H_
#define MRTMTC_H_

#include "MrType.h"


/* 循环队列 */
typedef struct 
{
    uint32_tt front;       /* 队首指针 */
    uint32_tt rear;        /* 队尾指针 */
    uint32_tt size;        /* 队长 */
    uint8_tt  data[QUEUE_MAX_SIZE][256];
} TypeMrdrQueue;

typedef struct MrdrTm
{
    uint8_tt apid[2];
    uint8_tt seq[2];
    uint8_tt len[2];
    uint8_tt userdata[347];
} __attribute__((packed)) TypeMrdrTm;

/* 实时遥测 */
typedef struct MrdrRealtimeTm
{
    uint16_tt apid;
    uint16_tt seq;
    uint16_tt len;

    uint16_tt cmd_type;
    uint8_tt  mode;
    int16_tt  spd_cmd[2];
//    int16_tt  fai_m_xb;
//    int16_tt  theta_m_xb; //liubofei
    int16_tt  fai_m;
    int16_tt  theta_m;
    uint32_tt systSec;
}__attribute__((packed)) TypeMrdrRealtimeTm;

/* 查询遥测 */
typedef struct MrdrRequestTm
{
    uint16_tt apid;
    uint16_tt seq;
    uint16_tt len;

    uint16_tt cmd_type;
    uint8_tt  sign;
    uint8_tt  label1_bytes3[3];
    uint16_tt fai_hlim;
    uint16_tt theta_hlim;
    uint16_tt fai_llim;
    uint16_tt theta_llim;
    int16_tt  fai_zero;
    int16_tt  theta_zero;
    uint16_tt wfai_lim;
    uint16_tt wtheta_lim;
    uint8_tt  label2_bytes10[10];
    uint8_tt  send_num;
    uint8_tt  rec_num;
    uint8_tt  cmd_num;      /* 指令计数 */
    uint8_tt  cmd_status;   /* 指令状态 */
    uint8_tt  cmd_tag;      /* 指令标签 */
    uint8_tt  cmd_err_num;  /* 错误指令计数 */
    uint8_tt  label3_bytes2[2];
}__attribute__((packed)) TypeMrdrRequestTm;

typedef struct MrdrCmdMsg
{
    uint8_tt  cmd_num;      /* 指令数 */
    uint8_tt  cmd_status;   /* 指令状态 */
    uint8_tt  cmd_tag;    /* 指令标签 */
    uint8_tt  cmd_err_num;  /* 错误指令数 */
} TypeMrdrCmdMsg;


extern TypeMrdrRealtimeTm MrdrRealtimeTm;

extern TypeMrdrRequestTm MrdrRequestTm;

//extern FloatUintConverter converter_data;

/* 入队列 */
extern void MrEnqueue(uint8_tt *data);

/* 出队列 */
extern void MrDequeue(uint8_tt *data);

/* 平台广播流解析 */
extern void MrRadioParse(uint8_tt *radio);

/* 平台广播流解析 */
extern void MrCollectParse(uint8_tt *collect);

/* 遥测组帧 */
extern void MrTmFrame(void);

/* 生成实时遥测 */
extern void MrRealtimeTmCreate(void);

/* 生成请求遥测 */
extern void MrRequestTmCreate(void);

/* 抓取实时遥测，星务软件使用 */
extern void MrRealtimeTmFetch(uint8_tt *arr, uint16_tt *len);

/* 抓取查询遥测，星务软件使用 */
extern void MrRequestTmFetch(uint8_tt *arr,  uint16_tt *len);

/* 遥测用户数据更新 */
extern void MrTmUserUpdate(uint8_tt *tm);

/* 电机控制组帧 */
extern void MrEngCtrlFrame(void);

/* 遥控解析 */

extern void MrTcParse(void);

extern uint16_tt GSPP_checksum_Fpga_Ctrl( void *MsgPtr ,uint8_tt buflen );

extern float be16_to_float_tc(uint16_tt high, uint16_tt low);

extern void fpga_ctrl_cmd(uint16_tt cmd, uint16_tt param1,  uint16_tt param2);

#endif
