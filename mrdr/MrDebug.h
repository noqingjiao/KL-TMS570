/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrDebug.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：调试
 * 修改
 */

#ifndef MRDEBUG_H_
#define MRDEBUG_H_

#include "MrType.h"

typedef struct {
    double  t0_ms;              // 平台广播时间戳，ms
    uint8_tt track_mode;         // 跟踪模式，0/1，程控跟踪/自主跟踪
    float   fai_cmd;            // 平台的偏航角指令，°
    float   theta_cmd;          // 平台的俯仰角指令，°
    double  r0_aa[3];           // 惯性系下的本星位置矢量，m
    double  v0_aa[3];           // 惯性系下的本星速度矢量，m/s
    double  r0_bb[3];           // 惯性系下的邻星位置矢量，m
    double  v0_bb[3];           // 惯性系下的邻星速度矢量，m/s
    double  wbi_deg[3];         // 平台的本体系相对惯性系的角速度，°/s
    double  Ai2b[3][3];         // 平台的惯性系到本体系的姿态转换矩阵
} __attribute__((packed)) TypeDebugRadio;

extern void MrSimCloseLoop(void);

extern TypeDebugRadio DebugRadio;

extern void DebugRadioTransfer(uint8_tt radio[]);

#endif
