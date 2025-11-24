/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrMode.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：模式
 * 修改
 */

#ifndef MRMODE_H_
#define MRMODE_H_

#include "MrType.h"
#include "MrMacro.h"

typedef struct 
{
    uint32_tt stage;
    uint32_tt stage_first_ticks;
    uint32_tt stage_second_ticks;
    uint32_tt stage_third_ticks;
} TypeMrdrMode;

/* 电机控制 */
extern void SmuMainAfter_eng_close_open_loop(uint8_tt xy_axis, uint8_tt close_open_loop);

/* 抓取模式阶段 */
extern uint32_tt MrFetchModeStage(void);

/* 模式暂存 */
extern void MrModeCached(void);

/* 每拍运行前的初始化 */
extern void MrPerRunInit(void);

/* 无控模式 */
extern void MrModeNone(void);

/* 程控模式 */
extern void MrModeProTrack(void);

/* 自主跟踪模式 */
extern void MrModeAutoTrack(void);

/* 天线展开模式 */
extern void MrModeAntExpand(void);

/* 天线收拢模式 */
extern void MrModeAntPack(void);

/* 保持模式 */
extern void MrModeKeep(void);

/* 回零模式 */
extern void MrModeZero(void);

extern void process_fpga_uart_data(void);
#endif
