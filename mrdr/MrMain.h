/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrMain.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：主模块
 * 修改
 */

#ifndef MRMAIN_H_
#define MRMAIN_H_

#include "MrType.h"

/* 入口函数 */
extern void MrMain(void); 

/* 时间更新 */
extern void MrSystUpdate(uint32_tt sec, uint16_tt ms);

/* 信号强度更新 */
extern void MrSignalPowerUpdate(float signal);

/* 采集更新 */
extern void MrCollectUpdate(float fai, float theta);

/* 跟踪时的指令角度 */
extern void MrProTrackCmdAng(float fai_cmd, float theta_cmd);

/* 入队列 */
extern void MrEnqueue(uint8_tt *data);

/*任务运行*/


/* 抓取实时遥测 */
extern void MrRealtimeTmFetch(uint8_tt *arr, uint16_tt *len);

/* 抓取查询遥测 */
extern void MrRequestTmFetch(uint8_tt *arr,  uint16_tt *len);

/* 获取电机控制 */
extern void MrEngOutFetch(TypeMrdrEngOut *out);


extern void MrMain(void);

#endif
