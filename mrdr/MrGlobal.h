/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrGlobal.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：全局变量
 * 修改
 */

#ifndef MRGLOBAL_H_
#define MRGLOBAL_H_

#include "MrType.h"

extern FILE   *LOG;


extern double E_R0_sta[NUM_STATIONS][DIMENSIONS];

extern TypeMrdrRadio MrdrRadio;         // 微波广播

extern TypeMrdrParam MrdrParam;         // 微波配置参数

extern TypeMrdrCal  MrdrCal;            // 微波输出

extern TypeMrdrRect  MrdrRect;          // 矩形搜索

extern TypeMrdrCollect  MrdrCollect;    // 微波采集

extern double MrdrSystMs;               // 当前时刻

extern double  MrdrSignalPower;        // 信号强度

extern TypeMrdrEngOut MrdrEngOut;

extern TypeMrdrEngIn MrdrEngIn;

extern TypeMrdrEngFlag MrdrEngFlag;

extern FloatUintConverter converter_data;

//extern AttitudeData_t AtData;         // 姿轨数据
extern AttitudeData_info AtData;

extern EngOpenFlag_info EngOpenFlag;

#endif
