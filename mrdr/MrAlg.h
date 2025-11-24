/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrAlg.c
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：算法
 * 修改
 */

#ifndef MRALG_H_
#define MRALG_H_

#include "MrType.h"
#include "MrMacro.h"

#define SEARCH_CNT      20 //2s

/* 星历时间补偿 */
extern bool_tt MrEpochTimeAlign(double syst_ms, double t0_ms, double t_pre_point_time, double r0[3], double v0[3], double rt[3]);

/* 当前时刻微波系下指向矢量计算 */
extern bool_tt MrPointVecCal(double syst_ms, const TypeMrdrRadio *radio,  TypeMrdrParam *param, TypeMrdrCal *pcal);

/* 指向角度计算 */
extern void MrPointAngCal(const TypeMrdrParam *param, double rwb_aa2bb[3], double *pfai, double *ptheta);

/* 控制指令计算 */
extern void MrCtrlCmdCal(const TypeMrdrEngIn *eng_in, const TypeMrdrCollect *collect, const TypeMrdrParam *param, double cmd[2]);
extern void MrCtrlCmdCal_backup(const TypeMrdrEngIn *eng_in, const TypeMrdrCollect *collect, const TypeMrdrParam *param, double cmd[2]);


/* 控制指令的极性处理 */
extern void MrCtrlCmdPol(const TypeMrdrEngIn *eng_in, const TypeMrdrParam *param, TypeMrdrCal *pcal);

/* 矩形搜索 */
//extern void MrRecSearch(double sigle, const TypeMrdrCollect *collect, const TypeMrdrParam *param, TypeMrdrRect *prec);
void MrRecSearch(float signal_power, double fai_cmd_deg, double theta_cmd_deg, const TypeMrdrCollect *collect, TypeMrdrRect *prect, const TypeMrdrParam *param);
/* 极性零位处理 */
extern void MrPolZeroCal(const TypeMrdrParam *param, TypeMrdrCollect *collect);


extern void MrRsta_i(double ae2i[3][3], double r0[3], double rt[3]);



#endif
