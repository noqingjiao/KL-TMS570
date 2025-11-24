#ifndef __YHINLTOFIXDCM_H__
#define __YHINLTOFIXDCM_H__
/*
 * 版本:1.00
 * 时间:2025
 * 说明:算法
 * 编写:liubofei
 */
//
// brief  : 惯性系到地固系方向余弦矩阵
// param  : Time UTC时间戳（1970-1-1 0:0:0起的秒数）， A_if 惯性系转地固系3*3矩阵
//
void __YHInlToFixDcm(double Time, double A_if[3][3]);

//void MatrixTranspose(const double A[3][3], double B[3][3]);

#endif
