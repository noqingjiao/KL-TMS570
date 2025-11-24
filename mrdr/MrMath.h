/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrMain.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：数学运算
 * 修改
 */

#ifndef MRMATH_H_
#define MRMATH_H_
#include "MrType.h"

/* 2字节数组赋值uint16数据 */
extern uint16_tt Byte2EqualUint16(uint8_tt addr[2]);

/* uint16赋值2字节数组 */
extern void Uint16EqualByte2(uint16_tt data, uint8_tt addr[2]); 

/* 2字节数组赋值int16数据 */
extern int16_tt Byte2EqualInt16(uint8_tt addr[2]);

/* int16赋值2字节数组 */
extern void Int16EqualByte2(int16_tt data, uint8_tt addr[2]);

/* 4字节数组赋值uint32数据 */
extern uint32_tt Byte4EqualUint32(uint8_tt addr[4]);

/* uint32数据赋值4字节数组 */
extern void Uint32EqualByte4(uint32_tt data, uint8_tt addr[4]);

/* 8字节数组赋值uint64数据 */
extern uint64_tt Byte8EqualUint64(uint8_tt addr[8]);

/* uint64数据赋值8字节数组 */
extern void Uint64EqualByte8(uint64_tt data, uint8_tt addr[8]);

/* 数组内存拷贝至单精度 */
extern float Byte4CopySingle(uint8_tt *addr);

/* 单精度内存拷贝至数组 */
extern void SingleCopyByte4(const float *single, uint8_tt *addr);

/* 数组内存拷贝至双精度 */
extern double Byte8CopyDbl(uint8_tt *addr);

/* 双精度内存拷贝至数组 */
extern void DblCopyByte8(const double *dbl, uint8_tt *addr);

/* 向量求模 */
extern double ModuleVec(const double *pvec, uint32_tt len);

/* double数据取符号位 */
extern double DblSign(double data);

/* 双精度的浮点数等于判断 */
extern bool_tt DblEqual(double val1, double val2, double gate);

/* 判断浮点数是否是无效值 */
extern bool_tt SingleIsNaN(uint8_tt *ptr);

/* 判断浮点数是否是无穷值 */
extern bool_tt SingleIsInf(uint8_tt *ptr);

/* 判断单精度浮点数是否正常 */
extern bool_tt SingleIsNor(uint8_tt *ptr);

/* 判断n个浮点数是否正常 */
extern bool_tt SingleArrIsNor(uint8_tt *ptr, uint32_tt n);

/* 判断双精度浮点数是否正常 */
extern bool_tt DblIsNor(uint8_tt *ptr);

/* 判断n个双精度浮点数是否正常 */
extern bool_tt DblArrIsNor(uint8_tt *ptr, uint32_tt n);

/* 单精度浮点数等于零判断 */
extern bool_tt SingleIsZero(uint8_tt *addr);

/* n个单精度浮点数等于零 */
extern bool_tt SingleArrIsZero(uint8_tt *addr, uint32_tt n);

/* 双精度浮点数等于零判断 */
extern bool_tt DblIsZero(uint8_tt *addr);

/* n个双精度浮点数等于零 */
extern bool_tt DblArrIsZero(uint8_tt *addr, uint32_tt n);

/* 四元数乘以四元数 */
extern TypeQuat QuatMulQuat(TypeQuat quat1, TypeQuat quat2);

/* 四元数转余弦矩阵 */
extern void QuatConvMatrix(TypeQuat quat, double mat[3][3]);

/* 余弦矩阵转四元数 */
extern TypeQuat matrixConvQuat(const double mat[3][3]);

/* 四元数归一化 */
extern TypeQuat QuatNormal(TypeQuat quat);

/* 向量归一化 */
extern void VecNormal(double *pvec, uint32_tt len);

/* 3x3矩阵乘以3维向量 */
extern void Matrix33MulVec3(double mat[3][3],  double vec[3], double out[3]);

/* 数据转换预设的范围 */
extern double MainRange(double data, double downdata, double updata);

/* 3维向量限幅 */
extern void Vec3LimitRange(double vec[3], double min, double max);

/* 数据限幅 */
extern double DblLimitRange(double data, double min, double max);

extern double DblLimitRange_Track(double data, double data_last, double min, double max);

/*把传入的 【轨道六根数】 转化为 【 状态矢量 [惯性系下的本星位置速度矢量R0_sat和V0_sat]】*/
extern void orb2rv(OrbitElements orbit, double R0_sat[3], double V0_sat[3]);

// 可以用于 Ai2e -> Ae2i 的转换 , 传入参数[Aif] -> Ae2i
extern void MatrixTranspose(double A[3][3], double B[3][3]);

#endif
