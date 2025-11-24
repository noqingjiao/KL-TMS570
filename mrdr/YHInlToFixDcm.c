/*
 * 版本:1.00
 * 时间:2025
 * 说明:算法
 * 编写:liubofei
 */

#include <math.h>
#include <stdio.h>
#include <YHInlToFixDcm.h>
#include "MrType.h"
#include "sci_printf.h"

typedef double __YHD_t;

//
// brief  : 时间定义，格式：秒.秒内部分
//
typedef __YHD_t __YHTime_t;

//
// brief  : 时间戳转JD
//
#define TS2JD(timestamp)                    (((timestamp)-1609459200.0)/86400.0+2459215.5)     //time stamp to JD

//
// brief  : 时间戳转儒略世纪数
//
#define TS2CEN(timestamp)                   ((TS2JD(timestamp)-2451545.0)/36525.0)            //time stamp to JD centry

//
// brief  : 原子时转TT
//
#define TAI2TT(tai) ((tai)+37+32.184)

//unsigned int i;
#define UFOR(i,min,max) for(i=(min);(i)<(max);(i)++)


#define TWOPI       (6.28318530717958647692)               //2*pi 
#define DEG2RAD     (0.01745329251994329576)               //pi/180 
#define RAD2DEG     (57.2957795130823208767)               //180/pi
#define SEC2DEG     (2.777777777777777778e-4)              //1/3600
#define SEC2RAD     (4.848136811095359936e-6)              //1/3600*DEG2RAD 

//
// brief  : 角度转弧度
//
#define RAD(deg) ((deg)*DEG2RAD) 

__YHD_t __YHRAD_2PI(__YHD_t value)
{
    if (value > TWOPI) { return fmod(value, TWOPI); }
    if (value < 0) { return fmod(value, TWOPI) + TWOPI; }
    return value;
}

//
// brief  : 欧拉角转序
//
typedef unsigned int __YHEulSeq_t;

#define EUL_SQE_ZYX  (0x00U)
#define EUL_SQE_ZYZ  (0x11U)
#define EUL_SQE_ZXY  (0x22U)
#define EUL_SQE_ZXZ  (0x33U)
#define EUL_SQE_YXZ  (0x44U)
#define EUL_SQE_YXY  (0x55U)
#define EUL_SQE_YZX  (0x66U)
#define EUL_SQE_YZY  (0x77U)
#define EUL_SQE_XYZ  (0x88U)
#define EUL_SQE_XYX  (0x99U)
#define EUL_SQE_XZY  (0xAAU)
#define EUL_SQE_XZX  (0xBBU)

//
// brief  : 欧拉角
//
typedef struct
{
    __YHD_t R1;
    __YHD_t R2;
    __YHD_t R3;
    __YHEulSeq_t Seq;
}__YHEuler_t;

//
// brief  : 创建方向余弦矩阵，元素为0
//
#define __YHDcmCrtByZro() {0}

//
// brief  : 创建方向余弦矩阵，元素赋值
//
#define __YHDcmCrtByArgs(v00,v01,v02,v10,v11,v12,v20,v21,v22) { v00,v01,v02,v10,v11,v12,v20,v21,v22 }

//
// brief  : 创建单位阵的方向余弦矩阵
//
#define __YHDcmCrtByIdt() __YHDcmCrtByArgs(1.0,0,0,0,1.0,0,0,0,1.0)

//
// brief  : 创建绕Z轴旋转的方向余弦矩阵
//
#define __YHDcmCrtByRZ(z) __YHDcmCrtByArgs(cos(z), sin(z), 0.0, -sin(z), cos(z), 0.0, 0.0, 0.0, 1.0)

//
// brief  : 方向余弦矩阵
//
typedef struct
{
    double A00, A01, A02;
    double A10, A11, A12;
    double A20, A21, A22;
}__YHDcm_t;

typedef struct
{
    //
    // brief  : 极移X分量（rad）
    //
    double X;

    //
    // brief  : 极移Y分量（rad）
    //
    double Y;

    //
    // brief  : UT1转UTC误差量
    //
    double UT1_UTC;
}__YHEopItem_t;

//
// brief  : 欧拉角转方向余弦矩阵
//
void __YHEulToDcm(const __YHEuler_t *Eul, __YHDcm_t *DcmDest)
{
    switch (Eul->Seq)
    {
    case EUL_SQE_ZYX:
    {
        __YHD_t sx = sin(Eul->R3);
        __YHD_t sy = sin(Eul->R2);
        __YHD_t sz = sin(Eul->R1);
        __YHD_t cx = cos(Eul->R3);
        __YHD_t cy = cos(Eul->R2);
        __YHD_t cz = cos(Eul->R1);
        DcmDest->A00 = cy * cz;
        DcmDest->A01 = cy * sz;
        DcmDest->A02 = -sy;
        DcmDest->A10 = sy * sx * cz - sz * cx;
        DcmDest->A11 = sy * sx * sz + cz * cx;
        DcmDest->A12 = cy * sx;
        DcmDest->A20 = sy * cx * cz + sz * sx;
        DcmDest->A21 = sy * cx * sz - cz * sx;
        DcmDest->A22 = cy * cx;
    }
    break;
    case EUL_SQE_ZYZ:
    {
        __YHD_t sy = sin(Eul->R2);
        __YHD_t sz = sin(Eul->R1);
        __YHD_t cy = cos(Eul->R2);
        __YHD_t cz = cos(Eul->R1);
        __YHD_t sz2 = sin(Eul->R3);
        __YHD_t cz2 = cos(Eul->R3);
        DcmDest->A00 = cz2 * cy * cz - sz2 * sz;
        DcmDest->A01 = cz2 * cy * sz + sz2 * cz;
        DcmDest->A02 = -cz2 * sy;
        DcmDest->A10 = -sz2 * cy * cz - cz2 * sz;
        DcmDest->A11 = -sz2 * cy * sz + cz2 * cz;
        DcmDest->A12 = sz2 * sy;
        DcmDest->A20 = sy * cz;
        DcmDest->A21 = sy * sz;
        DcmDest->A22 = cy;
    }
    break;
    case EUL_SQE_XYZ:
    {
        __YHD_t sx = sin(Eul->R1);
        __YHD_t sy = sin(Eul->R2);
        __YHD_t sz = sin(Eul->R3);
        __YHD_t cx = cos(Eul->R1);
        __YHD_t cy = cos(Eul->R2);
        __YHD_t cz = cos(Eul->R3);

        DcmDest->A00 = cy * cz;
        DcmDest->A01 = sz * cx + sy * sx * cz;
        DcmDest->A02 = sz * sx - sy * cx * cz;
        DcmDest->A10 = -cy * sz;
        DcmDest->A11 = cz * cx - sy * sx * sz;
        DcmDest->A12 = cz * sx + sy * cx * sz;
        DcmDest->A20 = sy;
        DcmDest->A21 = -cy * sx;
        DcmDest->A22 = cy * cx;
    }
    break;
    default:
        sci_printf("error\n");
        break;
    }
}

//
// brief  : 方向余弦矩阵乘法
//
void __YHDcmXDcm(const __YHDcm_t *Dcm1, const __YHDcm_t *Dcm2, __YHDcm_t *DcmDest)
{
    uint8_tt i, j, k;

    __YHDcm_t ret = __YHDcmCrtByZro();
    UFOR(i, 0, 3)  UFOR(j, 0, 3)  UFOR(k, 0, 3)
    {
        ((__YHD_t(*)[3]) & ret)[i][j] += ((const __YHD_t(*)[3])Dcm1)[i][k] * ((const __YHD_t(*)[3])Dcm2)[k][j];
    }
    *DcmDest = ret;
}

//
// brief  : 岁差矩阵
//
void __YHPrecession(__YHD_t TT_pr, __YHDcm_t *pr_dcm)
{
    __YHD_t d1 = (2306.21810 + (0.301880 + 0.017998 * TT_pr) * TT_pr) * TT_pr * SEC2RAD;
    __YHD_t d2 = (2004.31090 + (-0.426650 - 0.041833 * TT_pr) * TT_pr) * TT_pr * SEC2RAD;
    __YHD_t d3 = (2306.21810 + (1.094680 + 0.018203 * TT_pr) * TT_pr) * TT_pr * SEC2RAD;
    __YHEuler_t eul = { -d1, d2, -d3, EUL_SQE_ZYZ };
    __YHEulToDcm(&eul, pr_dcm);
}

//
// brief  : 章动矩阵
//
void __YHNutation(__YHTime_t timestamp, __YHD_t TT_pr, __YHD_t *delta_u, __YHDcm_t *nr_dcm)
{
    uint8_tt j;

    static __YHD_t A[2][21] = {
       {0,-171996.0,-13187.0,-2274.0,2062.0,1426.0,712.0,-517.0,-386.0,-301.0,217.0,-158.0,129.0,123.0,63.0,63.0,-59.0,-58.0,-51.0,48.0,46.0},
       {0,-174.2,-1.6,-0.2,0.2,-3.4,0.1,1.2,-0.4,0.0,-0.5,0,0.1,0,0.1,0,0,-0.1,0,0,0} };
    static __YHD_t B[2][21] = {
        {0,92025.0,5736.0,977.0,-895.0,54.0,-7.0,224.0,200.0,129.0,-95.0,-1.0,70.0,-53.0,-33.0,-2.0,26.0,32.0,27.0,1.0,-24.0},
        {0,8.9,-3.1,-0.5,0.5,-0.1,0,-0.6,0,-0.1,0.3,0,0,0,0,0,0,0,0,0,0} };
    static __YHD_t k[21][6] = { {0,0,0,0,0,0},{0,0,0,0,0,1},{0,0,0,2,-2,2},{0,0,0,2,0,2},{0,0,0,0,0,2},{0,0,1,0,0,0},{0,1,0,0,0,0},{0,0,1,2,-2,2},{0,0,0,2,0,1},{0,1,0,2,0,2},{0,0,-1,2,-2,2},{0,1,0,0,-2,0},{0,0,0,2,-2,1},{0,-1,0,2,0,2},{0,1,0,0,0,1},{0,0,0,0,2,0},{0,-1,0,2,2,2},{0,-1,0,0,0,1},{0,1,0,2,0,1},{0,2,0,0,-2,0},{0,-2,0,2,0,1} };

    __YHD_t a[6] = { 0,
     134.96298139 + (477198.8673981 + 31.310 * SEC2DEG * TT_pr) * TT_pr,                    //月亮的平近点角
     357.5277230 + (35999.05034 - 0.577 * SEC2DEG * TT_pr) * TT_pr,                         //太阳的平近点角
     93.27191028 + (483202.017538 - 13.257 * SEC2DEG * TT_pr) * TT_pr,                      //太阳到月亮的平角距
     297.8503630 + (445267.11148 - 6.891 * SEC2DEG * TT_pr) * TT_pr,                        //月亮的升交点平黄经
     125.0445220 + (-1934.13626 + 7.455 * SEC2DEG * TT_pr) * TT_pr                          //月亮的平黄经
    };

    __YHD_t hcjj = 23.4392911111111 - 0.0130041666 * TT_pr;

    __YHD_t delta_p = 0;
    __YHD_t delta_h = 0;

    UFOR(j, 1, 21)
    {
        __YHD_t ka = RAD(k[j][1] * a[1] + k[j][2] * a[2] + k[j][3] * a[3] + k[j][4] * a[4] + k[j][5] * a[5]);
        delta_p = delta_p + (A[0][j] * 0.0001 + A[1][j] * TT_pr * 0.0001) * sin(ka);
        delta_h = delta_h + (B[0][j] * 0.0001 + B[1][j] * TT_pr * 0.0001) * cos(ka);
    }

    __YHD_t delta_sita = delta_p * sin(RAD(hcjj)) * SEC2RAD;
    *delta_u = delta_p * cos(RAD(hcjj)) * SEC2RAD;
    delta_h = delta_h * SEC2RAD;
    __YHEuler_t eul = { -*delta_u, delta_sita, -delta_h, EUL_SQE_ZYX };
    __YHEulToDcm(&eul, nr_dcm);
}

//
// brief  : 自转矩阵
//
void __YHRotation(__YHD_t ut1_er, __YHD_t delta_u, __YHDcm_t *ro_dcm)
{
    __YHD_t sg = ((18.69737460 + 879000.05133670 * ut1_er) +
                  ((0.093104 - 0.0000062 * ut1_er) * ut1_er * ut1_er) * SEC2DEG) * 15.0;
    sg = __YHRAD_2PI(RAD(sg) + delta_u);
    __YHDcm_t rzsg = __YHDcmCrtByRZ(sg);
    *ro_dcm = rzsg;
}

//
// brief  : 极移矩阵
//
void __YHPoleWander(__YHD_t X, __YHD_t Y, __YHDcm_t *po_dcm)
{
    __YHEuler_t eul = { -Y, -X, 0, EUL_SQE_XYZ };
    __YHEulToDcm(&eul, po_dcm);
}

//
// brief  : 惯性系到地固系方向余弦矩阵
// param  : Time UTC时间戳（1970-1-1 0:0:0起的秒数）， A_if 惯性系转地固系3*3矩阵
// 昆仑起始时间是 2009-1-1 0:0:0起的秒数, 传入的时间需要 加上    1970-1-1 0:0:0起的秒数 - 2009-1-1 0:0:0起的秒数 之间的整秒数
void __YHInlToFixDcm(double Time, double A_if[3][3])
{
    __YHD_t TT_pr = TS2CEN(TAI2TT(Time));
    __YHD_t ut1_er = TS2CEN(Time /*+ eop.UT1_UTC*/);
    __YHD_t dtu = 0;

    __YHDcm_t DcmPre = __YHDcmCrtByIdt();
    __YHDcm_t DcmNuta = __YHDcmCrtByIdt();
    __YHDcm_t DcmRota = __YHDcmCrtByIdt();
    __YHDcm_t DcmPole = __YHDcmCrtByIdt();

    __YHPrecession(TT_pr, &DcmPre);
    __YHNutation(Time, TT_pr, &dtu, &DcmNuta);
    __YHRotation(ut1_er, dtu, &DcmRota);
    //__YHPoleWander(eop.X, eop.Y, &DcmPole);

    __YHDcm_t *Aif = (__YHDcm_t *)A_if;
    __YHDcmXDcm(&DcmPole, &DcmRota, Aif);
    __YHDcmXDcm(Aif, &DcmNuta, Aif);
    __YHDcmXDcm(Aif, &DcmPre, Aif);
}

//用例：
//int main()
//{
//    __YHTime_t t = 1750261826;
//    double Aif[3][3] = { 0 };
//    __YHInlToFixDcm(t, Aif);
//
//    return 0;
//}

