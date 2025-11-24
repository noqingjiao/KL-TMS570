/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrMath.c
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：数学运算
 * 修改: liubofei
 */

#include <math.h>
#include "MrType.h"
#include "MrMacro.h"
#include "MrMath.h"
#include "sci_printf.h"
#include "HL_sys_vim.h"

// 定义地球引力常数 (m^3/s^2)  liubofei
#define MU 3.986004418000000e+14L

/* 2字节数组赋值uint16数据 */
uint16_tt Byte2EqualUint16(uint8_tt addr[2])
{
    uint16_tt result = 0;
    
    result =  ((uint16_tt)addr[0] << 8) + (uint16_tt)addr[1];
       
    return result;
}

/* uint16赋值2字节数组 */
void Uint16EqualByte2(uint16_tt data, uint8_tt addr[2])
{
    uint32_tt i = 0;
    
    for (i = 0; i < 2; i++) {
        addr[i] = (uint8_tt)((data >> ((1 - i) * 8)) & 0xff);
    }
}

/* 2字节数组赋值int16数据 */
int16_tt Byte2EqualInt16(uint8_tt addr[2])
{
    int16_tt result = 0;
    
    result =  ((int16_tt)addr[0] << 8) + (int16_tt)addr[1];
       
    return result;
}

/* int16赋值2字节数组 */
void Int16EqualByte2(int16_tt data, uint8_tt addr[2])
{
    uint32_tt i = 0;
    
    for (i = 0; i < 2; i++) {
        addr[i] = (uint8_tt)((data >> ((1 - i) * 8)) & 0xff);
    }
}

/* 4字节数组赋值uint32数据 */
uint32_tt Byte4EqualUint32(uint8_tt addr[4])
{
    uint32_tt result = 0;
    
    result = ((uint32_tt)addr[0] << 24) + (uint32_tt)(addr[1] << 16) + 
             ((uint32_tt)addr[2] << 8) + (uint32_tt)addr[3];

    return result;
}

/* uint32数据赋值4字节数组 */
void Uint32EqualByte4(uint32_tt data, uint8_tt addr[4])
{
    uint32_tt i = 0;
    
    for (i = 0; i < 4; i++) {
        addr[i] = (uint8_tt)((data >> ((3 - i) * 8)) & 0xff);
    }
}

/* 8字节数组赋值uint64数据 */
uint64_tt Byte8EqualUint64(uint8_tt addr[8])
{
    uint32_tt i = 0;
    uint64_tt result = 0;
    
    for (i = 0; i < 8; i++) {
        result = result + ((uint64_tt)addr[i] << (7 - i) * 8);
    }

    return result;
}

/* uint64数据赋值8字节数组 */
void Uint64EqualByte8(uint64_tt data, uint8_tt addr[8])
{
    uint32_tt i = 0;
    
    for (i = 0; i < 8; i++) {
        addr[i] = (uint8_tt)((data >> ((7 - i) * 8)) & 0xff);
    }
}

/* 数组内存拷贝至单精度 */
float Byte4CopySingle(uint8_tt *addr)
{
    float result = 0.0;
    uint32_tt *pValue = (void *)0;

    pValue   = (uint32_tt *)(&result);
    *pValue  = Byte4EqualUint32(addr);

    return result;  
}

/* 单精度内存拷贝至数组 */
void SingleCopyByte4(const float *single, uint8_tt *addr)
{
    uint32_tt *pValue = (void *)0;

    pValue   = (uint32_tt *)(single);
    Uint32EqualByte4(*pValue, addr);
}

/* 数组内存拷贝至双精度 */
double Byte8CopyDbl(uint8_tt *addr)
{
    double result = 0.0;
    uint64_tt *pValue = (void *)0;

    pValue  = (uint64_tt *)(&result);
    *pValue = Byte8EqualUint64(addr);
    // *pValue = Uint64Sort(*pValue);

    return result;
}

/* 双精度内存拷贝至数组 */
void DblCopyByte8(const double *dbl, uint8_tt *addr)
{
    uint64_tt *pValue = (void *)0;

    pValue  = (uint64_tt *)(dbl);
    // sort    = Uint64Sort(*pValue);
    Uint64EqualByte8(*pValue, addr);
}

/**
 * 函数名：ModuleVec
 * 功能：向量求模
 * 输入：首地址，长度
 * 输出：模
 * 备注：
 */
double ModuleVec(const double *pvec, uint32_tt len)
{
    uint32_tt i = 0;    
    double result = 0.0;
    
    for (i = 0; i < len; i++) {
        result = pvec[i] * pvec[i] + result;
    }
    result = sqrt(result);
    
    return result;
}

/**
 * 功能：double数据取符号位
 * 输入：数据
 * 输出：符号位
 * 备注：大于0取1，等于0取0，小于0取-1
 */
double DblSign(double data)
{   
    double result = 0;
    
    if (DblEqual(data, 0.0, DBL_MINI) == M_TRUE) {
        result = 0.0;
    }
    else if (data > 0.0) {
        result = 1.0;
    } else {
        result = -1.0;
    }

    return result;
}

/**
 * 功能：双精度的浮点数等于判断
 * 输入：
 * 输出：
 * 备注：
 */
bool_tt DblEqual(double val1, double val2, double gate)
{
    return (fabs(val1-val2) < fabs(gate));
}

/*
 * 功能：判断浮点数是否是无效值
 * 输入：
 * 输出：
 * 备注：符合无效值返回M_TRUE，否则返回M_FALSE
 */
bool_tt SingleIsNaN(uint8_tt *ptr)
{
    bool_tt result = M_FALSE;
    
// #if defined(BIG_ENDIAN)    
//     result = (((ptr[0] & 0x7f) == 0x7f) && (ptr[1] > 0x80));
// #elif defined(LITTLE_ENDIAN)
//     result = (((ptr[3] & 0x7f) == 0x7f) && (ptr[2] > 0x80));
// #else
//     printf_term("SingleIsNaN() is err!!!\n");
// #endif

    result = (((ptr[0] & 0x7f) == 0x7f) && (ptr[1] > 0x80));

    return result;
}

/**
 * 功能：判断浮点数是否是无穷值
 * 输入：
 * 输出：
 * 备注：符合无效值返回M_TRUE，否则返回M_FALSE
 */
bool_tt SingleIsInf(uint8_tt *ptr)
{
    bool_tt result = M_FALSE;

// #if defined(BIG_ENDIAN)
//     result = (((ptr[0] & 0x7f) == 0x7f) && (ptr[1] == 0x80));
// #elif defined(LITTLE_ENDIAN)
//     result = (((ptr[3] & 0x7f) == 0x7f) && (ptr[2] == 0x80));
// #else
//     printf_term("SingleIsInf() is err!!!\n");
// #endif

    result = (((ptr[0] & 0x7f) == 0x7f) && (ptr[1] == 0x80));
    
    return result;
}

/**
 * 功能：判断单精度浮点数是否正常
 * 输入：
 * 输出：
 * 备注：正常返回M_TRUE，否则返回M_FALSE
 */
bool_tt SingleIsNor(uint8_tt *ptr)
{
    bool_tt result = M_FALSE;

// #if defined(BIG_ENDIAN)
//     result = (((ptr[0] & 0x7f) != 0x7f) || ((ptr[1] & 0x80) != 0x80));
// #elif defined(LITTLE_ENDIAN)
//     result = (((ptr[3] & 0x7f) != 0x7f) || ((ptr[2] & 0x80) != 0x80));
// #else
//     printf_term("SingleIsNor() is err!!!\n");
// #endif 

    result = (((ptr[0] & 0x7f) != 0x7f) || ((ptr[1] & 0x80) != 0x80));

    return result;
}

/**
 * 功能：判断n个浮点数是否正常
 * 输入：
 * 输出：
 * 备注：正常返回M_TRUE，否则返回M_FALSE
 */
bool_tt SingleArrIsNor(uint8_tt *ptr, uint32_tt n)
{
    uint32_tt i = 0;
    
    for (i = 0; i < n; i++) {
        if (SingleIsNor(ptr+4*i) == M_FALSE) {
            return M_FALSE;
        }
    }

    return M_TRUE;
}

/**
 * 功能：判断双精度浮点数是否正常
 * 输入：
 * 输出：
 * 备注：B63符号位，B62~B52指数位，B51~B0尾数部分
 * 备注：正常返回M_TRUE_MR，异常返回M_FALSE_MR
 */
bool_tt DblIsNor(uint8_tt *ptr)
{
    uint16_tt tmp = 0;

// #if defined(BIG_ENDIAN)   
//     tmp = ((uint16_tt)ptr[0] << 8) + (uint16_tt)ptr[1];      //取出指数位
// #elif defined(LITTLE_ENDIAN) 
//     tmp = ((uint16_tt)ptr[7] << 8) + (uint16_tt)ptr[6];
// #else
//     printf_term("DblIsNor() is err!!!\n");
// #endif

    tmp = ((uint16_tt)ptr[0] << 8) + (uint16_tt)ptr[1];      //取出指数位

    if ((tmp & 0x7ff0) == 0x7ff0) {      //表示是NaN或Inf
        return M_FALSE;
    }

    return M_TRUE;
}

/**
 * 功能：判断n个双精度浮点数是否正常
 * 输入：
 * 输出：
 * 备注：正常返回M_TRUE，否则返回M_FALSE
 */
bool_tt DblArrIsNor(uint8_tt *ptr, uint32_tt n)
{
    uint32_tt i = 0;
    
    for (i = 0; i < n; i++) {
        if (DblIsNor(ptr+8*i) == M_FALSE) {
            return M_FALSE;
        }
    }

    return M_TRUE;
}

/* 单精度浮点数等于零判断 */
bool_tt SingleIsZero(uint8_tt *addr)
{
    if((addr[0] == 0) && (addr[1] == 0) && 
       (addr[2] == 0) && (addr[3] == 0)){
        return M_TRUE;
    } else {
        return M_FALSE;
    }
}

/* n个单精度浮点数等于零 */
bool_tt SingleArrIsZero(uint8_tt *addr, uint32_tt n)
{
	uint32_tt i = 0;
    
    for (i = 0; i < n; i++) {
        if (SingleIsZero(addr+4*i) == M_FALSE) {
            return M_FALSE;
        }
    }
    
    return M_TRUE;
}

/* 双精度浮点数等于零判断 */
bool_tt DblIsZero(uint8_tt *addr)
{
    if((addr[0] == 0) && (addr[1] == 0) && 
       (addr[2] == 0) && (addr[3] == 0) && 
       (addr[4] == 0) && (addr[5] == 0) &&
       (addr[6] == 0) && (addr[7] == 0)) {
        return M_TRUE;
    } else {
        return M_FALSE;
    }
}

/* n个双精度浮点数等于零 */
bool_tt DblArrIsZero(uint8_tt *addr, uint32_tt n)
{
	uint32_tt i = 0;
    
    for (i = 0; i < n; i++) {
        if (DblIsZero(addr+8*i) == M_FALSE) {
            return M_FALSE;
        }
    }
    
    return M_TRUE;
}

/**
 * 功能：四元数乘以四元数
 * 输入：四元数
 * 输出：四元数
 * 备注：
 */
TypeQuat QuatMulQuat(TypeQuat quat1, TypeQuat quat2)
{
    TypeQuat result = {1.0, {0.0, 0.0, 0.0}};

    result.W = quat1.W * quat2.W - quat1.Vec[0] * quat2.Vec[0] - quat1.Vec[1] * quat2.Vec[1] - quat1.Vec[2] * quat2.Vec[2];
    result.Vec[0] = quat1.W * quat2.Vec[0] + quat1.Vec[0] * quat2.W + quat1.Vec[1] * quat2.Vec[2] - quat1.Vec[2] * quat2.Vec[1];
    result.Vec[1] = quat1.W * quat2.Vec[1] - quat1.Vec[0] * quat2.Vec[2] + quat1.Vec[1] * quat2.W + quat1.Vec[2] * quat2.Vec[0];
    result.Vec[2] = quat1.W * quat2.Vec[2] + quat1.Vec[0] * quat2.Vec[1] - quat1.Vec[1] * quat2.Vec[0] + quat1.Vec[2] * quat2.W;
    result = QuatNormal(result);
    
    return result;
}

/**
 * 功能：四元数转余弦矩阵
 * 输入：四元数
 * 输出：余弦矩阵
 * 备注：
 */
void QuatConvMatrix(TypeQuat quat, double mat[3][3])
{
    double ww = 0.0, wx = 0.0, wy = 0.0, wz = 0.0;
    double xx = 0.0, xy = 0.0, xz = 0.0, yy = 0.0;
    double yz = 0.0, zz = 0.0;
    
    ww = quat.W * quat.W;
    wx = quat.W * quat.Vec[0];
    wy = quat.W * quat.Vec[1];
    wz = quat.W * quat.Vec[2];
    xx = quat.Vec[0] * quat.Vec[0];
    xy = quat.Vec[0] * quat.Vec[1];
    xz = quat.Vec[0] * quat.Vec[2];
    yy = quat.Vec[1] * quat.Vec[1];
    yz = quat.Vec[1] * quat.Vec[2];
    zz = quat.Vec[2] * quat.Vec[2];

    mat[0][0] = ww + xx - yy - zz;
    mat[0][1] = 2.0 * (xy + wz);
    mat[0][2] = 2.0 * (xz - wy);
    mat[1][0] = 2.0 * (xy - wz);
    mat[1][1] = ww - xx + yy - zz;
    mat[1][2] = 2.0 * (yz + wx);
    mat[2][0] = 2.0 * (xz + wy);
    mat[2][1] = 2.0 * (yz - wx);
    mat[2][2] = ww - xx - yy + zz;
}

/**
 * 功能：余弦矩阵转四元数
 * 输入：余弦矩阵
 * 输出：四元数
 * 备注：
 */
TypeQuat matrixConvQuat(const double mat[3][3])
{   
    double q0 = 0.0, q1 = 0.0, q2 = 0.0, q3 = 0.0;
    TypeQuat result = {1.0, {0.0, 0.0, 0.0}};
    
    q0 = 0.5 * sqrt(1.0 + mat[0][0] + mat[1][1] + mat[2][2]);
    q1 = 0.5 * sqrt(1.0 + mat[0][0] - mat[1][1] - mat[2][2]) * DblSign(mat[1][2] - mat[2][1]);
    q2 = 0.5 * sqrt(1.0 - mat[0][0] + mat[1][1] - mat[2][2]) * DblSign(mat[2][0] - mat[0][2]);
    q3 = 0.5 * sqrt(1.0 - mat[0][0] - mat[1][1] + mat[2][2]) * DblSign(mat[0][1] - mat[1][0]);

    result.W = q0;
    result.Vec[0] = q1;
    result.Vec[1] = q2;
    result.Vec[2] = q3;
    result = QuatNormal(result);

    return result;
}

/**
 * 功能：四元数归一化
 * 输入：四元数
 * 输出：归一化后的四元数
 * 备注：
 */
TypeQuat QuatNormal(TypeQuat quat)
{
    double total = 0.0;
    TypeQuat result = {1.0, {0.0, 0.0, 0.0}};
    
    total = sqrt(quat.W * quat.W + quat.Vec[0] * quat.Vec[0] + quat.Vec[1] * quat.Vec[1] + quat.Vec[2] * quat.Vec[2]);
    
    if (DblEqual(total, 0.0, DBL_MINI) == M_FALSE) {
        if (quat.W < 0.0) {        
            total         = -1.0 * total;
            result.W = quat.W / total;
            result.Vec[0] = quat.Vec[0] / total;
            result.Vec[1] = quat.Vec[1] / total;
            result.Vec[2] = quat.Vec[2] / total;                	        	
        } else {
            result.W = quat.W / total;
            result.Vec[0] = quat.Vec[0] / total;
            result.Vec[1] = quat.Vec[1] / total;
            result.Vec[2] = quat.Vec[2] / total;            	        	
        }           	 
    } else {
        result.W = 1.0;
        result.Vec[0] = 0.0;
        result.Vec[1] = 0.0;        
        result.Vec[2] = 0.0;               
    }  

    return result;
}

/**
 * 功能：向量归一化
 * 输入：向量
 * 输出：归一化后的向量
 * 备注：
 */
void VecNormal(double *pvec, uint32_tt len)
{
    double modvec = 0.0;
    uint32_tt i = 0;

    modvec = ModuleVec(pvec, len);
    if (DblEqual(modvec, 0.0, DBL_MINI) == M_FALSE) {
        for (i = 0; i < len; i++) {
            pvec[i] = pvec[i] / modvec;
        }
    }
}

/**
 * 功能：3x3矩阵乘以3维向量
 * 输入：矩阵，向量
 * 输出：向量
 * 备注：
 */
void Matrix33MulVec3(double mat[3][3],  double vec[3], double out[3])
{
    uint32_tt i = 0, j = 0;

    for (i = 0; i < 3; i++) {
        out[i] = 0.0;
        for (j = 0; j < 3; j++) {
            out[i] =  mat[i][j] * vec[j] + out[i];
        }
    }  
}

/**
 * 功能：数据转换预设的范围
 * 输入：下限值，上限值
 * 输出：
 * 备注：
 */
double MainRange(double data, double downdata, double updata)
{
    double result = 0.0, min = 0.0, max = 0.0, sub = 0.0;
    int32_tt total = 0;

   if (downdata > updata) {
        max = downdata;
        min = updata;        	
    } else {
        max = updata;
        min = downdata;    	
    }
    sub = max - min;
    if (DblEqual(sub, 0.0, DBL_MINI) == M_FALSE) {
        if ((data >= min) && (data < max)) {
            result = data;
        } else if (data >= max) {
            total = (int32_tt)((data - min)/sub);                       
            result = data - (double)total * sub;           	 
            if (result == max) {
                result = result -(max - min);    //下限值包含，上限值不包含
            }                          
        } else {
            total = (int32_tt)((data - max)/sub);                                
            result = data - (double)total * sub;                                  
            if (result == max) {
                result = result -(max - min);                       	
            }	                                  
        }
    } else {
        result = min;
    }
    
    return result;
}

/*
 * 功能： 3维向量限幅
 * 输入：限幅阈值
 * 输出：
 * 备注
 */
void Vec3LimitRange(double vec[3], double min, double max)
{
    uint32_tt i = 0;

    for (i = 0; i < 3; i++) {
        if (vec[i] < min) {
            vec[i] = min;
        } else if (vec[i] > max) {
            vec[i] = max;
        } else {
            ;
        }
    }
}

/*
 * 功能： 数据限幅
 * 输入：限幅阈值
 * 输出：
 * 备注
 */
double DblLimitRange(double data, double min, double max)
{
    double result = 0.0;

    if (data < min) {
        result = min;
    } else if (data > max){
        result = max;
    } else {
        result = data;
    }
    
    return result;
}

/*
 * 功能： 数据限幅, 程控，自跟
 *
 */
double DblLimitRange_Track(double data, double data_last, double min, double max)
{
    double result = 0.0;

    if (data < min) {
        result = data_last;
    } else if (data > max){
        result = data_last;
    } else {
        result = data;
    }

    return result;
}

// 函数：  把传入的 【轨道六根数】 转化为 【 状态矢量 [惯性系下的本星位置速度矢量R0_sat和V0_sat]】
// [liubofei]
//StateVector orb2rv(OrbitElements orbit)
void orb2rv(OrbitElements orbit, double R0_sat[3], double V0_sat[3])
{
       uint8_t j = 0;

//    StateVector rv;
//    double t_1=0.0, t_2=0.0, t_3=0.0,t_4=0.0, t_5=0.0,
    double R0_sat_t1=0.0, R0_sat_t2=0.0;
    double a=0.0, e=0.0, i=0.0, OMG=0.0, w=0.0, f=0.0, u=0.0, p=0.0, r0=0.0, v_factor=0.0;
    double sp_x = 0.0,  sp_y=0.0, sp_z=0.0, sq_x = 0.0, sq_y = 0.0, sq_z = 0.0;
//    double R0_sat_temp[3];
/*
    vimDisableInterrupt(0);
    vimDisableInterrupt(1);
    vimDisableInterrupt(2);
    vimDisableInterrupt(3);
    vimDisableInterrupt(9);
*/
    // 轨道元素结构体【轨道六根数】//liubofei
    a = orbit.a;     // 半长轴 (m)
    e = orbit.e;     // 偏心率
    i = orbit.i;     // 轨道倾角 (rad)
    OMG = orbit.OMG;   // 升交点赤经 (rad)
    w = orbit.w;     // 近地点幅角 (rad)
    f = orbit.f;     // 真近点角 (rad)

    // 计算中间变量
    u = w + f;
    p = a * (1.0 - e * e);
    r0 = p / (1.0 + e * cos(f));

    // 计算速度因子
    v_factor = sqrt(MU / p);


////////////////////////////////////////////////////////////////////////
#if 0
    t_1 = cos(u); // sin(u), cos(u) 有问题
    t_2 = cos(OMG);

    t_3 = sin(u);
    t_4 = cos(i);
    t_5 = sin(OMG);

    sci_printf("[%e] [%e]\r\n", cos(u), cos(OMG));
#endif
    R0_sat_t1 = cos(u) * cos(OMG) - sin(u) * cos(i) * sin(OMG);
    R0_sat_t2 = cos(u) * sin(OMG) + sin(u) * cos(i) * cos(OMG);
////////////////////////////////////////////////////////////////////////

    // 计算位置矢量
    R0_sat[0] = r0 * R0_sat_t1; //(cos(u) * cos(OMG) - sin(u) * cos(i) * sin(OMG));
    R0_sat[1] = r0 * R0_sat_t2; //(cosf(u) * sinf(OMG) + sinf(u) * cosf(i) * cosf(OMG));
    R0_sat[2] = r0 * sin(u) * sin(i);

//    for(j = 0; j < 3; j++)
//        sci_printf("R0_sat[%d]: %f \r\n", j, R0_sat[j]);

    // 计算轨道坐标系基向量 (sp, sq)
    sp_x = cos(w) * cos(OMG) - sin(w) * sin(OMG) * cos(i);
    sp_y = cos(w) * sin(OMG) + sin(w) * cos(OMG) * cos(i);
    sp_z = sin(w) * sin(i);

    sq_x = -sin(w) * cos(OMG) - cos(w) * sin(OMG) * cos(i);
    sq_y = -sin(w) * sin(OMG) + cos(w) * cos(OMG) * cos(i);
    sq_z = cos(w) * sin(i);

    // 计算速度矢量
    V0_sat[0] = v_factor * (-sin(f) * sp_x + (e + cos(f)) * sq_x);
    V0_sat[1] = v_factor * (-sin(f) * sp_y + (e + cos(f)) * sq_y);
    V0_sat[2] = v_factor * (-sin(f) * sp_z + (e + cos(f)) * sq_z);

//    R0_sat={rv.x, rv.y, rv.z};
//    V0_sat={rv.vx, rv.vy, rv.vz};

//    return rv;
/*
    vimEnableInterrupt(0, SYS_FIQ);
    vimEnableInterrupt(1, SYS_FIQ);
    vimEnableInterrupt(2, SYS_IRQ);
    vimEnableInterrupt(3, SYS_IRQ);
    vimEnableInterrupt(9, SYS_IRQ);
*/
}

// 转置矩阵 [liubofei]
// 可以用于 Ai2e -> Ae2i 的转换 , 传入参数[Aif] -> Ae2i
void MatrixTranspose(double A[3][3], double B[3][3])
{
    uint8_tt i, j;

    for (i = 0; i < 3; i++)
    {
        for ( j = 0; j < 3; j++)
        {
            B[j][i] = A[i][j]; // 行列互换
        }
    }
}
