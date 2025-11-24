/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrMacro.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：宏定义
 * 修改
 */
#ifndef MRMACRO_H_
#define MRMACRO_H_
#include <stdio.h>

// #define BIG_ENDIAN
// #define LITTLE_ENDIAN

#define M_TRUE         (1)
#define M_FALSE        (0)

#define SINGLE_MINI     (1.0e-15)
#define DBL_MINI        (1.0e-30)
#define PI              (3.1415926536)
#define DEG2RAD         (PI/180.0)       
#define RAD2DEG         (180.0/PI)
#define LIMIT_SEC_RADIO  (10.0)


#define MRDR_MODE_NONE              (0)     /* 无控模式 */
#define MRDR_MODE_KEEP              (1)     /* 保持模式 */
#define MRDR_MODE_EXPAND            (2)     /* 天线展开 */
#define MRDR_MODE_PACK              (3)     /* 天线收拢 */
#define MRDR_MODE_ZERO              (4)     /* 回零模式 */
#define MRDR_MODE_PROTRACK          (5)     /* 程控跟踪 */
#define MRDR_MODE_AUTOTRACK         (6)     /* 自主跟踪 */

#define ENG_MODE_STANDBY            (0)     /* 电机的待机模式 */
#define ENG_MODE_SPEED              (1)     /* 电机的速度模式 */
#define ENG_MODE_KEEP               (2)     /* 电机的保持模式 */

#define ENG_DIR_POS                 (0)     /* 电机正转向 */
#define ENG_DIR_NEG                 (1)     /* 电机负转向 */

#define PER_SEC                     (0.1)   /* 每周期的时间 */
#define TICK2SEC(ticks)     (ticks * PER_SEC)
#define SEC2TICK(sec)       (sec / PER_SEC)
#define QUEUE_MAX_SIZE      (20)            /* 遥控队列最大长度 */

#define TC_CCSDS_APID       (0x0280)
#define TM_CCSDS_APID       (0x0280)        // 0x0680

#define REALTIME_TM_APID    (0x0280)        // 实时遥测的APID (0x0680) (0x02D5) // changed by liubofei
#define REQUEST_TM_APID     (0x0280)        // 请求遥测的APID (0x0681) (0x02D6)// changed by liubofei

#define TCCMD_NORMAL        (0x0)           /* 接收正常，执行正常 */
#define TCCMD_REC_ERR       (0xa0)          /* 接收错误 */
#define TCCMD_NONE_EXEC     (0x0a)          /* 接收正常，不执行 */

//#define SIM_OPEN
//#define LOG_OPEN
#define PRINT_OPEN

#if defined(PRINT_OPEN)
    #define printf_log(...)     do {fprintf(LOG, "GNC_LOG: "__VA_ARGS__); sci_printf("GNC_LOG: "__VA_ARGS__);} while(0)
    #define printf_term(...)     sci_printf("GNC_ERR: "__VA_ARGS__)
#else
    #define printf_log(...)
    #define printf_term(...)
#endif


#endif
