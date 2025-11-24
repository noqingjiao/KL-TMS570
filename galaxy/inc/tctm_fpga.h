#ifndef TCTM_FPGA_H
#define TCTM_FPGA_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "MrGlobal.h"

//#define OS_PACK           __attribute__ ((packed))
#define MCU_TM_DATA_LEN     76
#define FPGA_TM_DATA_LEN    49 //46  添加时间 //49 MCU复位计数

#define PACK_HDR            0xEB90
#define TM_APID             0x285

#define PACK_HDR_LEN        2
#define EPDU_HDR_LEN        6 //apid + data_cnt
#define DATA_LEN            (MCU_TM_DATA_LEN - (PACK_HDR_LEN + EPDU_HDR_LEN + 2 + 1)) // 76-(2+6+2+1) //packet header + epdu header + crc + 1
#define TM_CMD              0x909A
#define COMPANY_ID          0x02
#define PRODUCT_ID          0x0001

#define MCU_SF_VER          0x0A  // 4bit -> dec  10 -> 1.0 // 0x01 -> dec  1 -> 0.1

#define SWAP32(v) (( ((v) & 0xFF000000) >> 24 ) | \
                  ( ((v) & 0x00FF0000) >> 8  ) | \
                  ( ((v) & 0x0000FF00) << 8  ) | \
                  ( ((v) & 0x000000FF) << 24 ))

#define SWAP16(v) ((((v) & 0xFF00) >> 8) | (((v) & 0x00FF) << 8))

#if 0
typedef struct {
    uint16_t PacketHeader;              //帧头        // 2 bytes

    union
    {
        uint16_t All; //0x0280
        struct
        {
            uint16_t Resv00 :3;          // b15 ~ 13  //hight
            uint16_t Typeid :1;         // b12 类型标识
            uint16_t Subid  :1;         // b11 副导头标识
            uint16_t Apid  :11;         // b10 ~ b0 应用过程标识 //low
        }Bits;
    }Apid; //2 bytes

    union
    {
        uint16_t All; //0x0280
        struct
        {
            uint16_t Flag   :2;         // b15 -14 分组标志
            uint16_t Count  :14;        // b13 ~ b0 源包序列计数
        }Bits;
    }PacketSequenceCount; //2 bytes

    uint16_t DataLen;                   // 数据域长度 包数据（不含校验）长度减1  // 2 bytes

    uint16_t Cmd;                       //指令码                        // 2 bytes

    uint8_t CompanyId;                  //厂家标识 02H：银河               // 1 bytes

    union
    {
        uint16_t All;
        struct
        {
            uint16_t Id      :12;       // b15 - b4 产品ID参数
            uint16_t Resv00  :4;        // b3 ~ b0
        }Bits;
    }ProductId; //2 bytes

    union
    {
        uint8_t All;
        struct
        {
            uint8_t Mcu   :4;       // b15 - b8  MCU
            uint8_t Fpga  :4;       // b7 ~ b0   FPGA
        }Bits;
    }SoftVer; //1 bytes

    uint16_t FaiMaxLimit;               // 方位轴上限角度 Y            // 2 bytes
    uint16_t ThetaMaxLimit;             // 俯仰轴上限角度 X            // 2 bytes
    uint16_t FaiMinLimit;               // 方位轴下限角度 Y            // 2 bytes
    uint16_t ThetaMinLimit;             // 俯仰轴下限角度 X            // 2 bytes

    uint16_t FaiZero;                   // 方位轴零位角度 Y            // 2 bytes
    uint16_t ThetaZero;                 // 俯仰轴零位角度 X            // 2 bytes

    uint16_t FaiMaxSpeed;               // 方位轴最大转动速度 Y          // 2 bytes
    uint16_t ThetaMaxSpeed;             // 俯仰轴最大转动速度 X          // 2 bytes  ---------------- 30 bytes

    uint32_t QVTimeS;                   // QV角度对应时间-秒           // 4 bytes
    uint32_t QVTimeU;                   // QV角度对应时间-微秒          // 4 bytes

    uint8_t CanErrCnt_Rx;               // 接收错误CAN指令循环计数 , 预留   // 1 byte

    uint8_t UartCnt_Tx;                 // 发射控制器422帧计数          // 1 bytes
    uint8_t UartCnt_Rx;                 // 接收控制器422帧计数          // 1 bytes
    uint8_t AsyncUartCnt_Rx;            // 综合电子异步422接收帧计数       // 1 bytes

    uint8_t CtlCmd_Rx;                  // 控制器单签指令接收状态    00H:指令接收执行正确 // 1 bytes

    uint8_t LastCtlCmdNum;              // 控制器最后一条指令编号      // 1 bytes

    uint8_t CtlErrCnt_Rx;               // 控制器接收错误指令计数      // 1 bytes  ------------- 45 bytes

    union
    {
        uint8_t All;
        struct
        {
            uint8_t QV_EN    :2;        // QV驱动准禁状态 // b7 - b6
            uint8_t QV_Mode  :3;        // QV-X工作模式  // b5 ~ b3
            uint8_t QV_State :3;        // QV-X运动状态  // b2 ~ b0
        }Bits;
    }QV_X; //1 byte


    uint16_t QV_X_Freq;                 // QV-X电机运行频率           // 2 bytes
    uint16_t QV_X_DesAngle;             // QV-X电机目标角度           // 2 bytes
    uint16_t QV_X_ActualStep;           // QV-X电机实际步数           // 2 bytes
    uint16_t QV_X_ActualAngle;          // QV-X电机实际角度           // 2 bytes

    union
    {
        uint8_t All;
        struct
        {
            uint8_t QV_EN    :2;        // QV驱动准禁状态 be same  X 电机 // 预留 // b7 - b6
            uint8_t QV_Mode  :3;        // QV-Y工作模式  // b5 ~ b3
            uint8_t QV_State :3;        // QV-Y运动状态  // b2 ~ b0
        }Bits;
    }QV_Y; //1 bytes


    uint16_t QV_Y_Freq;                 // QV-Y电机运行频率           //2 bytes
    uint16_t QV_Y_DesAngle;             // QV-Y电机目标角度           //2 bytes
    uint16_t QV_Y_ActualStep;           // QV-Y电机实际步数           //2 bytes
    uint16_t QV_Y_ActualAngle;          // QV-Y电机实际角度           //2 bytes

    union
    {
        uint8_t All;
        struct
        {
            uint8_t Emif    :4;
            uint8_t Spi     :4;
        }Bits;
    }McuInitState; //1 bytes

    uint16_t EmifUartInitState;             // Emif 总线上FPGA 的 UART 初始化状态    // 2 bytes

    uint8_t SpiCnt_Tx;                      // spi 发送指令计数           // 1 byte

    uint8_t SpiErrCnt_Rx;                   // spi 获取数据错误异常计数       // 1 byte

    uint8_t QV_Mode;                        //QV工作模式 //1 bytes //000b：天线展开模式    // 1 byte

    union
    {
        uint8_t All;
        struct
        {
            uint8_t DesFaiState :4;         // 传入目标偏航角角度状态判定
            uint8_t DesThetaState  :4;      // 传入目标俯仰角角度状态判定
        }Bits;
    }AngleState; //1 byte                   // here is ---------- 70 bytes


    int16_t CalFaiAngle;                   // 解算出的偏航角角度信息      // 2 bytes
    int16_t CalThetaAngle;                 // 解算出的俯仰角角度信息      // 2 bytes

    uint16_t crc;                           // 包主导头 （不含标识符） 和数据域单累加求和取反，取低16bit // 2 bytes
}__attribute__((packed))  TmPacket;


typedef union {
    uint8_t all[MCU_TM_DATA_LEN];
    TmPacket bits;
}__attribute__((packed)) TmPacket_Data;

#endif



typedef struct {

    uint16_t PacketHeader;  // 帧头       // 2 bytes
    uint8_t TypeId;         // 指令类型码        // 1 byte
    uint8_t DataLen;        // 数据长度     // 1 byte

    union
    {
        uint8_t All;
        struct
        {
            uint8_t A_B :1;  // Bit7：主备标识
            uint8_t resv00  :1;
            uint8_t QV_EN   :1;  // Bit5：驱动准禁状态
            uint8_t resv01  :5;  // Bit4~bit0：预留
        }Bits;
    }QV_State; //1 byte


    union
    {
        uint8_t All;
        struct
        {
            uint8_t Mode    :4;  // Bit7~bit4：X轴工作模式
            uint8_t State   :4;  // Bit3~bit0：X轴运动状态
        }Bits;
    }QV_X; //1 byte

    union
    {
        uint8_t All;
        struct
        {
            uint8_t Mode    :4;     // Bit7~bit4：X轴工作模式
            uint8_t State   :4;     // Bit3~bit0：X轴运动状态
        }Bits;
    }QV_Y; //1 byte

    uint8_t TmCnt;              // 遥测包计数        // 1 byte
    uint16_t X_ActualAngle;     // QV-X电机实际角度   // 2 bytes      ------------ 10 bytes
    uint16_t Y_ActualAngle;     // QV-Y电机实际角度   // 2 bytes
    uint8_t TcCnt;              // 遥控指令接收计数 // 1 byte
    uint8_t TcCnt_S;            // 遥控指令接收正确计数   // 1 byte
    uint8_t Temp_1;               // 温度       // 1 bytes //FPGA 是 1字节，统一一下为 1 字节
    uint8_t Temp_2;               // 温度       // 1 bytes //FPGA 是 1字节，统一一下为 1 字节
    uint8_t Temp_3;               // 温度       // 1 bytes //FPGA 是 1字节，统一一下为 1 字节

    uint16_t X_ExpectedFreq;    // X轴电机期望频率 // 2 bytes
    uint16_t Y_ExpectedFreq;    // Y轴电机期望频率 // 2 bytes  ------------ 20 bytes

    uint16_t X_ExpectedAngle;   // X轴电机期望角度 // 2 bytes
    uint16_t X_Step;            // X轴电机步数   // 2 bytes

    uint16_t Y_ExpectedAngle;   // Y轴电机期望角度 // 2 bytes
    uint16_t Y_Step;            // Y轴电机步数   // 2 bytes

    uint32_t QVTimeS;           // QV角度对应时间-秒   // 4 bytes  ------------ 32 bytes
    uint32_t QVTimeU;           // QV角度对应时间-微秒  // 4 bytes

    uint8_t SpeedFreq;          // 电机速度门限（频率） // 1 byte
    uint8_t SoftVer;            // 软件版本号           // 1 byte

    uint16_t X_MinLimit;            // X轴最小角度门限     // 2 bytes
    uint16_t X_MaxLimit;            // X轴最大角度门限     // 2 bytes
    uint16_t Y_MinLimit;            // Y轴最小角度门限     // 2 bytes
    uint16_t Y_MaxLimit;            // Y轴最大角度门限     // 2 bytes

    union
    {
        uint8_t All;
        struct
        {
            uint8_t reset_cnt    :2;        // MCU复位计数 // b7 - b6
            uint8_t src  :3;                // MCU加载源 Norflash：000；Mram:111  // b5 ~ b4
            uint8_t res :2;                 // 预留  // b1 ~ b0
        }Bits;
    }MCU_Cmd; //1 byte

    uint8_t crc;                // 从指令类型码至有效数据累加和       // 1 byte

}__attribute__((packed))  FpgaTmPacket;



typedef union {
    uint8_t all[FPGA_TM_DATA_LEN];
    FpgaTmPacket bits;
}__attribute__((packed)) FpgaTmPacket_Data;


//TmPacket_Data g_tm_data;
//FpgaTmPacket_Data g_fpga_tm_data;
//FpgaTmPacket_Data g_fpga_tm_data_b;

//extern TmPacket_Data g_tm_data;
extern FpgaTmPacket_Data g_fpga_tm_data;
extern FpgaTmPacket_Data g_fpga_tm_data_b;
extern uint8_t g_fpga_tm_data_analog_value[31];

extern void tm_slow_packed(void);
extern void tm_fast_packed(void);
extern void data_test(void);
//void tm_packed_data(TmPacket_Data * tm_data, FpgaTmPacket_Data * fpga_tm_data, );

//void tm_slow_packed(void);
//void tm_fast_packed(void);

//For to test
//extern void assign_attitude_data(AttitudeData_info* data, const uint16_t* test_data);
extern void assign_attitude_data(TypeMrdrRadio *data, const uint16_t* test_data);

#endif
