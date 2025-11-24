#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <tctm_fpga.h>
#include "main.h"
#include "xy_euart.h"
#include "Mrtype.h"
#include "MrMacro.h"
#include "MrConf.h"
#include "MrMain.h"
//#include "MrGlobal.h"
#include "rti_delay.h"
#include "HL_system.h"
#include "HL_sys_core.h"
#include "1553B_test.h"
//#include "tctm_fpga.h"
#include "emif_test.h"
#include "mcu_update.h"
#include "mram_important_data.h"

#define TICKS_PER_MS            (1000*10) //1ms
#define EXECUTION_INTERVAL_MS   100       //100ms

uint16_t g_tx_vector_word_tmp = 0x0000;
static uint32_t lastExecutionTick = 0;

extern TypeMrdrRadio MrdrRadio;         // 微波广播
extern TypeMrdrParam MrdrParam;         // 微波配置参数
extern uint8_t g_fpga_tm_data_analog_value[31];
extern FpgaTmPacket_Data g_fpga_tm_data;
extern FpgaTmPacket_Data g_fpga_tm_data_b;

unsigned int  GL_RTI_CNT = 0;
unsigned int  GL_WDT_CNT = 0;
unsigned int  GL_INT_CNT = 0;
uint8_t    g_init_18B20 = 0;
uint8_t    g_wdt_flag = 0;

uint8_t g_u8_1s_timer = 0;
uint8_t  g_fpga_recv_check = 0;
uint8_t  g_fpga_uart_recv_sta = 0x00;
uint8_t g_u8_fpga_recv_len = 0;


uint8_t  euart1_buf[1024] = {0, };
uint16_t euart1_head      = 0;
uint16_t euart1_tail      = 0;
uint8_t  euart2_buf[1024] = {0, };
uint16_t euart2_head      = 0;
uint16_t euart2_tail      = 0;
uint8_t  euart3_buf[1024] = {0, };
uint16_t euart3_head      = 0;
uint16_t euart3_tail      = 0;

#define PDU_VERSION_MAJOR		0
#define PDU_VERSION_MINOR		1
#define PDU_VERSION_REVISION	0
#define EUART_BUF_SIZE          1024

#define OS_PACK __attribute__ ((packed))

typedef struct {
	uint16_t	SYNC_HDR;
	uint16_t	PACK_LEN;
	uint8_t		PACK_SRC;
	uint8_t		PACK_DST;
	uint8_t		PACK_PRO;
	uint8_t		PACK_TYP;
}OS_PACK GSPP_Packet_HDR_t;

#define GSPP_HEADER_SIZE			(sizeof(GSPP_Packet_HDR_t))
#define GSPP_PAYLOAD_SIZE			(60)
#define GSPP_PACKET_SIZE			(GSPP_HEADER_SIZE + GSPP_PAYLOAD_SIZE)
#define GSPP_SMALLEST_PACKET_SIZE	(GSPP_HEADER_SIZE + 4)


typedef union{
	uint8_t buf[GSPP_PACKET_SIZE];
	struct{
		GSPP_Packet_HDR_t	HEAD;
		uint8_t				DATA[GSPP_PAYLOAD_SIZE];
	}OS_PACK DESC;
}OS_PACK GSPP_Packet_t,*pGSPP_Packet_t;

#define SWAPENDIAN_16(orig)				(uint16_t)((((orig) & 0xFF00) >> 8) | (((orig) & 0x00FF) << 8))

//void uart_3_parser(const uint8_t* buf, const uint16_t len);
int fpga_internal_uart_recv();
void fpga_uart_recv_parser(const uint8_t* buf, const uint16_t len);
void fpga_tc_18b20_id_init(uint8_t flag);

uint8_t yc_fpga[256]={0};
uint8_t yc_uart[256]={0};

float g_fai_cmd = 0.0;//95.0;//10.0; //方位轴角度
float g_theta_cmd = 0.0;//244.0;//10.0; //俯仰轴角度

uint32_t g_time_second;
uint16_t g_time_subsec;

TypeMrdrEngOut  msg;

volatile uint32_t* mram1_head_addrPtr = (uint32_t*)MRAM1_BASE_ADDRESS;

#define EUART_RXALL         0xFF
#define XY_422_DLE_LEN      2
#define EPDU_HEAD_LEN       6
#define XY_422_CHK_LEN      2

#define WDOG_ENABLE         1

void mcu_update(void);
static inline uint16_t SwapEndian_16(const uint16_t orig)
{
	uint16_t flip;
	flip = (((orig & 0xFF00) >> 8 ) | ((orig & 0x00FF) << 8 ));
	return flip;
}

uint16_t GSPP_checksum( void *MsgPtr ,uint8_t buflen )
{
	uint16_t wWordCheckSum = 0;
	uint16_t nLoops        = 0;
	uint8_t *pBuf          = NULL;

	if(NULL != MsgPtr)
	{
		pBuf       = (uint8_t *)MsgPtr;
		for(nLoops = 0;nLoops < buflen;nLoops=nLoops+1)
		{
			wWordCheckSum += (pBuf[nLoops]);
		}
/*		for(nLoops = 0;nLoops < buflen;nLoops=nLoops+2)
		{
//			wWordCheckSum += ((uint16_t)(pBuf[nLoops]<<8) + (uint16_t)(pBuf[nLoops+1]   ));
			wWordCheckSum += ((uint16_t)(pBuf[nLoops]   ) + (uint16_t)(pBuf[nLoops+1]<<8));
		}
*/
		wWordCheckSum = ~wWordCheckSum;
	}
//	wWordCheckSum = 0x0000;
//	return SwapEndian_16(wWordCheckSum);
	return wWordCheckSum;
}

uint16_t GSPP_checksum_Fpga( void *MsgPtr ,uint8_t buflen )
{
    uint16_t wWordCheckSum = 0;
    uint16_t nLoops        = 0;
    uint8_t *pBuf          = NULL;

    if(NULL != MsgPtr)
    {
        pBuf       = (uint8_t *)MsgPtr;
        for(nLoops = 0;nLoops < buflen;nLoops=nLoops+1)
        {
            wWordCheckSum += (pBuf[nLoops]);
        }

    }

    return wWordCheckSum;
}

uint16_t tlm_stat_epdu_counter = 0;
uint16_t tlm_fast_epdu_counter = 0;
uint16_t uart_recv_cnt = 0;
uint16_t uart_send_cnt = 0;
uint8_t can_cnt = 0;

int obdc_bb_relay_uart_parser( uint8_t* buf, const uint16_t len)
{
	uart_recv_cnt += 1;
	hexDump("RS422_3", (void *)buf, len);
	euart_send(EUART_RS422_3, buf, len);
	uart_send_cnt += 1;
	return 0;
}

#define ACU_EPDU_HDR_SIZE		(6)
#define ACU_FAST_TLM_LEN		15
#define ACU_STAT_TLM_LEN		43 //40

#define ACU_FAST_TLM_422LEN		(2 + ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN + 2)
#define ACU_STAT_TLM_422LEN     (2 + ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN + 2)

uint8_t tlm_fast[ACU_FAST_TLM_422LEN+8] = {0x00, };
uint8_t tlm_stat[ACU_STAT_TLM_422LEN+8] = {0x00, };
#if 0
void obdc_bb_tlm_fast( void )
{
	uint16_t epdu_calc;

	tlm_fast_epdu_counter += 1;
	uart_send_cnt += 1;

	memset(&tlm_fast, 0x00, sizeof(tlm_fast));
	//memset(&tlm_fast, 0x00, 32);

	tlm_fast[0] = 0xEB;tlm_fast[1] = 0x90;
	tlm_fast[2] = 0x00;tlm_fast[3] = 0x00;
	tlm_fast[4] = 0xC0 | (tlm_fast_epdu_counter >> 8);
	tlm_fast[5] = tlm_fast_epdu_counter & 0x00FF;
	tlm_fast[6] = 0x00;tlm_fast[7] = ACU_FAST_TLM_LEN - 1;
	tlm_fast[8] = 0x00;tlm_fast[9] = 0xA5;

	epdu_calc = GSPP_checksum(&tlm_fast[2], (ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN));

	tlm_fast[2 + ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN]     = (epdu_calc >> 8) & 0xFF;
	tlm_fast[2 + ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN + 1] = (epdu_calc     ) & 0xFF;
	hexDump("RS422_4[005A]", (void *)tlm_fast, ACU_FAST_TLM_422LEN);
#if defined(XY_03)
    euart_send(EUART_RS422_3, tlm_fast, ACU_FAST_TLM_422LEN);
#else
    euart_send(EUART_RS422_4, tlm_fast, ACU_FAST_TLM_422LEN);
#endif
}


uint8_t MrTrackMode(void)
{
    uint8_t mode = 0;

    switch (MrdrRadio.track_mode)
    {
        case MRDR_MODE_NONE:            /* 无控模式 */
            mode = 0b111;
            break;
        case MRDR_MODE_PROTRACK:        /* 程控跟踪 */
            mode = 0b100;
            break;
        case MRDR_MODE_AUTOTRACK:       /* 自主跟踪 */
            mode = 0b110;
            break;
        case MRDR_MODE_EXPAND:          /* 天线展开 */
            mode = 0;
            break;
        case MRDR_MODE_PACK:            /* 天线收拢 */
            mode = 0b001;
            break;
        case MRDR_MODE_KEEP:            /* 保持模式 */
            mode = 0b010;
            break;
        case MRDR_MODE_ZERO:            /* 回零模式 */
            mode = 0b011;
            break;
        default:
            mode = 0b111;
            break;
    }

    return mode;
}

void obdc_bb_tlm_stat(TmPacket_Data * tm_data, FpgaTmPacket_Data * fpga_tm_data)
{
	uint16_t epdu_calc;

	uint8_t tm_cnt = 0;

	tlm_stat_epdu_counter += 1;
	uart_send_cnt += 1;
/*
	memset(&tlm_stat, 0x00, sizeof(tlm_stat));

	tlm_stat[0] = 0xEB;tlm_stat[1] = 0x90;
	tlm_stat[2] = 0x00;tlm_stat[3] = 0x00;
	tlm_stat[4] = 0xC0 | (tlm_stat_epdu_counter >> 8);
	tlm_stat[5] = tlm_stat_epdu_counter & 0x00FF;
	tlm_stat[6] = 0x00;tlm_stat[7] = ACU_STAT_TLM_LEN - 1;
	tlm_stat[8] = 0x90;tlm_stat[9] = 0x9A;
	tlm_stat[10] = 0x02;
	
	epdu_calc = GSPP_checksum(&tlm_stat[2], (ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN));

	tlm_stat[2 + ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN]     = (epdu_calc >> 8) & 0xFF;
	tlm_stat[2 + ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN + 1] = (epdu_calc     ) & 0xFF;
*/
	if(0x3FFF == tlm_stat_epdu_counter)
	    tlm_stat_epdu_counter = 0;
    if(0xFF == uart_send_cnt)
        uart_recv_cnt = 0;
    if(0xFF == uart_send_cnt)
        uart_recv_cnt = 0;

    //memset(tm_data, 0, sizeof(TmPacket_Data));

    // 2
    tm_data->bits.PacketHeader = PACK_HDR;//SWAP16(PACK_HDR); //SwapEndian_16(PACK_HDR);

    // 2
    tm_data->bits.Apid.All = TM_APID;

    // 2
    tm_data->bits.PacketSequenceCount.Bits.Flag = 0x3;
    tm_data->bits.PacketSequenceCount.Bits.Count = tlm_stat_epdu_counter;

    // 2
    tm_data->bits.DataLen = DATA_LEN;

    //sci_printf("DATE_LEN=%d   %d\n", DATA_LEN, tm_data->bits.DataLen);

    // 2
    tm_data->bits.Cmd = TM_CMD;

    // 1
    tm_data->bits.CompanyId = COMPANY_ID;

    //1
    tm_data->bits.ProductId.All = PRODUCT_ID; //0x55AA

    // 1
    tm_data->bits.SoftVer.Bits.Mcu = MCU_SF_VER;
    tm_data->bits.SoftVer.Bits.Fpga = (fpga_tm_data->bits.SoftVer & 0xF); //0x8

    //【】    fai     ->  方位角度    -> Y 轴
    //【】    theta   ->  俯仰角     -> X 轴
    // 2
    tm_data->bits.FaiMaxLimit = (int16_tt)(MrdrParam.fai_hlim / 0.01); //0x1001; //(int16_tt)(MrdrParam.fai_hlim  / 0.01); // Y  // 全局算法结构体初始化得到
    // 2
    tm_data->bits.ThetaMaxLimit = (int16_tt)(MrdrParam.theta_hlim / 0.01);  //0x1002; //(int16_tt)(MrdrParam.theta_hlim / 0.01); // x  // 全局算法结构体初始化得到
    // 2
    tm_data->bits.FaiMinLimit =  (int16_tt)(MrdrParam.fai_hlim / 0.01); //0x2001; //(int16_tt)(MrdrParam.fai_hlim / 0.01); // Y // 全局算法结构体初始化得到
    // 2
    tm_data->bits.ThetaMinLimit = (int16_tt)(MrdrParam.theta_hlim / 0.01); // 0x2002; //(int16_tt)(MrdrParam.theta_hlim / 0.01); // x // 全局算法结构体初始化得到

    // 2
    tm_data->bits.FaiZero = (int16_tt)(MrdrParam.fai_zero / 0.01); //0x3001; // Y        // 全局算法结构体初始化得到
    // 2
    tm_data->bits.ThetaZero = (int16_tt)(MrdrParam.theta_zero / 0.01); //0x3002    ;   // X    // 全局算法结构体初始化得到

    // 2
    tm_data->bits.FaiMaxSpeed = (int16_tt)(MrdrParam.wfai_lim / 0.001); //0x0004; // Y    // 全局算法结构体初始化得到
    // 2
    tm_data->bits.ThetaMaxSpeed = (int16_tt)(MrdrParam.wtheta_lim / 0.001); //0x0004    ;   // X (int16_tt)(MrdrParam->wtheta_lim / 0->001); // 全局算法结构体初始化得到

    // 4
    tm_data->bits.QVTimeS = fpga_tm_data->bits.QVTimeS;
    // 4
    tm_data->bits.QVTimeU = fpga_tm_data->bits.QVTimeU;

    // 1
    tm_data->bits.CanErrCnt_Rx = 0x00;

    // 1
    tm_data->bits.UartCnt_Tx = uart_send_cnt; // 发射控制器422帧计数  ???
    // 1
    tm_data->bits.UartCnt_Rx = uart_recv_cnt; // 接收控制器422帧计数  ???

    // 1
    tm_data->bits.AsyncUartCnt_Rx = tm_cnt; // 综合电子异步422接收帧计数  ??? ------------

    // 1
    tm_data->bits.CtlCmd_Rx = 0x00; // 控制器单签指令接收状态   ???

    // 1
    tm_data->bits.LastCtlCmdNum = 0x01; // 控制器最后一条指令编号  ???

    // 1
    tm_data->bits.CtlErrCnt_Rx = 0x00; // 控制器接收错误指令计数 ???

    // 1
    printf("QV_EN=0x%02X  Mode=0x%02X  State=0x%02X\n", fpga_tm_data->bits.QV_State.Bits.QV_EN, fpga_tm_data->bits.QV_X.Bits.Mode, fpga_tm_data->bits.QV_X.Bits.State);
    printf("fpga_tm_data->bits.QV_State=0x%02X\n", fpga_tm_data->bits.QV_State.All);

    tm_data->bits.QV_X.Bits.QV_EN = fpga_tm_data->bits.QV_State.Bits.QV_EN;
    tm_data->bits.QV_X.Bits.QV_Mode = (fpga_tm_data->bits.QV_X.Bits.Mode & 0x7);
    tm_data->bits.QV_X.Bits.QV_State = (fpga_tm_data->bits.QV_X.Bits.State & 0x7);
    // 2
    tm_data->bits.QV_X_Freq = fpga_tm_data->bits.X_ExpectedFreq;                // QV-X电机运行频率           // 2 bytes    ???
    // 2
    tm_data->bits.QV_X_DesAngle =  fpga_tm_data->bits.X_ExpectedAngle;      // QV-X电机目标角度           // 2 bytes    ???
    // 2
    tm_data->bits.QV_X_ActualStep =     fpga_tm_data->bits.X_Step;              // QV-X电机实际步数           // 2 bytes      ???
    // 2
    tm_data->bits.QV_X_ActualAngle = fpga_tm_data->bits.X_ActualAngle;      // QV-X电机实际角度           // 2 bytes      ???

    // 1
    tm_data->bits.QV_Y.Bits.QV_EN = fpga_tm_data->bits.QV_State.Bits.QV_EN;
    tm_data->bits.QV_Y.Bits.QV_Mode = (fpga_tm_data->bits.QV_Y.Bits.Mode & 0x7);
    tm_data->bits.QV_Y.Bits.QV_State = (fpga_tm_data->bits.QV_Y.Bits.State & 0x7);
    // 2
    tm_data->bits.QV_Y_Freq = fpga_tm_data->bits.Y_ExpectedFreq;                // QV-X电机运行频率           // 2 bytes    ???
    // 2
    tm_data->bits.QV_Y_DesAngle =  fpga_tm_data->bits.Y_ExpectedAngle;      // QV-X电机目标角度           // 2 bytes    ???
    // 2
    tm_data->bits.QV_Y_ActualStep =  fpga_tm_data->bits.Y_Step;              // QV-X电机实际步数           // 2 bytes      ???
    // 2
    tm_data->bits.QV_Y_ActualAngle = fpga_tm_data->bits.Y_ActualAngle;      // QV-X电机实际角度           // 2 bytes      ???


    // 1 byte
    tm_data->bits.McuInitState.Bits.Emif = 0x00;
    tm_data->bits.McuInitState.Bits.Spi = 0x00;

    // 2 bytes
    tm_data->bits.EmifUartInitState = 0x0000;

    // 1 byte
    tm_data->bits.SpiCnt_Tx = tm_cnt;

    // 1 byte
    tm_data->bits.SpiErrCnt_Rx = 0x00;

    // 1 byte
    tm_data->bits.QV_Mode = MrTrackMode(); //QV工作模式 //1 bytes //000b：天线展开模式  // 1 byte

    // 1 byte
    tm_data->bits.AngleState.Bits.DesFaiState = 0x00; // 传入目标偏航角角度状态判定 -----------
    tm_data->bits.AngleState.Bits.DesThetaState = 0x00; // 传入目标俯仰角角度状态判定 ------------

    // 2 bytes
    tm_data->bits.CalFaiAngle = 0x5001; //// 解算出的偏航角角度信息 ---------------

    // 2 bytes
    tm_data->bits.CalThetaAngle = 0x5002; //// 解算出的俯仰角角度信息 ----------------

    epdu_calc = GSPP_checksum(&tm_data->all[2] , (MCU_TM_DATA_LEN - PACK_HDR_LEN - 2)); // total len - 2 packet 'eb90' - 2 crc
    tm_data->bits.crc   = epdu_calc;

	hexDump("tm_data", (void *)tm_data->all , MCU_TM_DATA_LEN);

#if defined(XY_03)
    euart_send(EUART_RS422_3, tm_data->all, MCU_TM_DATA_LEN);
#else
	euart_send(EUART_RS422_4, tm_data->all, MCU_TM_DATA_LEN);
#endif
}
#endif
int fpga_route_recv()
{
    int32_t len = 0;
    uint32_t i = 0;
    uint16_t chk_orig, msg_len = 0;
//    uint8_t buf[256] = {0, };

    memset(&yc_fpga, 0x00, sizeof(yc_fpga));

    do {
        len = euart_rxfifo_len(EUART_FPGA);
        if(len == 0)
        {
            sci_printf("Rx_fifo len = 0 !!!\r\n");
            break;
        }
	#if 1
        len = euart_recv(EUART_FPGA, yc_fpga, EUART_RXALL);
	#else
        len = euart_recv(EUART_FPGA, &g_fpga_tm_data.all, EUART_RXALL);
	#endif

    } while(0);
#if 1
 	hexDump("FPGA_yc_fpga", (void *)yc_fpga, len);
#else
    hexDump("FPGA", (void *)g_fpga_tm_data.all, len);
#endif
    return 0;
}
#if 0
//暂时不使用，用 obdc_bb_relay_uart_recv 代替
int rs422_3_uart_recv()
{
    int32_t len = 0;
//  uint16_t chk_orig, msg_len = 0;
//  uint8_t i, j;
//    uint8_t buf[256] = {0, };
    do {
        len = euart_rxfifo_len(EUART_RS422_3);
        if(len == 0)
        {
            break;
        }
        len = euart_recv(EUART_RS422_3, yc_uart, EUART_RXALL);
    } while(0);

    if(len > 0)
        uart_3_parser(yc_uart,len);

 //   hexDump("RS422_3", (void *)yc_uart, len);

    return 0;
}
#endif

//uint8_t buf_t[50];
uint8_t g_fpga_uart_recv_aa = 0;
uint8_t g_fpga_uart_recv_len = 0;
//FPga tm recv parser
void fpga_uart_recv_parser(const uint8_t* buf, const uint16_t len)//0x
{//liubofei

    uint8_t epdu_calc, epdu_calc_get;
    uint8_t tmid, cmdid;
    uint8_t *buf_t = NULL;

//    hexDump("FPGA_TM", (void *)buf, len);

    if(0  == len)
        return;

    buf_t = malloc(50);
    if(buf_t == NULL)
    {
        return;
    }

    g_fpga_uart_recv_len = len;

    memset(buf_t, 0, 50);  // memset(buf_t, 0, sizeof(buf_t)); //buf_t [50];
    memcpy(buf_t, buf, len > 50 ? 50 : len); // 防止缓冲区溢出

//    hexDump("FPGA_TM[000000]", (void *)buf_t, len);

//    sci_printf("    epdu_calc_get = 0x%X\r\n", buf_t[len-1]);


    tmid = buf_t[2];

    epdu_calc = GSPP_checksum_Fpga(&buf_t[3], (len - 4));
    epdu_calc_get = buf_t[len-1];

#if 0
    // 比较校验和
    if((epdu_calc_get != epdu_calc) && (0x0A == tmid))
    {
        //sci_printf("epdu_calc = 0x%X  epdu_calc_get= 0x%X\r\n", epdu_calc, epdu_calc_get);
        g_fpga_recv_check ++;
        g_fpga_uart_recv_sta = 0x00;
        free(buf_t);
        buf_t = NULL;
        return ;
    }
#endif
/*
    if(buf_t[len-2] == buf_t[len-1])
        return;
*/
    switch(tmid)
    {
        case 0x0A:
//            memset(&g_fpga_tm_data, 0, sizeof(g_fpga_tm_data));
            memcpy(g_fpga_tm_data.all, buf_t, len); //
//            hexDump("FPGA_TM[0A]", (void *)g_fpga_tm_data.all, len);
//            g_fpga_uart_recv_sta = 0x00;

            g_fpga_uart_recv_aa ++; //For to test ... ...

            if(0 == g_init_18B20)
            {
                fpga_tc_18b20_id_init(g_fpga_tm_data.bits.QV_State.Bits.A_B);
                g_init_18B20 = 1;
            }
            break;

        case 0x0B:
            memcpy(g_fpga_tm_data_analog_value, &buf_t[4], 31); //
//            hexDump("FPGA_TM[0B]", (void *)g_fpga_tm_data_analog_value, 31);
//            g_fpga_uart_recv_sta = 0x00;

            break;

        case 0x0C:
//            memset(&g_fpga_tm_data_b, 0, sizeof(g_fpga_tm_data_b));
            memcpy(g_fpga_tm_data_b.all, buf_t, len); //
//            hexDump("FPGA_TM[0C]", (void *)g_fpga_tm_data_b.all, len);
//            g_fpga_uart_recv_sta = 0x00;

            break;

        default:
//            g_fpga_uart_recv_sta = 0x00;
//            sci_printf("FPGA_TMID = 0x%04X\n", tmid);
            break;
    }

    free(buf_t);
    buf_t = NULL;
}


void copy_array(uint8_t *dest, const uint8_t *src, size_t length) {
    memcpy(dest, src, length);
}

void yc_fpga_send(uint16_t param1)
{
    uint32_t i;
    uint16_t epdu_calc, epdu_calc_get;
    uint8_t buf_fpga_test[8] = {0};

    //组包 测试数据发送给 FPGA [遥测]
    buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
    buf_fpga_test[2]=0x01;buf_fpga_test[3]=0x02;
    buf_fpga_test[4]=((param1 >> 8) & 0xFF);buf_fpga_test[5]=(param1 & 0xFF);;

    epdu_calc = GSPP_checksum_Fpga(&buf_fpga_test[2], 4);

    buf_fpga_test[6] = epdu_calc & 0xFF;

    euart_send(EUART_FPGA, buf_fpga_test, 7);

    g_fpga_uart_recv_sta = 0x11;


//    hexDump("FPGA TM", (void *)buf_fpga_test, 7);

//    for(i=0;i<0x01;i++); //0x16

//    rtiDelay_us(1000);

#if 0
     // 放到定时器中断里执行
    #if 0
        fpga_route_recv();
    #else
        fpga_internal_uart_recv();
    #endif
#endif
}

void xy_motor_init()
{
//    uint32_t i;
    uint16_t epdu_calc, epdu_calc_get;
    uint8_t buf_fpga_test[12] = {0};

    //电机运动禁止
    buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
    buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
    buf_fpga_test[4]=0x0E;buf_fpga_test[5]=0xA1;
    buf_fpga_test[6]=0xAA;buf_fpga_test[7]=0xAA;
    buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;

    epdu_calc = GSPP_checksum_Fpga(&buf_fpga_test[2], 8);
    buf_fpga_test[10] = epdu_calc & 0xFF;
    euart_send(EUART_FPGA, buf_fpga_test, 11);

//    sci_printf("\r\n");

    //[电机频率门限设置]
    buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
    buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
    buf_fpga_test[4]=0x0E;buf_fpga_test[5]=0xBA;
   // buf_fpga_test[6]=0x64;buf_fpga_test[7]=0x00;//100HZ

    buf_fpga_test[6]=0xC8;buf_fpga_test[7]=0x00;//200HZ
    buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;

    epdu_calc = GSPP_checksum_Fpga(&buf_fpga_test[2], 8);
    buf_fpga_test[10] = epdu_calc & 0xFF;
    euart_send(EUART_FPGA, buf_fpga_test, 11);

//    sci_printf("\r\n");

    //[X轴角度范围设置]
   // EB 90 02 06 0E C1 80 00 FF FF 55
    buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
    buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
    buf_fpga_test[4]=0x0E;buf_fpga_test[5]=0xC1;
    buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
    buf_fpga_test[8]=0xFF;buf_fpga_test[9]=0xFF;

    epdu_calc = GSPP_checksum_Fpga(&buf_fpga_test[2], 8);
    buf_fpga_test[10] = epdu_calc & 0xFF;
    euart_send(EUART_FPGA, buf_fpga_test, 11);

//    sci_printf("\r\n");

   // [Y轴角度范围设置]
   // EB 90 02 06 0E C2 00 00 FF FF D6
    buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
    buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
    buf_fpga_test[4]=0x0E;buf_fpga_test[5]=0xC2;
    buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
    buf_fpga_test[8]=0xFF;buf_fpga_test[9]=0xFF;

    epdu_calc = GSPP_checksum_Fpga(&buf_fpga_test[2], 8);
    buf_fpga_test[10] = epdu_calc & 0xFF;
    euart_send(EUART_FPGA, buf_fpga_test, 11);

//    sci_printf("\r\n");
/*
    sci_printf("\r\nToFpga[ ");
    for(i =0; i < 11; i++)
        sci_printf("%02X ", buf_fpga_test[i]);
    sci_printf("]\r\n");
*/
}
#if 0
void uart_3_parser(const uint8_t* buf, const uint16_t len)//0x
{
    uint16_t epdu_calc, epdu_calc_get;
    uint16_t apid, cmdid;
    uint32_t time_second;
    uint16_t time_subsec;

//    float azimuth_axis_angle;
//    float pitch_axis_angle;

//    volatile uint32_t* addrPtr = (uint32_t*)MRAM1_BASE_ADDRESS;

//    uint8_t buf_MrEnqueue[20] = {0};
//    uint32_t i;

    epdu_calc = GSPP_checksum(&buf[2], (len - 4));
    epdu_calc_get = ((buf[len-2] << 8) | buf[len-1]);

    if(epdu_calc_get != epdu_calc)
    {
        sci_printf("[uart_3_parser]epdu_calc_get: 0x%04X, should be: 0x%04X\n", epdu_calc_get, epdu_calc);
        //return 0;
    }

    hexDump("RS422_3", (void *)buf, len);
    //hexDump("RS422_4", (void *)buf, len);

    apid = ((buf[2] << 8) | buf[3]);
    cmdid = ((buf[8] << 8) | buf[9]);

    switch(cmdid)
    {
        case 0x901A:
            dbug_log("CMDID = 0x%04X\n", cmdid);

            memcpy(&g_fai_cmd, &buf[10], 4);//方位轴角度
            memcpy(&g_theta_cmd, &buf[14], 4);//俯仰轴角度

            memcpy(&g_time_second, &buf[18], 4);//UTC 整秒

            dbug_log("g_fai_cmd=%f  g_theta_cmd=%f\r\n", g_fai_cmd , g_theta_cmd);

            /* 跟踪时的指令角度 */
            MrProTrackCmdAng(g_fai_cmd, g_theta_cmd);//实时更新获取

            //保存到 MRAM1

            memcpy((void *)(mram1_head_addrPtr + 3), &buf[10], 2); //方位轴角度 High 16bit
            memcpy((void *)(mram1_head_addrPtr + 4), &buf[12], 2); //方位轴角度 Low  16bit
            memcpy((void *)(mram1_head_addrPtr + 5), &buf[14], 2); //俯仰轴角度 High 16bit
            memcpy((void *)(mram1_head_addrPtr + 6), &buf[16], 2); //俯仰轴角度 Low  16bit
            break;

        default:
            dbug_log("CMDID = 0x%04X\n", cmdid);
            break;
    }
}

int obdc_bb_trans_uart_parser(const uint8_t* buf, const uint16_t len)
{
	uint16_t epdu_calc, epdu_calc_get;
	uint16_t apid, cmdid;
    uint32_t time_second;
    uint16_t time_subsec;

    uint16_t fai_zero_val, theta_zero_val, readVal;
//    uint16_t readVal_head;

//    uint8_t buf_fpga_test[12] = {0};
    uint8_t buf_MrEnqueue[12] = {0};
    uint32_t i;

    uint8_t RealtimeTmArr[ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN + 1];//遥测数据读取
    uint16_t RealtimeTmSize = 0;

//    uint8_t RequestTmArr[ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN + 1];//查询遥测数据包
    uint16_t RequestTmSize = 0;

	epdu_calc = GSPP_checksum(&buf[2], (len - 4));
	epdu_calc_get = ((buf[len-2] << 8) | buf[len-1]);

	if(epdu_calc_get != epdu_calc)
	{
		sci_printf("epdu_calc_get: 0x%04X, should be: 0x%04X\n", epdu_calc_get, epdu_calc);
//		return 0;
	}

	uart_recv_cnt += 1;
	hexDump("LBF:RS422_4", (void *)buf, len);

	apid = ((buf[2] << 8) | buf[3]);
	cmdid = ((buf[8] << 8) | buf[9]);

//    sci_printf("CMDID[in] = 0x%04X\n", cmdid);
//    sci_printf("CMDID bytes: buf[8]=0x%02X, buf[9]=0x%02X\n", buf[8], buf[9]);

	switch(cmdid)
	{
		case 0x0000:
			time_second = ((buf[10] << 24) | (buf[11] << 16) | (buf[12] <<  8) | buf[13]);
			time_subsec = ((buf[14] <<  8) | buf[15]);

			dbug_log("time_second = %d, time_subsec = %d\n", time_second, time_subsec);

			/* 时间更新 */
			MrSystUpdate(time_second, time_subsec);

			break;

		//case 0x005A:
		case 0x00AA:
		    //遥测数据
        #if 1
		    memset(&tlm_fast, 0x00, sizeof(tlm_fast));

		    /*实时遥测数据*/
		    MrRealtimeTmFetch(RealtimeTmArr, &RealtimeTmSize);

//		    sci_printf("RealtimeTmSize=%d\r\n",RealtimeTmSize);
//            hexDump("RS422_4[005A]", (void *)RealtimeTmArr, RealtimeTmSize);

		    tlm_fast[0] = 0xEB;tlm_fast[1] = 0x90;

		    for(i = 0; i < sizeof(RealtimeTmArr); i++)
		    {
		        tlm_fast[i+2] = RealtimeTmArr[i];
		    }

		    epdu_calc = GSPP_checksum(&tlm_fast[2], (ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN));

		    tlm_fast[2 + ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN]     = (epdu_calc >> 8) & 0xFF;
		    tlm_fast[2 + ACU_EPDU_HDR_SIZE + ACU_FAST_TLM_LEN + 1] = (epdu_calc     ) & 0xFF;
#if defined(XY_03)
		    euart_send(EUART_RS422_3, tlm_fast, ACU_FAST_TLM_422LEN);
#else
            euart_send(EUART_RS422_4, tlm_fast, ACU_FAST_TLM_422LEN);
#endif
            hexDump("RS422_4[00AA]", (void *)tlm_fast, ACU_FAST_TLM_422LEN);
        #else
            obdc_bb_tlm_fast();
        #endif
			break;

		case 0x9095:
		    //查询遥测
    #if 0
            memset(&tlm_stat, 0x00, sizeof(tlm_stat));
            can_cnt += 1;

            if(0xFF == can_cnt)
                can_cnt = 0;

            /*查询遥测*/
		    MrRequestTmFetch(RequestTmArr, &RequestTmSize);

//            hexDump("RS422_4[0095]", (void *)RequestTmArr, RequestTmSize);

            tlm_stat[0] = 0xEB;tlm_stat[1] = 0x90;

            for(i = 0; i < 28; i++)
            {
                //总长度 53 字节 - 2 字节校验 - 8 字节 [EB 90 2位 + APID 2 位 + 包计数 2位+ 包长度 2位 ] - 1 = 42
                if(5 == i) // 包长度计数
                    tlm_stat[i+2] = 0x2A; // 包长度计数 42 字节；
                else
                    tlm_stat[i+2] = RequestTmArr[i]; //使用算法那边提供的数据，也可以自己重新分别组包
            }

            tlm_stat[30] = 0x00;tlm_stat[31] = 0x00; //方向轴校准角度分辨率, 俯仰轴校准角度分辨率
            tlm_stat[32] = 0x00;tlm_stat[33] = 0x00; //方向轴校准角度阈值, 俯仰轴校准角度阈值
            tlm_stat[34] = 0x00;tlm_stat[35] = can_cnt; //捕获角度间隔, CAN指令循环计数

            tlm_stat[36] = 0x01;tlm_stat[37] = 0x0A; //最后一条CAN接收指令编号指令帧数据域D1内容, CAN指令接收状态
            tlm_stat[38] = 0x00;tlm_stat[39] = 0x00; //错误CAN指令帧编号, 接收错误CAN指令循环计数
            tlm_stat[40] = uart_send_cnt;tlm_stat[41] = uart_recv_cnt; //发射控制器422帧计数, 接收控制器422帧计数
            tlm_stat[42] = 0x00;tlm_stat[43] = 0x00; //综合电子异步422接收帧计数, 控制器单签指令接收状态,
            tlm_stat[44] = 0x00;tlm_stat[45] = 0x00; //控制器最后一条指令编号, 控制器接收错误指令计数
            tlm_stat[46] = 0x00;tlm_stat[47] = 0x00; //保留位, 保留位
            tlm_stat[48] = 0x00;tlm_stat[49] = 0x00; //保留位, 保留位
            tlm_stat[50] = 0x00; //保留位 // 最后的 两字节 保留位用 校验码 填充，共计 53 个 字节

            epdu_calc = GSPP_checksum(&tlm_stat[2], (ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN));

            hexDump("RS422_4[9095-0000]", &tlm_stat[2], (ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN));
            sci_printf("epdu_calc=0x%04X \r\n", epdu_calc);

            tlm_stat[2 + ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN]     = (epdu_calc >> 8) & 0xFF;
            tlm_stat[2 + ACU_EPDU_HDR_SIZE + ACU_STAT_TLM_LEN + 1] = (epdu_calc     ) & 0xFF;
    #if defined(XY_03)
            euart_send(EUART_RS422_3, tlm_stat, ACU_STAT_TLM_422LEN);
    #else
            euart_send(EUART_RS422_4, tlm_stat, ACU_STAT_TLM_422LEN);
    #endif
		    hexDump("RS422_4[9095]", (void *)tlm_stat, ACU_STAT_TLM_422LEN);
#else
			obdc_bb_tlm_stat(&g_tm_data, &g_fpga_tm_data);
#endif
			break;

        case 0x902A://天线展开控制
            //解析指令数据供 算法使用
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));

            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
            break;

        case 0x9035://天线收拢
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));

            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x903A://天线保持
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));
            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x9045://天线归零
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));
            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x904A://天线程序跟踪控制
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));

            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x9055://暂时先不需要
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));
            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x906A:
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));

            //角度信息保存到ram
            memcpy(&fai_zero_val, &buf[10], 2);//方位轴角度
            memcpy(&theta_zero_val, &buf[12], 2);//俯仰轴角度

            sci_printf("\r\nfai_zero_val = 0x%x   thera_zero_val = 0x%x\r\n", fai_zero_val, theta_zero_val);

            *mram1_head_addrPtr = 0xEB90;
            *(mram1_head_addrPtr + 1) = fai_zero_val;
            *(mram1_head_addrPtr + 2) = theta_zero_val;

            for(i = 0; i < 3; i++)
            {
                readVal = *(mram1_head_addrPtr + i);
                sci_printf("\r\nreading[after] 0x%08X, from address 0x%08X - \r\n", readVal, mram1_head_addrPtr + i);
            }
            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x9075:
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));
            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x907A:
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));
            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

        case 0x9085:
            copy_array(buf_MrEnqueue, &buf[2], (len - 4));
            /* 入队列 */
            MrEnqueue(buf_MrEnqueue); //有指令传入则去掉 头 和 校验 传给 姿轨控
           break;

		default:
		    dbug_log("CMDID = 0x%04X\n", cmdid);
			break;
	}

	return 0;
}
#endif
#if 0
/*******************************************
 *  XY_03 【和初样定义相反】
 *
 * SF2与MPF300T之间：
 *   UART1:CAN信息SF2-M3解析后转发给MPF300   【EUART_RS422_3】
 *   UART2：天线422来的指向信息透传给MPF300T    【EUART_RS422_4】
 ******************************************/
int obdc_bb_relay_uart_recv()
{
	int32_t len = 0;
	uint16_t chk_orig, msg_len = 0;
	uint16_t i, j;

	do {
		len = euart_rxfifo_len(EUART_RS422_3);
		if((len == 0) && euart1_tail < 8)
//		if(len == 0)
		{
			break;
		}

		if (euart1_tail + len > (EUART_BUF_SIZE - 1)) {
		    euart1_head = 0;
			euart1_tail = 0;
		    break;
		}

		len = euart_recv(EUART_RS422_3, &euart1_buf[euart1_tail], EUART_RXALL);

#if 0
        hexDump("RS422_3", (void *)yc_uart, len);
#else

		euart1_tail += len;

		for(i=0;i<euart1_tail-1;i++)
		{
			if((0xEB == euart1_buf[i]) && (0x90 == euart1_buf[i+1]))
			{
				euart1_head = 0x8000 | i;
				break;
			}
		}

		if(0 == (euart1_head & 0x8000))
		{
			break;
		}

		euart1_head = euart1_head & 0x7FFF;

		if((euart1_tail - euart1_head) < 8)
		{
			break;
		}

		i = euart1_buf[euart1_head+2];
		j = euart1_buf[euart1_head+4];
		msg_len = (euart1_buf[euart1_head+6] << 8) | (euart1_buf[euart1_head+7]);

		msg_len = XY_422_DLE_LEN + EPDU_HEAD_LEN + msg_len + 1 + XY_422_CHK_LEN;

		len = (euart1_tail - euart1_head);

//		chk_orig = (euart1_buf[euart1_head+msg_len-2] << 8) | (euart1_buf[euart1_head+msg_len-1]);

		if ((0x00 == (i & 0xE8)) && (0xC0 == (j & 0xC0)) && msg_len < 512)
//		if ((0x00 == (i & 0xE8)) && msg_len < 512)
		{
			if(len < msg_len)
			{
				break;
			}

			//obdc_bb_relay_uart_parser(&euart1_buf[euart1_head], msg_len);//For To Test
#if defined(XY_03)
            obdc_bb_trans_uart_parser(&euart1_buf[euart1_head], msg_len); //can 信息 遥控遥测
#else
//初样
            uart_3_parser(&euart1_buf[euart1_head], msg_len); //指向信息，目标角度
#endif
			len = len - msg_len;
			if(len)
			{
				memcpy(&euart1_buf, &euart1_buf[euart1_head+msg_len], len);
			}
		}
		else
		{
			memcpy(&euart1_buf, &euart1_buf[euart1_head+1], len);
		}

		euart1_head = 0;
		euart1_tail = len;
#endif
	} while(0);
	return 0;
}
#endif
#if 0
int obdc_bb_trans_uart_recv()
{
	int32_t len = 0;
	uint16_t chk_orig, msg_len = 0;
	uint16_t i, j;

	do {
		len = euart_rxfifo_len(EUART_RS422_4);
		if((len == 0) && euart2_tail < 8)
//		if(len == 0)
		{
			break;
		}

        if (euart2_tail + len > (EUART_BUF_SIZE - 1)) 
		{
            euart2_head = 0;
			euart2_tail = 0;
            break;
        }

		len = euart_recv(EUART_RS422_4, &euart2_buf[euart2_tail], EUART_RXALL);

#if 0
		 hexDump("RS422_4", (void *)euart2_buf, len);

#else
	    euart2_tail += len;

	    for(i=0;i<euart2_tail-1;i++)
		{
			if((0xEB == euart2_buf[i]) && (0x90 == euart2_buf[i+1]))
			{
				euart2_head = 0x8000 | i;
				break;
			}
		}

		if(0 == (euart2_head & 0x8000))
		{
			break;
		}

		euart2_head = euart2_head & 0x7FFF;

		if((euart2_tail - euart2_head) < 8)
		{
			break;
		}

		i = euart2_buf[euart2_head+2];
		j = euart2_buf[euart2_head+4];
		msg_len = (euart2_buf[euart2_head+6] << 8) | (euart2_buf[euart2_head+7]);
		msg_len = XY_422_DLE_LEN + EPDU_HEAD_LEN + msg_len + 1 + XY_422_CHK_LEN;
		len = (euart2_tail - euart2_head);

//		chk_orig = (euart2_buf[euart2_head+msg_len-2] << 8) | (euart2_buf[euart2_head+msg_len-1]);

		if ((0x00 == (i & 0xE8)) && (0xC0 == (j & 0xC0)) && msg_len < 512)
////	    if ((0x00 == (i & 0xE8))  && msg_len < 512)

		{
			if(len < msg_len)
			{
				break;
			}
#if defined(XY_03)
            uart_3_parser(&euart2_buf[euart2_head], msg_len); //指向信息，目标角度
#else
//初样使用
			obdc_bb_trans_uart_parser(&euart2_buf[euart2_head], msg_len); //can 信息 遥控遥测
#endif
			len = len - msg_len;
			if(len)
			{
				memcpy(&euart2_buf, &euart2_buf[euart2_head+msg_len], len);
			}
		}
		else
		{
			memcpy(&euart2_buf, &euart2_buf[euart2_head+1], len);
		}

		euart2_head = 0;
		euart2_tail = len;
#endif
	} while(0);
	return 0;
}
#endif
int fpga_internal_uart_recv()
{
	int32_t len = 0;
	uint16_t chk_orig, msg_len = 0;
	uint16_t i, j; //定义为 uint16 的，防止在 emif 设备没有接的情况下，获取的数据长度为随机值大于 255， 则 uint8 i 最大到255，在 ++ 则会从 0 开始重新累加，则会一直在for循环内

	do {

	    len = euart_rxfifo_len(EUART_FPGA);

	    g_u8_fpga_recv_len = len;
//        sci_printf("\r\n FPGA UART:read rxfifo = %d \r\n", len);
/*
        while(1)
        {
            len = euart_rxfifo_len(EUART_FPGA);
            sci_printf("\r\n FPGA UART:read rxfifo = %d \r\n", len);

        }
*/
		if((len == 0) && euart3_tail < 8)
//		if(len == 0)
		{
			break;
		}

        if (euart3_tail + len > (EUART_BUF_SIZE - 1)) 
		{
            euart3_head = 0;
			euart3_tail = 0;
			//memset(euart3_buf, 0, EUART_BUF_SIZE);
//			sci_printf("(euart3_tail + len > (EUART_BUF_SIZE - 1))  \r\n");
            break;
        }

		len = euart_recv(EUART_FPGA, &euart3_buf[euart3_tail], EUART_RXALL);
//		hexDump("FPGA[FPGA_recv]", (void *)&euart3_buf[euart3_tail], 46);
		euart3_tail += len;

		for(i=0;i<euart3_tail-1;i++)
		{
			if((0xEB == euart3_buf[i]) && (0x90 == euart3_buf[i+1]))
			{
				euart3_head = 0x8000 | i;
				break;
			}
			// i 定义为 uint16 的，防止在 emif 设备没有接的情况下，获取的数据长度为随机值大于 255， 则 uint8 i 最大到255，在 ++ 则会从 0 开始重新累加，则会一直在for循环内
			//sci_printf("\r\n For For For euart3_tail=%d i=%d\r\n", euart3_tail, i);
		}

		if(0 == (euart3_head & 0x8000))
		{
			break;
		}

		euart3_head = euart3_head & 0x7FFF;

		if((euart3_tail - euart3_head) < 8)
		{
			break;
		}


#if 0
        i = euart3_buf[euart3_head+2];
        j = euart3_buf[euart3_head+4];

		msg_len = (euart3_buf[euart3_head+6] << 8) | (euart3_buf[euart3_head+7]); //FPGA 遥测不是 EPDU 包头
		msg_len = XY_422_DLE_LEN + EPDU_HEAD_LEN + msg_len + 1 + XY_422_CHK_LEN; //FPGA 遥测包里的数据长度就是实际数据域的长度，长度不用做 +1 处理
#else
        msg_len = (euart3_buf[euart3_head+3]); //FPGA 遥测不是 EPDU 包头
        msg_len = XY_422_DLE_LEN + 1 + 1 + msg_len + 1; //FPGA 遥测包里的数据长度就是实际数据域的长度，长度不用做 +1 处理,【 EB, 90,1字节指令码, 1字节长度， 1字节校验】
#endif
		len = (euart3_tail - euart3_head);

////		chk_orig = (euart3_buf[euart3_head+msg_len-2] << 8) | (euart3_buf[euart3_head+msg_len-1]);

//		if ((0x00 == (i & 0xE8)) && (0xC0 == (j & 0xC0)) && msg_len < 512)
////        if ((0x00 == (i & 0xE8))  && msg_len < 512)
		if (msg_len < 512)
		{
			if(len < msg_len)
			{
				break;
			}
			//obdc_bb_relay_uart_parser(&euart3_buf[euart3_head], msg_len);

			fpga_uart_recv_parser(&euart3_buf[euart3_head], msg_len);

//            memcpy(g_fpga_tm_data.all, &euart3_buf[euart3_head], msg_len); //

//          hexDump("FPGA[FPGA]", (void *)g_fpga_tm_data.all, msg_len);

            len = len - msg_len;
			if(len)
			{
				memcpy(&euart3_buf, &euart3_buf[euart3_head+msg_len], len);
			}
		}
		else
		{
			memcpy(&euart3_buf, &euart3_buf[euart3_head+1], len);
		}

		euart3_head = 0;
		euart3_tail = len;
	} while(0);

	return 0;
}
/*
int rs422_3_fpga_route()
{
    int32_t len = 0;
//  uint16_t chk_orig, msg_len = 0;
//  uint8_t i, j;
    uint8_t buf[256] = {0, };
    do {
        len = euart_rxfifo_len(EUART_RS422_3);
        if(len == 0)
        {
            break;
        }
        len = euart_recv(EUART_RS422_3, buf, EUART_RXALL);
        euart_send(EUART_FPGA, buf, len);
    } while(0);
    return 0;
}

int fpga_rs422_3_route()
{
    int32_t len = 0;
    uint16_t chk_orig, msg_len = 0;
    uint8_t i, j;
    uint8_t buf[256] = {0, };
    do {
        len = euart_rxfifo_len(EUART_FPGA);
        if(len == 0)
        {
            break;
        }
        len = euart_recv(EUART_FPGA, &buf, EUART_RXALL);
        euart_send(EUART_RS422_3, &buf, len);
    } while(0);
    return 0;
}
*/
void SmuMainBefore(void)
{
    uint16_t x_angle, y_angle;
//    uint16_t Tmpengaa_freq, Tmpengaa_step;

//    float TmpMrdrRadio_fai_cmd = 10.0;
//    float TmpMrdrRadio_theta_cmd = 10.0;

#if 1
    //暂时关闭，由于没有 emif FPGA 硬件，测试发现频繁读写地址会导致 MCU 异常
   yc_fpga_send(0xAAAA); //轮询发送 读 遥测指令 [FPGA]
#endif

    //g_fpga_tm_data.all;
#if 0
    x_angle = ((yc_fpga[8] << 8)  | yc_fpga[9]);//X轴电机实际角度
    y_angle = ((yc_fpga[10] << 8) | yc_fpga[11]);//Y轴电机实际角度
#else
    x_angle = g_fpga_tm_data.bits.X_ActualAngle; //((yc_fpga[8] << 8)  | yc_fpga[9]);//X轴电机实际角度
    y_angle = g_fpga_tm_data.bits.Y_ActualAngle; //((yc_fpga[10] << 8) | yc_fpga[11]);//Y轴电机实际角度
#endif
//    sci_printf("\r\nget fpga x,y [before] x_angle=%ld  y_angle=%ld \r\n", x_angle, y_angle);

/*
    //读取 FPGA X轴电机期望 频率, X轴电机期望 步数

    sci_printf("yc_fpga[16-17]=0x%02X  0x%02X\r\n", yc_fpga[16], yc_fpga[17] );
    Tmpengaa_freq = ((yc_fpga[16] << 8)  | yc_fpga[17]);
    Tmpengaa_step = ((yc_fpga[22] << 8)  | yc_fpga[23]);
    sci_printf("X Tmpengaa_freq=%f\r\n", (((float)(Tmpengaa_freq))*0.00390625));//X轴电机期望 频率
    sci_printf("X Tmpengaa_step=%f\r\n", (((float)(x_angle))*0.0054931640625));//X轴电机期望 步数
*/

    /* 采集更新 */
#if 0
    //For XY_03   Y->fai  X->theta
    MrCollectUpdate((float)(y_angle*0.0054931640625), (float)(x_angle*0.0054931640625));//传送 x, y 电机实际角度
#else
    //For KL    X->fai  Y->theta
    MrCollectUpdate((float)(x_angle*0.0054931640625), (float)(y_angle*0.0054931640625));//传送 x, y 电机实际角度
#endif
    sci_printf("\r\nget fpga x,y [after] x_angle=%f y_angle=%f \r\n",(float)(x_angle*0.0054931640625), (float)(y_angle*0.0054931640625));

    sci_printf("QV_X_State: 0x%X QV_Y_State: 0x%X\r\n", g_fpga_tm_data.bits.QV_X.Bits.State, g_fpga_tm_data.bits.QV_X.Bits.State);
}
#if 0
void SmuMainAfter()
{
    uint16_t engaa_freq, engaa_step;
    uint16_t engbb_freq, engbb_step;

    uint8_t buf_fpga_test[12] = {0};
    uint16_t epdu_calc, epdu_calc_get;

    //读取结构体获取相关数据，
    MrEngOutFetch(&msg);

//    sci_printf("MrdrCollect.fai_m_xb=%f , MrdrCollect.theta_m_xb=%f\r\n", MrdrCollect.fai_m_xb, MrdrCollect.theta_m_xb);
//    sci_printf("XXXXX = %d   %f  %f  %d\r\n", msg.engaa_dir, msg.engaa_freq, msg.engaa_step, msg.engaa_mode);
//    sci_printf("YYYYY = %d   %f  %f  %d\r\n", msg.engbb_dir, msg.engbb_freq, msg.engbb_step, msg.engbb_mode);

    //计算 频率, 步数
    engaa_freq = (uint16_t)(msg.engaa_freq * 256);
    engaa_step = (uint16_t)(msg.engaa_step);

    //计算 频率, 步数
    engbb_freq = (uint16_t)(msg.engbb_freq * 256);
    engbb_step = (uint16_t)(msg.engbb_step);

//    if(0 == msg.eng_f_bb)
    {
        /* Y轴 */
        buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
        buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
        //if(msg.engaa_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        if(msg.engbb_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        {
//            msg.eng_f_bb = 1;//不需要一直进入发送
            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xB2;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
        //else if(msg.engaa_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        else if(msg.engbb_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        {
            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xB3;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
        else    /* 电机的速度模式 */
        {
    //        sci_printf("YYYYY Speed Mode\r\n");

            if(msg.engbb_dir == ENG_DIR_POS)    /* 正向 */
            {
                buf_fpga_test[4]=0x0E;
                buf_fpga_test[5] = 0xB6; //正向
                buf_fpga_test[6]= (engbb_freq >> 8) & 0xFF ; buf_fpga_test[7]= engbb_freq & 0xFF; //频率
                buf_fpga_test[8]= (engbb_step >> 8) & 0xFF ; buf_fpga_test[9]=engbb_step & 0xFF; //步数
            }
            else
            {
                buf_fpga_test[4]=0x0E;
                buf_fpga_test[5] = 0xB7; //反向
                buf_fpga_test[6]= (engbb_freq >> 8) & 0xFF ; buf_fpga_test[7]= engbb_freq & 0xFF; //频率
                buf_fpga_test[8]= (engbb_step >> 8) & 0xFF ; buf_fpga_test[9]=engbb_step & 0xFF; //步数
            }
        }

        epdu_calc = GSPP_checksum_Fpga(&buf_fpga_test[2], 8);
        buf_fpga_test[10] = epdu_calc & 0xFF;

        euart_send(EUART_FPGA, buf_fpga_test, 11);

        hexDump("FPGA [ Y ] ", (void *)buf_fpga_test, 11);
    }

//    if(0 == msg.eng_f_aa)
    {
        /* X轴 */
        buf_fpga_test[0]=0xEB;buf_fpga_test[1]=0x90;
        buf_fpga_test[2]=0x02;buf_fpga_test[3]=0x06;
    //    if(msg.engbb_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        if(msg.engaa_mode == ENG_MODE_STANDBY)     /* 电机的待机模式 */
        {
//            MrdrEngOut.eng_f_aa = 1; //不需要一直进入发送
            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xA2;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
    //    else if(msg.engbb_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        else if(msg.engaa_mode == ENG_MODE_KEEP)    /* 电机的保持模式 */
        {
            buf_fpga_test[4]=  0x0E;
            buf_fpga_test[5] = 0xA3;
            buf_fpga_test[6]=0x00;buf_fpga_test[7]=0x00;
            buf_fpga_test[8]=0xAA;buf_fpga_test[9]=0xAA;
        }
        else    /* 电机的速度模式 */
        {
    //        sci_printf("XXXXXX Speed Mode\r\n");

            if(msg.engaa_dir == ENG_DIR_POS)    /* 正向 */
            {
                buf_fpga_test[4]=0x0E;
                buf_fpga_test[5] = 0xA6; //正向
                buf_fpga_test[6]= (engaa_freq >> 8) & 0xFF ; buf_fpga_test[7]= engaa_freq & 0xFF; //频率
                buf_fpga_test[8]= (engaa_step >> 8) & 0xFF ; buf_fpga_test[9]=engaa_step & 0xFF; //步数
            }
            else
            {
                buf_fpga_test[4]=0x0E;
                buf_fpga_test[5] = 0xA7; //反向
                buf_fpga_test[6]= (engaa_freq >> 8) & 0xFF ; buf_fpga_test[7]= engaa_freq & 0xFF; //频率
                buf_fpga_test[8]= (engaa_step >> 8) & 0xFF ; buf_fpga_test[9]=engaa_step & 0xFF; //步数
            }
        }

        epdu_calc = GSPP_checksum_Fpga(&buf_fpga_test[2], 8);
        buf_fpga_test[10] = epdu_calc & 0xFF;

        euart_send(EUART_FPGA, buf_fpga_test, 11);

//        hexDump("FPGA [ X ] ", (void *)buf_fpga_test, 11);
    }
}
#endif

void readMram1_setFaiThetaZero(void)
{
    uint16_t readVal = 0;
    volatile uint32_t* addrPtr = (uint32_t*)MRAM1_BASE_ADDRESS;
    uint8_t fai_theta_zero[12] = {0x0};
    static uint8_t w_flag = 0;

    readVal = *(addrPtr);
    if((0xEB90 == readVal) && (0 == w_flag))
    {
        sci_printf("\r\n#### Set  fai_zero & theta_zero ####\r\n");
#if 0
        memset(&fai_theta_zero, 0x00, sizeof(fai_theta_zero));
        //02 B0 C0 09 00 05 90 6A 3E 80 46 50
        fai_theta_zero[0] = 0x02;fai_theta_zero[1] = 0xB0;
        fai_theta_zero[2] = 0xC0;fai_theta_zero[3] = 0x09;
        fai_theta_zero[4] = 0x00;fai_theta_zero[5] = 0x05;
        fai_theta_zero[6] = 0x90;fai_theta_zero[7] = 0x6A;

        readVal = *(addrPtr+1);
        fai_theta_zero[8] = (readVal >> 8) & 0xFF;fai_theta_zero[9] = readVal & 0xFF;//fai 方位角
        readVal = *(addrPtr+2);
        fai_theta_zero[10] =(readVal >> 8) & 0xFF;fai_theta_zero[11] = readVal & 0xFF;//theta 俯仰角

        hexDump("MRAM_BUF=[] ", (void *)fai_theta_zero, 12);

        /* 入队列 */
        MrEnqueue(fai_theta_zero);
#else
        readVal = *(addrPtr + 1);
        MrdrParam.fai_zero   = (double)readVal * 0.01;

        readVal = *(addrPtr + 2);
        MrdrParam.theta_zero = (double)readVal * 0.01;
#endif
        w_flag = 1;
    }
}

void fpga_tc_18b20_id_init(uint8_t flag)
{
    static const uint8_t buf_18b20_A[34] = {
        0xEB, 0x90, 0x02, 0x1C, 0x0E, 0x03, 0x00, 0x01,
        0x2F, 0x00, 0x00, 0x0F, 0x50, 0xD3, 0xB8, 0x28,
        0xD1, 0x00, 0x00, 0x0F, 0x50, 0xD0, 0xAD, 0x28,
        0x5B, 0x00, 0x00, 0x0F, 0x25, 0x7D, 0x24, 0x28,
        0x00}; // EB 90 + 33字节

    static const uint8_t buf_18b20_B[34] = {
        0xEB, 0x90, 0x02, 0x1C, 0x0E, 0x03, 0x00, 0x01,
        0x9C, 0x00, 0x00, 0x0F, 0x50, 0xD6, 0x46, 0x28,
        0xA8, 0x00, 0x00, 0x0F, 0x50, 0x77, 0xEF, 0x28,
        0xB7, 0x00, 0x00, 0x0F, 0x25, 0xBC, 0xB2, 0x28,
        0x00}; // EB 90 + 33字节

    uint8_t buf_18b20[34];

    const uint8_t *selected_buf = (flag == 0) ? buf_18b20_A : buf_18b20_B; //0 主, 1 备

    memcpy(buf_18b20, selected_buf, sizeof(buf_18b20));

    // 计算校验和
    buf_18b20[32] = GSPP_checksum_Fpga(&buf_18b20[2], 30) & 0xFF;

//    hexDump("FPGA_18B20 ", buf_18b20, 33);
    euart_send(EUART_FPGA, buf_18b20, 33);
}

uint8_t g_send_slow_tm_data_flag = 0;
//uint16_t g_slow_tm_buf_test[105] = {0x00};
extern uint16_t g_tx_fifo_len;
void thread_1(void)
{
	uint16_t i=0;
	uint32_t currentTick = 0;
	uint32_t elapsedTime = 0;
//	uint8_t yc_fpga_tmp[256]={0};

    euart1_head = 0;
    euart1_tail = 0;
    euart2_head = 0;
    euart2_tail = 0;
    euart3_head = 0;
    euart3_tail = 0;

#if 1
//	euart_intr_init();
    euart_init(EUART_RS422_1, EUART_BAUD_921600, EUART_PRTY_ODD ,EUART_STOP_1);  // 上注
	euart_init(EUART_RS422_2, EUART_BAUD_115200, EUART_PRTY_ODD, EUART_STOP_1);  // pps
    euart_init(EUART_RS422_3, EUART_BAUD_115200, EUART_PRTY_ODD, EUART_STOP_1);  // 极值电压
    euart_init(EUART_RS422_4, EUART_BAUD_115200, EUART_PRTY_ODD, EUART_STOP_1);  // 极值电压
    euart_init(EUART_FPGA   , EUART_BAUD_230400, EUART_PRTY_EVEN,EUART_STOP_1);  // FPGA

    rtiDelay_ms(2);
    xy_motor_init();//电机初始化一些参数

#endif
	do {
#if 1
	    // 获取当前 tick 值
	    currentTick = rtiGetMyTick(rtiCOMPARE0);

	    gioToggleBit(gioPORTA, 5);
	    if(0xFF == uart_recv_cnt)
	        uart_recv_cnt = 0;

        if(0xFF == uart_send_cnt)
            uart_recv_cnt = 0;

//        rtiDelay_ms(100);

        // 计算经过的时间（毫秒）
        elapsedTime = (currentTick - lastExecutionTick) / TICKS_PER_MS; //TICKS_PER_MS; //(1000*10) 1ms

        // 检查是否达到执行间隔
        if(elapsedTime >= EXECUTION_INTERVAL_MS)
        {
            lastExecutionTick = currentTick;
//            sci_printf("\r\n ...... MrMain ...... ...... MrMain ......\r\n");

            SmuMainBefore(); //FPGA 遥测 //放到定时器中断里
            rtiDelay_ms(2);
            yc_fpga_send(0xBBBB); //轮询发送 读 遥测指令 [FPGA]
            rtiDelay_ms(2);

            MrMain();

            sci_printf("============= g_fpga_uart_recv_aa = [ %d ] [FPGA:CTRL_REG[0x%X]]\r\n" ,g_fpga_uart_recv_aa, emif_fpga_read((FPGA_EUART_REG_BASE + (UART_CTRL(EUART_FPGA)) & 0x0000FFFF)) );
            sci_printf("[parser] g_fpga_uart_recv_len = %d\r\n", g_fpga_uart_recv_len);
            sci_printf("[Read] g_u8_fpga_recv_len = %d\r\n", g_u8_fpga_recv_len);

//            hexDump("FPGA[FPGA_recv=0A]", (void *)&euart3_buf[euart3_tail], 49);
            sci_printf("\r\nTime= ");
            for(i=0; i< 6; i++)
                sci_printf("%02X", g_str_fast_tm_data.tm.time_tm.now_time[i]);
            sci_printf("\r\n");

            sci_printf("MrdrRadio->t0_ms_double =%f  MrdrRadio->t0_ms=0x%lX\r\n", MrdrRadio.t0_ms_double, MrdrRadio.t0_ms);

        }

        rtiDelay_ms(5);
    #if 0
        if(g_send_slow_tm_data_flag)
        {
            g_send_slow_tm_data_flag = 0;
        #if 1
//            fpga_1553B_read_mem_block_test(SUBADDR3_SLOWTM_PTR,104, g_slow_tm_buf_test);
            {
                for (i = 0; i < 104; i++)
                {
                    sci_printf("0x%04X ", g_str_slow_tm_data.val[i]);  // 宽度为6，右对齐
                    //sci_printf("0x%04X ", g_slow_tm_buf_test[i]);  // 宽度为6，右对齐

                    // 每8个数据换行，注意：i从0开始，所以是(i+1)%8
                    if ((i + 1) % 8 == 0)
                    {
                        sci_printf("\r\n");
                    }
                }
            }

        #endif
        }
    #endif

#endif

#if 1
//        sci_printf("Thread ...... ### GL_WDT_CNT = %d###\r\n", GL_WDT_CNT);
//        sci_printf("[Main]### send_data_to_pc_end=%d send_data_to_pc_start=%d g_1553b_mode_test_rt_isr[tm]=%d  g_u8_1s_timer=%d\r\n", g_1553b_mode_test_send, g_1553b_mode_test_send_start, g_1553b_mode_test_rt_isr, g_u8_1s_timer);
//        sci_printf("[Main]### [rt_isr]fast_state=%d, [rt_isr]slow_state=%d\r\n", g_1553b_mode_test_fast_state, g_1553b_mode_test_slow_state);
//        for(i=0;i<0x500000;i++);
      //  sci_printf("[Main] ### [rt_isr] msg_val_INT =0x%04X subaddr2_2_isr=%d tc_recv\r=%d\n", msg_val_INT, g_1553b_subaddr2_2_isr, g_1553b_mode_test_tc_recv);
      //  sci_printf("[Main] ### [Slow Pak_num] g_str_slow_tm_data.tm.board_tm.pkg_num = %d\n", g_str_slow_tm_data.tm.board_tm.pkg_num);
//        sci_printf("[Main] ### [rt_isr]fast_state=%d, [rt_isr]slow_state=%d [rt_isr]long_state=%d\r\n", g_1553b_mode_test_fast_state, g_1553b_mode_test_slow_state, g_1553b_mode_test_long_state);

/*
        SmuMainBefore(); //FPGA 遥测 //放到定时器中断里
        rtiDelay_ms(2);
        yc_fpga_send(0xBBBB); //轮询发送 读 遥测指令 [FPGA]
        rtiDelay_ms(2);
*/

        tc_proc(); //1553B 解析

        if(g_emif_update_raw_crc_INT)
        {
            g_emif_update_raw_crc_INT = 0;
            emif_update_raw_crc();
        }
//        MrMain();

//        tm_slow_packed();
//        tm_fast_packed();

        mcu_update();
//        rtiDelay_ms(100);

//        sci_printf("g_fpga_recv_check = %d\r\n", g_fpga_recv_check);
#endif
	} while(1);

//	wait_forever();
}
#if 0
int parse_string(const char *buffer)
{
	char oper, operand1 = buffer[0];
	uint16_t data_16, gioa;
	uint32_t addr_16;

	uint32_t addr_32, data_32;
	switch(operand1)
	{
		case 'w':
			sscanf(buffer,"%c 0x%x 0x%hx", &oper, &addr_16, &data_16);
			emif_fpga_write(addr_16, data_16);
			sci_printf("WRITE TO  0x%06X, DATA:0x%04X\r\n", addr_16, data_16);
			break;
		case 'r':
			sscanf(buffer,"%c 0x%x", &oper, &addr_16);
			data_16 = emif_fpga_read(addr_16);
			sci_printf("READ FROM 0x%06X, DATA:0x%04X\r\n", addr_16, data_16);
			break;
		case 's':
			sscanf(buffer,"%c 0x%x 0x%x", &oper, &addr_32, &data_32);
			emif_fpga_32_write(addr_32, data_32);
			sci_printf("WRITE TO  0x%06X, DATA:0x%08X\r\n", addr_32, data_32);
			break;
		case 'g':
			sscanf(buffer,"%c 0x%x", &oper, &addr_32);
			data_32 = emif_fpga_32_read(addr_32);
			sci_printf("READ FROM 0x%06X, DATA:0x%08X\r\n", addr_32, data_32);
			break;
		case 'i':
			gioa = gioGetPort(gioPORTA);
			sci_printf("GIOA:0x%02X\r\n", gioa);
			break;
		default:
			break;
	}

	return 0;
}

void emif_test( void )
{
	char rx_buffer[32] = {0,};
	char rx_data;
	uint8_t i = 0;

	memset(rx_buffer, 0x00, 32);
	do
	{
		rx_data = sciReceiveByte(UART);
		if(rx_data == '\n')
		{
			parse_string(rx_buffer);

			memset(rx_buffer, 0x00, 32);
			i = 0;
		}
		else
		{
			rx_buffer[i++] = rx_data;
		}

	} while(1);
}

#endif
slow_tm_t tmp_slow_data;

void rtiNotification(rtiBASE_t *rtiREG, uint32 notification)
{
    uint8_t i = 0,xor8_t = 0;
    GL_RTI_CNT++;
#if 1

    if(0 == (GL_RTI_CNT%100)) //0.1s
    {
        if(0 == g_wdt_flag)
        {
            gioToggleBit(gioPORTA, 5); // watch dog // gioToggleBit(gioPORTA, 5);
            g_wdt_flag = 1;
        }
        else if(i < 3) //防止其他函数有阻塞操作占用时间，忽略标志位 在 300ms内 继续喂狗，300 ms 后 停止喂狗，
        {
            gioToggleBit(gioPORTA, 5); // watch dog // gioToggleBit(gioPORTA, 5);
            i++;
        }
    }

    if(0 == (GL_RTI_CNT%500)) //0.5s
    {
        tm_fast_packed();

        //0.5s发送快遥
        g_str_fast_tm_data.tm.eng_tm.pkg_num++;
        g_str_fast_tm_data.tm.eng_tm.xor_check = 0;
        g_str_fast_tm_data.tm.time_tm.xor_check = 0;

#if 1
        // 校验暂时不添加
        xor8_t = 0;
        for(i = 3; i < 9; i++) //如果 应用数据是 单字节的话(不算校验), 这样的话第二次计算的校验值是不正确的，把之前的校验值也添加计算了 [之前计算方式]
        {
            if(11 == i) // 最后一包 uint16数据，只有1字节是应用数据，一字节存放 1字节校验值
            {
                xor8_t ^= g_str_fast_tm_data.val[i]>>8;
            }
            else
            {
                xor8_t ^= g_str_fast_tm_data.val[i]>>8;
                xor8_t ^= g_str_fast_tm_data.val[i]&0x00ff;
            }
        }
        g_str_fast_tm_data.tm.eng_tm.xor_check = xor8_t;

        for(i = 15; i < 22; i++) //应用数据是 双字节 (不算校验)  第 22 个 uint16 存放 校验值
        {
            g_str_fast_tm_data.tm.time_tm.xor_check ^= g_str_fast_tm_data.val[i];

        }
#endif
//        send_data_to_bc(g_str_fast_tm_data.val,19,0x66);
        send_data_to_bc(g_str_fast_tm_data.val,23,0x66);

    }

    if(0 == (GL_RTI_CNT%1000))// 1s
    {
        //中断处理函数里不要打印，会中断异常, 添加喂狗操作
//        gioToggleBit(gioPORTA, 5); //watch dog
        GL_RTI_CNT = 0;
        GL_WDT_CNT++;
        g_u8_1s_timer++;

        if(EngOpenFlag.time_start)
            EngOpenFlag.time_cnt++;
    }

    if(2 == g_u8_1s_timer) //2s
    {
        g_u8_1s_timer = 0;


        g_str_slow_tm_data.tm.board_tm.pkg_num++;// 计数先加
#if 0
        memcpy(&tmp_slow_data, &g_str_slow_tm_data, sizeof(slow_tm_t)); //定义中间变量，防止数据被更新

        //2s发送慢遥
        //tmp_slow_data.tm.board_tm.pkg_num++;
        tmp_slow_data.tm.board_tm.xor_check = 0;
        tmp_slow_data.tm.sys_tm.xor_check = 0;
//        g_str_slow_tm_data.tm.ver_tm.xor_check = 0; //暂时没有添加 校验值
#if 1
        //校验暂时不添加
        for(i = 3; i < 8; i++) //10 Bytes
            tmp_slow_data.tm.board_tm.xor_check ^= tmp_slow_data.val[i];

        for(i = 12; i < 100; i++)
            tmp_slow_data.tm.sys_tm.xor_check ^= tmp_slow_data.val[i];

        send_data_to_bc(tmp_slow_data.val,104,0x33);


#endif
#else
        tm_slow_packed(); //更新数据, 到时间在调用，防止数据一直更新，轮询
        g_str_slow_tm_data.tm.board_tm.xor_check = 0;
        g_str_slow_tm_data.tm.sys_tm.xor_check = 0;

        for(i = 3; i < 8; i++) //10 Bytes
            g_str_slow_tm_data.tm.board_tm.xor_check ^= g_str_slow_tm_data.val[i];

        for(i = 12; i < 99; i++) //uint16 12开始~98 【共 87 个 uint16 -> 174 字节】
            g_str_slow_tm_data.tm.sys_tm.xor_check ^= g_str_slow_tm_data.val[i];

        send_data_to_bc(g_str_slow_tm_data.val,104,0x33);

        g_send_slow_tm_data_flag = 1;
#endif

    }

    if(g_u8_update_sta == 0x33)
    {
        rs422_image_recv();
    }

    if(0x11 == g_fpga_uart_recv_sta)
    {
        g_fpga_uart_recv_sta = 0x00;
        fpga_internal_uart_recv();
    }
#endif
}

void gioNotification(gioPORT_t *port, uint32 bit)
{
    if (port == gioPORTA) {
        switch (bit) {
        case 3U:
            //sci_printf("3\r\n");
            break;
        case 4U:
            //sci_printf("4\r\n");
            // 调试 暂时关闭
            rt_isr(); //gpioA[4] 1553B 中断
//            GL_INT_CNT ++;
            break;
        default:
            break;
        }
    }
}



void main(void)
{
	uint32_t i=0, j = 0;
    uint16_t readVal = 0;
//    volatile uint32_t* addrPtr = (uint32_t*)MRAM1_BASE_ADDRESS;
//    volatile uint32_t* addrPtr_t = (uint32_t*)IMAGE_ADDR0;

//    for(i=0;i<0x2000000;i++); // 防止 FPGA 没有准备好

#if 0
	_mpuInit_(); //单独app 调试时需要添加，有 Bootloader 则不需要添加
#endif

    rtiInit();
    gioInit();
    gioSetDirection(gioPORTA, 0x20); //GIOA[5] = OUTPUT watch dog
    gioToggleBit(gioPORTA, 5); // watch dog
    hetInit();
    sciInit();
    gioToggleBit(gioPORTA, 5); // watch dog
	emif_ASYNC1Init();
	gioToggleBit(gioPORTA, 5); // watch dog
	emif_ASYNC2Init();
	gioToggleBit(gioPORTA, 5); // watch dog
	emif_ASYNC3Init();
	gioToggleBit(gioPORTA, 5); // watch dog
    sci_printf("\r\n Init ... \r\n");


//    g_1553b_mode_test_send = 0;
//    g_1553b_mode_test_rt_isr = 0;
//    g_1553b_mode_test_send_start = 0;

    g_1553b_subaddr2_2_isr = 0;
    g_1553b_mode_test_tc_recv = 0;
    g_1553b_mode_test_long_state = 0;
    msg_val_INT = 0x0;

    g_emif_update_raw_crc_INT = 1;
    MrdrEngFlag.eng_f_aa = 1; // 如果多步的话，则需要状态值
    MrdrEngFlag.eng_f_bb = 1;
    EngOpenFlag.time_start = 0;
    EngOpenFlag.time_cnt = 0;
    MrdrRect.search_cnt_cmd = 0;

//    sci_printf("\r\n MrdrEngFlag.eng_f_aa =%d MrdrEngFlag.eng_f_bb =%d \r\n", MrdrEngFlag.eng_f_aa, MrdrEngFlag.eng_f_bb);

    //gpio

    g_wdt_flag = 0;
    g_fpga_recv_check = 0;

    read_mram_data_to_str_init();

#if 1
    //rti
    /* Enable RTI Compare 0 interrupt notification */
    rtiEnableNotification(rtiREG1,rtiNOTIFICATION_COMPARE0);
    _enable_IRQ_interrupt_();
#endif

    gioToggleBit(gioPORTA, 5); // watch dog
    /* Start RTI Counter Block 0 */
    rtiStartCounter(rtiREG1,rtiCOUNTER_BLOCK0);

    //for(i=0;i<0x600000;i++); // 防止 1553B 设备没有准备好
    gioToggleBit(gioPORTA, 5); // watch dog

    sci_printf("\r\n--main start--\r\n", j);

#if 0
    for(i = 0; i < 7; i++)
    {
        readVal = *(addrPtr + i);
        sci_printf("\r\nreading[after] 0x%04X, from address 0x%08X - \r\n", readVal, addrPtr + i);
    }
#endif

    sci_printf("\r\nBoard is ready... WDOG [KL [LC4357] V0.01 2025-09-18-----]\r\n");

    init_1553B();
    tctm_data_init();
    gioToggleBit(gioPORTA, 5);
    thread_1();
}
