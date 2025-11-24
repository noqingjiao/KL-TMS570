#ifndef __XY_EUART_H__
#define __XY_EUART_H__
//#include "HL_sci.h"
#include "sci_printf.h"

#define FPGA_BASE_ADDR				0x68000000
#define FPGA_EUART_REG_BASE			0x0000
#define FPGA_EUART_REG_SIZE			0xFFFF
#define FPGA_EUART_CHN_SIZE			0x10
#define FPGA_EUART_NUM_CHAN			16

/*
//FPGA 此版本没有使用
#define EUART_IMR					(0x00) //中断屏蔽寄存器
#define EUART_IIR					(0x01) //中断标识寄存器
#define EUART_IER					(0x02) //中断使能寄存器
*/

// N 为 UART 通道号，从 0 开始， 和 FPGA 寄存器里的 N 不一样
// 根据 FPGA UART通道号定义，此处通道号 N = 0 则为定义 rs422_1
// 延续以前的写法，方便扩展
#define UART_BASE(N)				(0x10 + ((N) * FPGA_EUART_CHN_SIZE))
//#define UART_BASE(N)                (((N) * FPGA_EUART_CHN_SIZE)) //或者直接使用此定义

#define UART_CTRL(N)				(UART_BASE(N) + 0x00)
#define UART_TX_INTD(N)				(UART_BASE(N) + 0x04)
#define UART_RX_INTD(N)             (UART_BASE(N) + 0x06)
#define UART_TX_STAT(N)				(UART_BASE(N) + 0x08)
#define UART_RX_STAT(N)             (UART_BASE(N) + 0x0A)
#define UART_DATA(N)				(UART_BASE(N) + 0x0C)

#define EUART_PRTY_NONE				0x0
#define EUART_PRTY_EVEN				0x2
#define EUART_PRTY_ODD				0x3

#define EUART_STOP_1				0x0
#define EUART_STOP_1HALF			0x1
#define EUART_STOP_2				0x2

#ifndef ENABLE
#define ENABLE						1
#endif
#ifndef DISABLE
#define DISABLE						0
#endif

#define EUART_INTR_SET				0xACDC
#define EUART_INTR_NULL				0xDEAD

#define SWFIFO_DEFAULT_ON

typedef enum {
	EUART_BAUD_9600 = 0x00	,
	EUART_BAUD_19200		,
	EUART_BAUD_38400		,
	EUART_BAUD_57600		,
	EUART_BAUD_115200		,
	EUART_BAUD_230400		,
	EUART_BAUD_460800		,
	EUART_BAUD_500000		,
	EUART_BAUD_921600		,
	EUART_BAUD_1000000		,
} euart_drv_baud_set;

typedef enum {
	EUART_RS422_1 = 0x00	, // 上注
	EUART_RS422_2			, // pps
    EUART_RS422_3           , // 极值电压
    EUART_RS422_4           , // 极值电压
	EUART_FPGA				, // FPGA <-> MCU 内部通讯

} euart_num;

#define EUART_HWFIFO_TXLEN		512
#define EUART_HWFIFO_RXLEN		512
#define EUART_COUNT_MAX			3

struct gs2c_euart_ctrl_bits {	// bit description
 //寄存器高位
    uint16_t rsvd00:1;      // 保留位
    uint16_t TxBR:1;        // tx_fifo 复位
	uint16_t TxEN:1;        // tx 使能
	uint16_t RxBR:1;        // rx_fifo 复位
	uint16_t RxEN:1;        // rx 使能
	uint16_t rsvd01:1;      // 保留位
	uint16_t UART_RST:1;    // 串口复位
	uint16_t UART_LBK:1;    // 自回环模式
	uint16_t PRTY_ENA:1;    // 校验使能
	uint16_t PRTY_SEL:1;    // 奇偶校验
	uint16_t STOP_SEL:2;    // 停止位
	uint16_t BAUD_SEL:4;    // 波特率
//寄存器低位
};
typedef struct gs2c_euart_ctrl_bits gs2c_euart_ctrl_reg;

typedef union {
    uint16_t val;
    gs2c_euart_ctrl_reg reg_w;
    gs2c_euart_ctrl_reg reg_r;
} gs2c_euart_ctrl;

struct gs2c_euart_tx_intd_bits {	// bit description
	uint16_t TxINT_DEPTH:16;        // 中断深度寄存器 ，发送缓存中断触发深度
};
typedef struct gs2c_euart_tx_intd_bits gs2c_euart_tx_intd_reg;

struct gs2c_euart_rx_intd_bits {   // bit description
    uint16_t RxINT_DEPTH:16;      // 中断深度寄存器 ，接收缓存中断触发深度
};
typedef struct gs2c_euart_rx_intd_bits gs2c_euart_rx_intd_reg;


typedef union {
    uint16_t val;
    gs2c_euart_tx_intd_reg reg_w;
    gs2c_euart_tx_intd_reg reg_r;
} gs2c_euart_tx_intd;


typedef union {
    uint16_t val;
    gs2c_euart_rx_intd_reg reg_w;
    gs2c_euart_rx_intd_reg reg_r;
} gs2c_euart_rx_intd;

struct gs2c_euart_tx_stat_bits {	// bit description
    uint16_t TxFUL:1;   // 发送满标志
    uint16_t TxCNT:15;  // 发送 fifo 数据个数
};
typedef struct gs2c_euart_tx_stat_bits gs2c_euart_tx_stat_reg;

struct gs2c_euart_rx_stat_bits {   // bit description
    uint16_t RxFUL:1;   // 接收满标志
    uint16_t RxCNT:15;  // 接收 fifo 数据个数
};
typedef struct gs2c_euart_rx_stat_bits gs2c_euart_rx_stat_reg;

typedef union {
    uint16_t val;
    gs2c_euart_tx_stat_reg reg_r;
} gs2c_euart_tx_stat;

typedef union {
    uint16_t val;
    gs2c_euart_rx_stat_reg reg_r;
} gs2c_euart_rx_stat;

struct gs2c_euart_data_bits {	// bit description
    uint16_t rsvd00:8;  // 保留位
    uint16_t data:8;    // 数据
};
typedef struct gs2c_euart_data_bits gs2c_euart_data_reg;

typedef union {
    uint16_t val;
    gs2c_euart_data_reg reg_w;
    uint16_t reg_r;
} gs2c_euart_data;



void inline my_usleep( void );
void inline wait_forever( void );

uint16_t crc16_emif_unaligned(volatile uint32_t* data, uint32_t byte_len);
void copy_unaligned_data(volatile uint32_t* src_word, volatile uint32_t* dest_word, uint32_t byte_len);
uint8_t check_data(volatile uint32_t* src_word, volatile uint32_t* dest_word, uint32_t byte_len);

//#define UART sciREG
#define MAX_BUFFER_LEN 512

uint16_t emif_fpga_read(uint32_t addr);
void emif_fpga_write(uint32_t addr, uint16_t data);
uint32_t emif_fpga_32_read(uint32_t addr);
void emif_fpga_32_write(uint32_t addr, uint32_t data);

int32_t euart_intr_init( void );
int32_t euart_init(uint8_t chn, uint8_t baud, uint8_t prty, uint8_t stop);
uint32_t euart_rxfifo_len(uint8_t chn);
uint32_t euart_recv(uint8_t chn, uint8_t* buf, const uint16_t len);
uint32_t euart_send(uint8_t chn, uint8_t* buf, const uint16_t len);
uint32_t fpga_send(uint8_t chn, uint8_t* buf, const uint16_t len);
//void rst_euart_rxfifo_len(uint8_t chn);

#endif
