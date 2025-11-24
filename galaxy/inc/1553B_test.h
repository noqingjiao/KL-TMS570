#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <tctm_1553B.h>
#include "sci_printf.h"

#define TMS570LC43

#if defined (RM57) || defined (TMS570LC43)
#include "HL_het.h"
#include "HL_emif.h"
#include "HL_gio.h"
#include "HL_sci.h"
#include "HL_system.h"
#include "HL_sys_common.h"
#include "HL_sys_core.h"
#include "HL_sys_mpu.h"
#else
#include "het.h"
#include "emif.h"
#include "sci.h"
#include "gio.h"
#include "system.h"
#include "sys_common.h"
#include "sys_core.h"
#include "sys_mpu.h"
#endif

//#define DEBUG

#ifdef DEBUG
#define DBG_1553B(x...)   sci_printf(x)
#else
#define DBG_1553B(x...)
#endif


extern uint16_t g_tx_vector_word_tmp;

#define FPGA_BASE_ADDR                  0x68000000
#define FPGA_1553B_REG_BASE             0x50000 // 0x30000 修改地址
#define MEM_BASE_ADDR                   0x2000

#define INT_MASK_REG                    0x00    // 中断屏蔽寄存器 （读/写）
#define CFG_REG1                        0x01    // 配置寄存器#1  （读/写）
#define CFG_REG2                        0x02    // 配置寄存器#2  （读/写）
#define START_RESET_REG                 0x03    // 启动/复位寄存器（写）
#define RT_STACK_POINTER_REG            0x03    // 非增强BC/RT命令栈指针寄存器/增强BC指令表指针寄存器（读）
#define RT_SUB_ADDR_CTRL_REG            0x04    // BC控制字/RT子地址控制字寄存器（读/写）
#define TIME_REG                        0x05    // 时标寄存器（读/写）
#define INT_STAT_REG                    0x06    // 中断状态寄存器#1（读）
#define CFG_REG3                        0x07    // 配置寄存器#3（读/写）
#define CFG_REG4                        0x08    // 配置寄存器#4（读/写）
#define CFG_REG5                        0x09    // 配置寄存器#5（读/写）
#define RT_DATA_STACK_ADDR_REG          0x0A    // RT/MT数据栈地址寄存器(读/写）
//#define                               0x0D    // 非增强BC消息帧时间/增强BC初始化指令指针 | RT上一个命令字/MT触发字寄存器（读/写）
#define RT_STAT_REG                     0x0E    // RT状态字寄存器（读）
#define RT_BIT_STATUS_REG               0x0F    // RT BIT 状态字寄存器（读）
#define TEST_REG0                       0x10    // 测试寄存器#0
#define CFG_REG6                        0x18    // 配置寄存器#6（读/写）
#define CFG_REG7                        0x19    // 配置寄存器#7（读/写）
#define INT_MASK_REG2                   0x1D    // 中断屏蔽寄存器#2 （读/写）
#define INT_STAT_REG2                   0x1E    // 中断状态寄存器#2（读）
#define INT_STAT_POINTER_REG            0x1F    // BC通用序列指针寄存器 / RT-MT中断状态序列指针寄存器（读/写）

/* RT MEM映射 */
#define RT_A_STACK_START             0x0000u    //栈区A的起始地址
#define RT_A_STACK_END               0x00ffu    //栈区A的结束地址
#define POINTER_A_STACK              0x0100u    //区域A栈指针（固定地址）
#define POINTER_B_STACK              0x0104u    //区域B栈指针（固定地址）
#define MODE_CODE_TABLE_STATR        0x0108u    //方式码选择性中断表起始地址
#define MODE_CODE_TABLE_END          0x010fu    //方式码选择性中断表结束地址
#define MODE_CODE_DATA_START         0x0110u    //方式码数据
#define LOOK_TABLE_A_START           0x0140u    //查询表A起始地址
#define LOOK_TABLE_A_END             0x01bfu    //查询表A结束地址
#define LOOK_TABLE_B_START           0x01C0u    //查询表B起始地址
#define LOOK_TABLE_B_END             0x023fu    //查询表B结束地址
#define BUSY_LOOK_TABLE_START        0x0240u    // 忙查询表起始地址
#define BUSY_LOOK_TABLE_END          0x0247u    // 忙查询表结束地址

#define DATA_BLOCK_BASE_ADDR_0       0x0260u    // 数据块0的起始地址
#define DATA_BLOCK_BASE_ADDR_1_4     0x0280u   // 数据块1-4的起始地址范围起始值
#define DATA_BLOCK_SIZE              0x001fu    // 每个地址块的大小
#define DATA_BLOCK_SPECIAL_ADDR_5    0x4000u  // 数据块5的起始地址


// 计算数据块x的起始地址
#define SIZE_RT_DATA_BLOCK 0x20                                                          // 数据块大小
#define ADDR_RT_DATA_BLOCK(n) ((((n) < 5) ? 0x0260 : 0x0400) + SIZE_RT_DATA_BLOCK * (n)) // 数据块地址


#define ILLEGAL_COMMAND_TABLE_START  0x0300u  //命令非法化表起始地址
#define ILLEGAL_COMMAND_TABLE_END    0x03ffu

#if 1
#define ADDR_MEM_QUERY_TABLE_A 0x0140U // 查询表 A 地址
#define ADDR_MEM_QUERY_TABLE_B 0x01C0U // 查询表 B 地址
#define SIZE_MEM_QUERY_TABLE 0x80U     // 查询表大小

#define ADDR_MEM_RX_BCST_SA(ch, n) (0x0140U + SIZE_MEM_QUERY_TABLE * (ch) + (n)) // 接收 (广播) 查询表:0140-015F [ch=0, A通道]  // 接收 (广播) 查询表:01C0-01DF [ch =1, B通道]
#define ADDR_MEM_TX_SA(ch, n) (0x0160U + SIZE_MEM_QUERY_TABLE * (ch) + (n))      // 发送查询表 : 0160-017F [ch=0, A通道] //发送查询表 : 01E0-01FF [ch=1, B通道]
#define ADDR_MEM_BCST_SA(ch, n) (0x0180U + SIZE_MEM_QUERY_TABLE * (uint16_t)(ch) + (uint16_t)(n))    // 广播查询表 (可选择):0180-019F [ch=0, A通道] // 广播查询表 (可选择):0200-021F [ch=1, B通道]
#define ADDR_MEM_SACW_SA(ch, n) (0x01A0U + SIZE_MEM_QUERY_TABLE * (uint16_t)(ch) + (uint16_t)(n))    // 子地址控制字查询表 (可选择):01A0-01BF [ch=0, A通道] //子地址控制字查询表 (可选择):0220-023F [ch=1, B通道]
#else
/* RT查询表 A*/
#define RECV_LOOK_TABLEA_START       0x0140u       //接收（广播）查询表起始地址
#define RECV_LOOK_TABLEA_END         0x015fu       //接收（广播）查询表结束地址
#define SEND_LOOK_TABLEA_START       0x0160u       //发送查询表起始地址
#define SEND_LOOK_TABLEA_END         0x017fu
#define RADIO_LOOK_TABLEA_START      0x0180u       //广播查询表起始地址
#define RADIO_LOOK_TABLEA_END        0x019fu
#define ADDR_CTRL_BYTE_TABLEA_START  0x01a0u     //字地址控制字查询表起始地址
#define ADDR_CTRL_BYTE_TABLEA_END    0x01bfu

/* RT查询表 B*/
#define RECV_LOOK_TABLEB_START       0x01c0u       //接收（广播）查询表起始地址
#define RECV_LOOK_TABLEB_END         0x01dfu       //接收（广播）查询表结束地址
#define SEND_LOOK_TABLEB_START       0x01e0u       //发送查询表起始地址
#define SEND_LOOK_TABLEB_END         0x01ffu
#define RADIO_LOOK_TABLEB_START      0x0200u       //广播查询表起始地址
#define RADIO_LOOK_TABLEB_END        0x021fu
#define ADDR_CTRL_BYTE_TABLEB_START  0x0220u     //字地址控制字查询表起始地址
#define ADDR_CTRL_BYTE_TABLEB_END    0x023fu
#endif

#define ADDR_DATA_ADD                1
#define ADDR_DATA_N_ADD              0


//RAM的每个地址码可以存1个字，1个数据块占32字地址空间，存储64B数据
//单消息模式子地址占1个数据块的寻址空间，双缓冲模式字地址占2个数据块的空间
//RT接收
#define SUBADDR2_TC_PTR              0x0400//子地址2--遥控数据转发256B=4个数据块，循环缓冲模式占4个数据块
#define SUBADDR5_SC_PTR              0x0500//子地址5--程控指令256B=4个数据块，循环缓冲模式占4个数据块
#define SUBADDR15_LR_PTR             0x0600//子字地址15--长抱环测试2B，单消息模式占1个数据块
//不隔离广播数据
#define SUBADDR12_ATTI_PTR           0x0740//子地址12--姿态数据128B，循环缓冲模式则占4个数据块
#define SUBADDR13_BCTIME_PTR         0x0800//字地址13--BC广播时间8B，双缓冲模式则占2个数据块
#define SUBADDR14_SYNC_PTR           0x0860//子地址14--系统同步地址2B，单消息模式占1个数据块
#define SUBADDR16_NAVTIME_PTR        0x08A0//子地址16--导航时间码8B，双缓冲模式则占2个数据块
#define SUBADDR17_NAVPOS_PTR         0x0900//子地址17--导航定位信息64B，双缓冲模式则占2个数据块
#define SUBADDR18_NAVOBR_PTR         0x0980//子地址18--导航定轨信息64B，双缓冲模式则占2个数据块
#define SUBADDR19_OTHEROBR_PTR       0x0A2C//子地址19--它星轨道递推168B，循环缓冲模式则占6个数据块


//RT发送
#define SUBADDR1_TCBACK_PTR          0x0B00//字地址1--遥控指令返回12B
#define SUBADDR4_FASTTM_PTR          0x0B20//子地址4--快遥48B //快遥是单消息模式 使能的发送完成中断
#define SUBADDR3_SLOWTM_PTR          (0x0C7F - TM_SLOW_DATE_WORD_LEN + 1) //0x0C18 //子地址3--慢遥 N 字 ->  [C7F - N + 1]  7F -> 128 字 -> 256 字节 [0x0C18 ->数据长度为 104 字]
#define SUBADDR7_MEMDOWNLOAD_PTR     0x0D00//0x0BA0//子地址7--内存下卸256B 0x0D00
//#define SUBADDR15_LR_PTR             0x0600//子字地址15--长抱环测试2B，单消息模式占1个数据块

#define TM_FAST_DATE_LEN            47  //48-1
#define TM_SLOW_SYS_LEN             175 //176-1  //63  //64-1
#define TM_SLOW_UPDATE_LEN          63  //64-1
#define TM_SLOW_ANT_LEN             63  //64-1
#define TM_SLOW_DATE_HEDER_LEN      4   //

#define TM_SLOW_VER_LEN            1    //2-1
#define TM_SLOW_BOARD_LEN          11   //12-1  //175  //176-1

#define TM_FAST_ENG_DATA_LEN       17  //18-1
#define TM_FAST_TIME_DATA_LEN      15  //16-1


/************************ Register Types Definitions **************************/
// 0x00，RW，中断屏蔽寄存器
typedef struct {
    // 寄存器高位 (MSB)
    uint16_t rsvd00: 1;                         // bit15，保留
    uint16_t mem_parity_err : 1;                // bit14，存储器奇校验出错
    uint16_t trs_timeout : 1;                   // bit13，BC/RT 传输超时
    uint16_t bc_rt_stack_flip : 1;              // bit12，BC/RT 命令栈翻转
    uint16_t mt_cmd_stack_flip : 1;             // bit11，MT 命令栈翻转
    uint16_t mt_data_stack_flip : 1;            // bit10，MT 数据栈翻转
    uint16_t handshake_fail : 1;                // bit9，握手失败 (与外部 RAM 或主机)
    uint16_t bc_retries : 1;                    // bit8，BC 重试
    // 寄存器低位 (LSB)
    uint16_t rt_addr_odd_parity_err : 1;        // bit7，RT 地址奇校验出错
    uint16_t ttag_flip : 1;                     // bit6，时标翻转
    uint16_t rt_circ_buffer_flip : 1;           // bit5，RT 循环缓冲翻转
    uint16_t msg_ctrl_word_end : 1;             // bit4，BC 控制字/RT 子地址控制字消息结束
    uint16_t info_frm_end : 1;                  // bit3，BC 信息帧结束
    uint16_t fmt_err : 1;                       // bit2，格式出错
    uint16_t bc_sts_set_rt_mode_trigger_mt : 1; // bit1，BC 状态设置/RT 方式码/MT 模式触发
    uint16_t msg_end : 1;                       // bit0，消息结束

} intMaskReg_bits_t;

typedef union {
    uint16_t           val;
    intMaskReg_bits_t  bits;
} intMaskReg_t;

//0x01
// 0x01，RW，配置寄存器#1
typedef union
{
    //BC功能（位11-0仅为增强模式）
    struct cfgReg1_bc_t
    {
        uint16_t mode : 2;                        // bit14-15，00:BC，10:RT，01:MT see BU_MODE
        uint16_t current_area_b_a : 1;            // bit13，当前区域 B/A_n
        uint16_t msg_stop_on_error : 1;           // bit12，消息出错停止
        uint16_t frm_stop_on_error : 1;           // bit11，帧出错停止
        uint16_t sts_set_stop_on_msg : 1;         // bit10，状态设置消息停止
        uint16_t sts_set_stop_on_frm : 1;         // bit9，状态设置帧停止
        uint16_t frm_auto_repeat : 1;             // bit8，帧自动重发
        uint16_t external_trigger_enabled : 1;    // bit7，外部触发使能
        uint16_t internal_trigger_enabled : 1;    // bit6，内部触发使能
        uint16_t inter_msg_gap_timer_enabled : 1; // bit5，消息间记时使能
        uint16_t retry_enabled : 1;               // bit4，消息重试使能
        uint16_t doubled_single_retry : 1;        // bit3，双/单消息重试
        uint16_t bc_enabled : 1;                  // bit2，BC 使能 (只读)
        uint16_t bc_frm_in_progress : 1;          // bit1，BC 帧执行中 (只读)
        uint16_t bc_msg_in_progress : 1;          // bit0，BC 消息执行中 (只读)
    } bc;

    //不带预备状态RT
    struct cfgReg1_rt0_t
    {
        uint16_t mode : 2;                           // bit14-15，00:BC，10:RT，01:MT see BU_MODE
        uint16_t current_area_b_a : 1;               // bit13，当前区域 B/A_n
        uint16_t msg_monitor_enabled : 1;            // bit12，消息监测使能
        uint16_t dynamic_bus_control_acceptance : 1; // bit11，动态总线控制受理 (低有效)
        uint16_t busy : 1;                           // bit10，忙位 (低有效)
        uint16_t service_request : 1;                // bit9，服务请求 (低有效)
        uint16_t subsystem_flag : 1;                 // bit8，子系统标记 (低有效)
        uint16_t rtflag : 1;                         // bit7，RT 标记 (增强模式)(低有效)
        uint16_t rsvd00: 1;                          // bit6，保留
        uint16_t rsvd01: 1;                          // bit5，保留
        uint16_t rsvd02: 1;                          // bit4，保留
        uint16_t rsvd03: 1;                          // bit3，保留
        uint16_t rsvd04: 1;                          // bit2，保留
        uint16_t rsvd05: 1;                          // bit1，保留
        uint16_t rt_msg_in_progress : 1;             // bit0，RT 消息执行中 (增强模式，只读)
    } rt0;

    //预备状态RT（增强模式）
    struct cfgReg1_rt1_t
    {
        uint16_t rt_bcmt : 1;                 // bit15，逻辑 1
        uint16_t mt_bcrt : 1;                 // bit14，逻辑 0
        uint16_t current_area_a_b : 1;        // bit13，当前区域 B/A_
        uint16_t msg_monitor_enabled : 1;     // bit12，消息监测使能
        uint16_t s10 : 1;                     // bit11，S10
        uint16_t s09 : 1;                     // bit10，S09
        uint16_t s08 : 1;                     // bit9，S08
        uint16_t s07 : 1;                     // bit8，S07
        uint16_t s06 : 1;                     // bit7，S06
        uint16_t s05 : 1;                     // bit6，S05
        uint16_t s04 : 1;                     // bit5，S04
        uint16_t s03 : 1;                     // bit4，S03
        uint16_t s02 : 1;                     // bit3，S02
        uint16_t s01 : 1;                     // bit2，S01
        uint16_t s00 : 1;                     // bit1，S00
        uint16_t rt_msg_in_progress : 1;  // bit0，RT 消息执行中 (只读)
    } rt1;

    //MT功能（增强模式为12-0）
    struct cfgReg1_mt_t
    {
        uint16_t mode : 2;                     // bit14-15，00:BC，10:RT，01:MT see BU_MODE
        uint16_t current_area_b_a : 1;         // bit13，当前区域 B/A_
        uint16_t msg_monitor_enabled : 1;      // bit12，消息监测使能
        uint16_t trigger_enabled_word : 1;     // bit11，触发使能字
        uint16_t start_on_trigger : 1;         // bit10，触发启动
        uint16_t stop_on_trigger : 1;          // bit9，停止触发
        uint16_t rsvd00 : 1;                   // bit8，保留
        uint16_t external_trigger_enabled : 1; // bit7，外部触发使能
        uint16_t rsvd01 : 1;                   // bit6，保留
        uint16_t rsvd02 : 1;                   // bit5，保留
        uint16_t rsvd03 : 1;                   // bit4，保留
        uint16_t rsvd04 : 1;                   // bit3，保留
        uint16_t monitor_enabled : 1;          // bit2，监测使能 (只读)
        uint16_t monitor_triggered : 1;        // bit1，监测触发 (只读)
        uint16_t monitor_active : 1;           // bit0，监测激活 (只读)
    } mt;

    uint16_t val;

} cfgReg1_t;

// 0x02，RW，配置寄存器#2
typedef union
{
    struct cfgReg2_bits_t
    {
        uint16_t enhanced_int : 1;                  // bit15，增强模式中断
        uint16_t rsvd00 : 1;                        // bit14，保留
        uint16_t busy_lookup_table_enable : 1;      // bit13，存储器回写表忙位使能
        uint16_t rx_sa_double_buffer_enable : 1;    // bit12，RT 双重缓冲使能
        uint16_t overwrite_invalid_data : 1;        // bit11，覆盖非法数据
        uint16_t _256_word_boundary_disable : 1;    // bit10，256 字的边界无效
        uint16_t ttr2 : 1;                          // bit9，时标分辨率 2
        uint16_t ttr1 : 1;                          // bit8，时标分辨率 1
        uint16_t ttr0 : 1;                          // bit7，时标分辨率 0
        uint16_t clear_time_tag_on_synchronize : 1; // bit6，同步时清除时标
        uint16_t load_time_tag_on_synchronize : 1;  // bit5，同步时装载时标
        uint16_t int_sts_auto_clear : 1;            // bit4，中断状态自动清除
        uint16_t level_pulse_int_request : 1;       // bit3，电平/脉冲中断请求
        uint16_t clear_service_request : 1;         // bit2，清除服务请求
        uint16_t enhanced_rt_memory_management : 1; // bit1，增强 RT 存储器管理
        uint16_t separate_bcst_data : 1;            // bit0，隔离广播数据
    } bits;

    uint16_t val;

} cfgReg2_t;

// 0x03，WO，启动/复位寄存器
// 0x03，RO，命令堆栈指针寄存器
typedef union
{
    struct startResetReg_bits_w_t
    {
        uint16_t rsvd00 : 9;              // bit15-7，保留
        uint16_t bc_mt_stop_on_msg : 1;   // bit6，BC/MT 消息停止
        uint16_t bc_stop_on_frm : 1;      // bit5，BC 帧停止
        uint16_t time_tag_test_clock : 1; // bit4，时标测试时钟
        uint16_t time_tag_reset : 1;      // bit3，时标复位
        uint16_t int_reset : 1;           // bit2，中断复位
        uint16_t bc_mt_start : 1;         // bit1，BC/MT 启动
        uint16_t reset : 1;               // bit0，复位

    }bits_w;

    uint16_t cmdStackPtr;
    uint16_t val;
} startResetReg_t;

// 0x04，RW，BC 控制字
// 0x04，RW，RT 子地址控制字
typedef union
{
    struct bcCtrlWord_t
    {
        uint16_t rscd01: 1;                   // bit15，保留
        uint16_t msg_error_bit_mask : 1;      // bit14，消息出错位屏蔽
        uint16_t service_request_bitmask : 1; // bit13，服务请求位屏蔽
        uint16_t subsys_Busy_Bit_Mask : 1;    // bit12，子地址忙位屏蔽
        uint16_t subsys_flag_bit_mask : 1;    // bit11，子地址标记位屏蔽
        uint16_t terminal_flag_bit_mask : 1;  // bit10，终端标记位屏蔽
        uint16_t reserved_bits_mask : 1;      // bit9，保留位屏蔽
        uint16_t retry_enabled : 1;           // bit8，消息重试使能
        uint16_t bus_channel_ab : 1;          // bit7，总线通道 1:A0:B
        uint16_t offline_self_test : 1;       // bit6，掉线自测试
        uint16_t mask_bcst_bit : 1;           // bit5，屏蔽广播模式位
        uint16_t eom_intenable : 1;           // bit4，消息发完中断使能
        uint16_t ab_select : 1;               // bit3，1553A/B 选择
        uint16_t mode_code_fmt : 1;           // bit2，模式码格式
        uint16_t bcst_fmt : 1;                // bit1，广播模式格式
        uint16_t rt2rt_fmt : 1;               // bit0，RT-RT 格式

    } bcCtrlWord;

    struct rtSubaddrCtrlWord_t
    {
        uint16_t rx_double_buffer_enable : 1; // bit15，接收时：双重缓冲模式使能
        uint16_t tx_eom_int : 1;              // bit14，发送时：消息发完中断
        uint16_t tx_circ_buf_int : 1;         // bit13，发送时：循环缓冲中断
        uint16_t tx_mm : 3;                   // bit10-12，发送时：存储器管理
        uint16_t rx_eom_int : 1;              // bit9，接收时：消息收完中断
        uint16_t rx_circ_buf_int : 1;         // bit8，接收时：循环缓冲中断
        uint16_t rx_mm : 3;                   // bit5-7，接收时：存储器管理 see RT_MM_MODE
        uint16_t bcst_eom_int : 1;            // bit4，广播模式时：消息收完中断
        uint16_t bcst_circ_buf_int : 1;       // bit3，广播模式时：循环缓冲中断
        uint16_t bcst_mm : 3;                 // bit0-2，广播模式时：存储器管理
    } rtSubaddrCtrlWord;

    uint16_t val;

} bcCtrlWord_rtSubaddrCtrlWord_t;



// 0x06，RO，中断状态寄存器
typedef union
{
    struct intStaReg_bits_t
    {
        uint16_t host_int: 1;                       // bit15，主机中断
        uint16_t mem_parity_err : 1;                // bit14，存储器奇校验出错
        uint16_t trs_timeout : 1;                   // bit13，BC/RT 传输超时
        uint16_t bc_rt_stack_flip : 1;              // bit12，BC/RT 命令栈翻转
        uint16_t mt_cmd_stack_flip : 1;             // bit11，MT 命令栈翻转
        uint16_t mt_data_stack_flip : 1;            // bit10，MT 数据栈翻转
        uint16_t handshake_fail : 1;                // bit9，握手失败 (与外部 RAM 或主机)
        uint16_t bc_retries : 1;                    // bit8，BC 重试
        uint16_t rt_addr_odd_parity_err : 1;        // bit7，RT 地址奇校验出错
        uint16_t ttag_flip : 1;                     // bit6，时标翻转
        uint16_t rt_circ_buffer_flip : 1;           // bit5，RT 循环缓冲翻转
        uint16_t msg_ctrl_word_end : 1;             // bit4，BC 控制字/RT 子地址控制字消息结束
        uint16_t info_frm_end : 1;                  // bit3，BC 信息帧结束
        uint16_t fmt_err : 1;                       // bit2，格式出错
        uint16_t bc_sts_set_rt_mode_trigger_mt : 1; // bit1，BC 状态设置/RT 方式码/MT 模式触发
        uint16_t msg_end : 1;                       // bit0，消息结束

    } bits;

    uint16_t val;

} intStaReg_t;

// 0x07，RW，配置寄存器#3
typedef union
{
    struct cfgReg3_bits_t
    {
        uint16_t enhanced_mode_enable : 1;        // bit15，增强模式使能
        uint16_t bc_rt_cmd_stack_size : 2;        // bit13-14，BC/RT 命令栈空间
        uint16_t mt_cmd_stack_size : 2;           // bit11-12，MT 命令栈空间 see MT_CMD_STACK_1K
        uint16_t mt_data_stack_size : 3;          // bit8-10，MT 数据栈空间 see MT_DATA_STACK_1K
        uint16_t illegalization_disabled : 1;     // bit7，非法化无效
        uint16_t override_mode_tr_error : 1;      // bit6，传送/接收无效使能
        uint16_t alternate_sts_word_enable : 1;   // bit5，可选择状态字使能
        uint16_t illegal_rx_transfer_disable : 1; // bit4，接收器无效非法化
        uint16_t busy_rx_transfer_disable : 1;    // bit3，接收器忙无效
        uint16_t rtfail_flag_wrap_enable : 1;     // bit2，RT 反馈测试失败或终端标志使能
        uint16_t _1553a_mode_codes_enable : 1;    // bit1，1553A 方式码使能
        uint16_t enhanced_mode_code_handling : 1; // bit0，增强方式码处理
    } bits;

    uint16_t val;
} cfgReg3_t;

// 0x08，RW，配置寄存器#4
typedef union cfgReg4_t
{
    struct cfgReg4_bits_t
    {
        uint16_t external_bit_word_enable : 1;        // bit15，外部 BIT 字使能
        uint16_t inhibit_bit_word_if_busy : 1;        // bit14，忙时字禁止 BIT 字
        uint16_t mode_cmd_override_busy : 1;          // bit13，方式命令不考虑忙位
        uint16_t expanded_bc_control_word_enable : 1; // bit12，扩展 BC 控制字使能
        uint16_t bcst_mask_enable_xor : 1;            // bit11，广播屏蔽 ENA/XOR*
        uint16_t retry_if_a_and_me : 1;               // bit10，如果-A 或消息错误时消息重发
        uint16_t retry_if_sts_set : 1;                // bit9，状态置位时重发
        uint16_t _1st_retry_alt_same_bus : 1;         // bit8，第一次重发在另一条总线还是相同的总线
        uint16_t _2nd_retry_alt_same_bus : 1;         // bit7，第二次重发在另一条总线还是相同的总线
        uint16_t valid_me_no_data : 1;                // bit6，消息错误/没有数据时认为正确
        uint16_t valid_busy_no_data : 1;              // bit5，忙位/没有数据时认为正确
        uint16_t mt_tag_gap_option : 1;               // bit4，MT 时间间隔选项
        uint16_t latch_rt_address_with_config5 : 1;   // bit3，用配置寄存器#5 锁存 RT 地址
        uint16_t test_mode : 3;                       // bit0-2，测试模式
    } bits;

    uint16_t val;

} cfgReg4_t;


// 0x09，RW，配置寄存器#5
typedef union cfgReg5_t
{
    struct cfgReg5_bits_t
    {
        uint16_t _12mhz_clock_select : 1;          // bit15，12/16MHz 时钟选择
        uint16_t logic_0 : 1;                      // bit14，单沿采样选择
        uint16_t external_tx_inhibit_a : 1;        // bit13，外部 A 通道禁止
        uint16_t external_tx_inhibit_b : 1;        // bit12，外部 B 通道禁止
        uint16_t expanded_crossing_enabled : 1;    // bit11，外部过零使能
        uint16_t response_timeout_select_1 : 1;    // bit10，响应超时选择 1
        uint16_t response_timeout_select_0 : 1;    // bit9，响应超时选择 0
        uint16_t gap_check_enabled : 1;            // bit8，消息间隔检查使能
        uint16_t bcst_disabled : 1;                // bit7，广播使能
        uint16_t rt_address_latch_transparent : 1; // bit6，RT 地址锁存/透明
        uint16_t rt_address : 5;                   // bit1-5，RT 地址
        uint16_t rt_address_parity : 1;            // bit0，RT 地址奇校验

    } bits;

    uint16_t val;

} cfgReg5_t;

// 0x18，RW，配置寄存器#6
typedef union cfgReg6_t
{
    struct cfgReg6_bits_t
    {

        uint16_t enhanced_bc : 1;                               // bit15，增强总线控制器
        uint16_t enhanced_cpu_access : 1;                       // bit14，增强 cpu 通道
        uint16_t msg_end_enhanced_cmd_stack_ptr : 1;            // bit13，消息结束增强命令栈指针 (RT/MT)
        uint16_t global_circ_buffer_en : 1;                     // bit12，全局循环缓冲使能
        uint16_t global_circ_buffer_size : 3;                   // bit9-11，全局循环缓冲大小
        uint16_t disable_illegalization_msg_int_status_seq : 1; // bit8，禁止非法化消息中断状态序列
        uint16_t disable_legalization_msg_int_status_seq : 1;   // bit7，禁止合法化消息中断状态序列
        uint16_t int_status_seq_en : 1;                         // bit6，中断状态序列使能
        uint16_t rt_addr_source : 1;                            // bit5，RT 地址源
        uint16_t enhanced_MT : 1;                               // bit4，增强消息监控
        uint16_t rsvd00: 1;                                     // bit3，保留
        uint16_t _64Word_Reg_Space : 1;                         // bit2，64 字寄存器空间
        uint16_t clk_sel : 2;                                   // bit0-1，时钟选择

    } bits;

    uint16_t val;

} cfgReg6_t;

/************************ Protocol Types Declarations *************************/
typedef union cmdWord_t //命令字
 {
     struct
     {//MSB
         uint16_t rtAddr : 5;  // RT 终端地址
         uint16_t dir : 1;     // 方向 0:BC->RT，1:RT->BC
         uint16_t subAddr : 5; // 子地址
         uint16_t len : 5;     // 数据字计数
      //LSB
     };
     uint16_t val;
 } cmdWord_t;

 typedef union stsWord_t //状态字
 {
     struct
     {
         uint16_t rtAddr : 5;
         uint16_t A : 1; // 消息出错
         uint16_t B : 1; // 测试手段（通常保持为“0”，和命令字中的第 10 位一起用来区分状态字和命令字）
         uint16_t C : 1; // 服务请求
         uint16_t : 3;
         uint16_t D : 1; // 广播命令接收
         uint16_t E : 1; // 忙
         uint16_t F : 1; // 子系统标记
         uint16_t G : 1; // 动态总线控制
         uint16_t H : 1; // 终端标记
     };
     uint16_t val;
 } stsWord_t;

 enum BU_MODE
 {
     MODE_BC = 0B00,
     MODE_RT = 0B10,
     MODE_MT = 0B01
 };

 // RT 存储器管理模式
 typedef enum
 {
     RT_MM_SINGLE_BUFFER = 0B000,
     RT_MM_DOUBLE_BUFFER = 0B000, //04h 寄存器 bit15 配置 1， 开启双缓冲
     RT_MM_CIRC_BUFFER_128 = 0B001,
     RT_MM_CIRC_BUFFER_256 = 0B010,
     RT_MM_CIRC_BUFFER_512 = 0B011,
     RT_MM_CIRC_BUFFER_1024 = 0B100,
     RT_MM_CIRC_BUFFER_2048 = 0B101,
     RT_MM_CIRC_BUFFER_4096 = 0B110,
     RT_MM_CIRC_BUFFER_8192 = 0B111,
     RT_MM_GLOBAL_BUFFER = 0B111 //04h 寄存器 bit15 配置 1， 开启双缓冲，全局双缓冲才能生效
 }RT_MM_MODE;

 // MT 监控命令堆栈大小
 enum MT_CMD_STACK_SIZE
 {
     MT_CMD_STACK_256 = 0B00, // 256 WORD
     MT_CMD_STACK_1K = 0B01,  // 1K WORD
     MT_CMD_STACK_4K = 0B10,  // 4K WORD
     MT_CMD_STACK_16K = 0B11, // 16K WORD
 };

 // MT 监控数据堆栈大小
 enum MT_DATA_STACK_SIZE
 {
     MT_DATA_STACK_256 = 0B00,  // 512 WORD
     MT_DATA_STACK_1K = 0B001,  // 1K WORD
     MT_DATA_STACK_2K = 0B010,  // 2K WORD
     MT_DATA_STACK_4K = 0B011,  // 4K WORD
     MT_DATA_STACK_8K = 0B100,  // 8K WORD
     MT_DATA_STACK_16K = 0B101, // 16K WORD
     MT_DATA_STACK_32K = 0B110, // 32K WORD
     MT_DATA_STACK_64K = 0B111  // 64K WORD
 };

/************************ chip message block defines *************************/
 // BC 块状态字
typedef union bcBlockStatusWord_t
{
  struct
  {
  //MSB
      uint16_t eom : 1;                      // bit15，消息结束
      uint16_t som : 1;                      // bit14，消息开始
      uint16_t channel_b_a : 1;              // bit13，通道 B/A
      uint16_t error_flag : 1;               // bit12，错误标志
      uint16_t sts_set : 1;                  // bit11，状态设置
      uint16_t fmt_error : 1;                // bit10，格式出错
      uint16_t no_response_timeout : 1;      // bit9，非响应超时
      uint16_t loop_test_fail : 1;           // bit8，循环测试失败
      uint16_t masked_sts_set : 1;           // bit7，屏蔽状态设置
      uint16_t retry_count_1 : 1;            // bit6，重发计数 1
      uint16_t retry_count_0 : 1;            // bit5，重发计数 0
      uint16_t good_data_block_transfer : 1; // bit4，正确数据块传送
      uint16_t wrong_sts_address_no_gap : 1; // bit3，错误状态地址/无间隔
      uint16_t word_count_error : 1;         // bit2，字计数错误
      uint16_t incorrect_sync_type : 1;      // bit1，不正确的同步类型
      uint16_t invalid_word : 1;             // bit0，非法字

  };
  uint16_t val;
} bcBlockStatusWord_t;

// RT 块状态字
typedef union
{
  struct
  {

      uint16_t eom : 1;                          // bit15，消息结束
      uint16_t som : 1;                          // bit14，消息开始
      uint16_t channel_b_a : 1;                  // bit13，通道 B/A
      uint16_t error_flag : 1;                   // bit12，错误标志
      uint16_t rt_rt_fmt : 1;                    // bit11，RT-RT 格式
      uint16_t fmt_error : 1;                    // bit10，格式错误
      uint16_t no_response_timeout : 1;          // bit9，无响应超时
      uint16_t loop_test_fail : 1;               // bit8，循环测试失败
      uint16_t data_stack_rollover : 1;          // bit7，数据栈翻转
      uint16_t illegal_command_word : 1;         // bit6，非法命令字
      uint16_t word_count_error : 1;             // bit5，字计数错误
      uint16_t incorrect_sync : 1;               // bit4，不正确的同步
      uint16_t invalid_word : 1;                 // bit3，无效的字
      uint16_t rt_rt_gap_sync_address_error : 1; // bit2，RT 到 RT 间隔/同步/地址错误
      uint16_t rt_rt_2nd_command_error : 1;      // bit1，RT-RT 第二个命令字错误
      uint16_t command_word_error : 1;           // bit0，命令字错误

  };
  uint16_t val;
} rtBlockStatusWord_t;

// MT 监控辨认字
typedef union mtIDWord_t
{
  struct
  {
      uint16_t tag_gap : 8;        // bit8-15，间隔时间
      uint16_t word_flag : 1;      // bit7，字标志
      uint16_t this_rt : 1;        // bit6，THIS_RT*
      uint16_t bcst : 1;           // bit5，广播
      uint16_t error : 1;          // bit4，错误
      uint16_t cmd_data_sync : 1;  // bit3，命令/数据同步
      uint16_t channel_b_a : 1;    // bit2，通道 B/A
      uint16_t continuous_gap : 1; // bit1，连续数据/间隔
      uint16_t mode_code : 1;      // bit0，方式代码

  };
  uint16_t val;
} mtIDWord_t;

// 增强 BC 消息描述块
typedef struct enhancedBCMsgDesc_t
{
  bcCtrlWord_rtSubaddrCtrlWord_t ctrlWord; // 0 BC 控制字
  cmdWord_t cmdWord;                       // 1 命令字
  uint16_t dataBlockPtr;                   // 2 数据块指针
  uint16_t msgGapTimeWord;                 // 3 消息间隔
  uint16_t timeTagWord;                    // 4 时间标记字
  bcBlockStatusWord_t blockStatusWord;     // 5 块状态字
  uint16_t backWord;                       // 6 回送字
  uint16_t RTStatusWord;                   // 7 RT 状态字
} enhancedBCMsgDesc_t;

// 非增强 BC 消息描述块
typedef struct normalBCMsgDesc_t
{
  bcBlockStatusWord_t blockStatusWord; // 0 块状态字
  uint16_t timeTagWord;                // 1 时间标记字
  uint16_t msgGapTimeWord;             // 2 消息间隔时间字
  uint16_t msgBlockAddr;               // 3 数据块指针
} normalBCMsgDesc_t;

// RT 消息描述块
typedef struct RTMsgDesc_t
{
  rtBlockStatusWord_t blockStatusWord; // 0 块状态字
  uint16_t timeTagWord;                // 1 时间标记字
  uint16_t dataBlockPtr;               // 2 数据块指针
  cmdWord_t cmdWord;                   // 3 命令字
} RTMsgDesc_t;

// BC-RT 数据块
typedef struct BC2RTDataBlock_t
{
  bcCtrlWord_rtSubaddrCtrlWord_t ctrlWord; // 0 控制字
  cmdWord_t cmdWord;                       // 1 命令字
  uint16_t *dataWord;                      // 2 数据字
  uint16_t backWord;                       // 3 回送数据字
  stsWord_t stsWord;                       // 4 接收状态字
} BC2RTDataBlock_t;

// RT-BC 数据块
typedef struct RT2BCDataBlock_t
{
  bcCtrlWord_rtSubaddrCtrlWord_t ctrlWord; // 0 控制字
  cmdWord_t cmdWord;                       // 1 命令字
  uint16_t backWord;                       // 2 回送数据字
  stsWord_t stsWord;                       // 3 接收状态字
  uint16_t *dataWord;                      // 4 数据字
} RT2BCDataBlock_t;



typedef union //字地址查询表
{
    struct
    {
        uint16_t rtAddr : 5;
        uint16_t A : 1; // 消息出错
        uint16_t B : 1; // 测试手段（通常保持为“0”，和命令字中的第 10 位一起用来区分状态字和命令字）
        uint16_t C : 1; // 服务请求
        uint16_t : 3;
        uint16_t D : 1; // 广播命令接收
        uint16_t E : 1; // 忙
        uint16_t F : 1; // 子系统标记
        uint16_t G : 1; // 动态总线控制
        uint16_t H : 1; // 终端标记
    };
    uint16_t val;
} subaddrTable_t;

typedef union
{
    struct tx_vector_bits_t
    {
        uint16_t res1: 9;               // bit15-7，固定为0
        uint16_t mem_download: 1;        // bit6，内存下卸
        uint16_t tc_back : 1;            // bit5，遥控指令返回
        uint16_t slow_tm : 1;            // bit4，慢遥发送
        uint16_t fast_tm : 1;            // bit3，快遥发送
        uint16_t res2 : 3;               // bit2-0，格式出错
    } bits;

    uint16_t val;
} tx_vector_word_t;


uint16_t emif_1553B_read(uint32_t addr);
void emif_1553B_write(uint32_t addr, uint16_t data);
void fpga_qv_test(uint8_t* buf, const uint16_t len);


//外部接口
typedef struct
{
    uint16_t  tc_data[128];            // 遥控数据
    uint16_t  sc_data[128];            // 程控指令
    uint16_t  attitude_data[64];       // 姿态数据
    uint16_t  sys_time_code[4];        // 系统时间码 // 6字节 + 2字节校验   0.1ms
    uint16_t  nav_time_code[5];        // 导航时间码 // 6字节 + 2字节校验
    uint16_t  nav_pos_info[32];        // 导航定位信息
    uint16_t  nav_orb_info[32];        // 导航定轨信息
    uint16_t  other_orb_info[84];      // 他星轨道递推数据
    // 数据更新标志：0x00--全未更新；对应位段11b-数据更新,否则为未更新
    // b01-遥控数据;b23--程控指令;b45--姿态数据；b67--系统时间码;
    // b89--导航时间码;b1011--导航定位信息;b1213--导航定轨信息;b1415--他星轨道递推信息
    uint16_t  update_flag;
    uint8_t   long_ring_test_flag;
    uint8_t   sys_sync_flag;
} rx_info_from_bc;

typedef struct
{
    uint64_t sys_time;
    uint32_t sys_time_sec;
    uint32_t sys_time_20ns;
}sys_time_t;

//ACE初始化
void sub_addr_ctrl_config(void);
void init_1553B(void);
//ACE中断服务子程序
void rt_isr(void);
//遥控处理函数
void tc_proc(void);
//tm,tc 数据初始化
void tctm_data_init(void);

//向BC发送数据
//uint16_t *buf--待发送数据缓冲区指针
//uint16_t len--待发送数据长度，单位：字（16b）
//unint8_t type--待发送数据类型，0x33:慢遥；0x66:快遥；0x99:遥控指令返回；0xCC:内存下卸
//返回值0--发送成功；-1--发送失败，需重新发送
int send_data_to_bc(uint16_t *buf,uint16_t len,uint8_t type);
uint16_t fpga_1553B_read_mem(const uint32_t reg_off);

//遥控数据入队
extern void B1553_tc_Enqueue(uint16_t *data);
//遥控数据出队
extern void B1553_tc_Dequeue(uint16_t *data);
//从BC接收数据，轮询检测数据更新标识rx_data_from_bc.update_flag
extern rx_info_from_bc g_str_rx_data_from_bc;
extern slow_tm_t g_str_slow_tm_data;
extern fast_tm_t g_str_fast_tm_data;
extern tc_back_t g_str_tc_back_data;
extern b1553_tc_Queue g_str_tc_queue;
extern uint16_t g_u16_buf_B1553_update_cmd[4];
extern uint8_t g_u8_recv_update_cmd_flag;
extern sys_time_t recv_smu_sys_time;
extern uint16_t g_buf_B1553_station_pos_cmd[8];

//uint32_t g_1553b_mode_test_send;
//uint32_t g_1553b_mode_test_rt_isr;
//uint32_t g_1553b_mode_test_send_start;
uint32_t g_1553b_subaddr2_2_isr;
uint32_t g_1553b_mode_test_long_state;
uint32_t g_1553b_mode_test_tc_recv;
uint16_t msg_val_INT;
uint8_t g_emif_update_raw_crc_INT;

void fpga_1553B_read_mem_block_test(const uint32_t reg_off_start,uint16_t len,uint16_t *buf);
void send_time_to_fpga(uint32_t sec_t, uint32_t ns20_t);
void emif_update_raw_crc(void);
void send_time_to_fpga(uint32_t sec_t, uint32_t ns20_t);
