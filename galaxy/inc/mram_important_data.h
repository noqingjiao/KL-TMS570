/*
 * 版本:1.00
 * 时间:2025
 * 说明:Mram 关键数据
 * 编写:liubofei
 */

#ifndef __MRAM_IMPORTANT_DATA_H__
#define __MRAM_IMPORTANT_DATA_H__

#define MRAM_IMPORTANT_DATA_BASE_ADDR           0x60000000
#define MRAM_BACKUP_OFFSET                      0x1000  // 备份区域偏移量
#define MRAM_DATA_SIZE                          0x04

#define MRAM_W_FLAG                             0x5555AAAA

#define STATION_POS_BLOCK_SIZE                  0x10

// N = 0 主份数据区    0x6000 0000   // 4K
// N = 1 备份数据区1   0x6000 1000   // 4K
// N = 2 备份数据区2   0x6000 2000   // 4K

#define DATA_BASE(N)				            (MRAM_IMPORTANT_DATA_BASE_ADDR + ((N) * MRAM_BACKUP_OFFSET))

#define DATA_FAI_THETA_FLAG(N)				    (DATA_BASE(N) + 0x00) // 方位角，俯仰角 写入标志位
#define DATA_FAI_THETA(N)                       (DATA_BASE(N) + 0x04) // 方位角 + 俯仰角
#define DATA_FAI(N)				                (DATA_BASE(N) + 0x04) // 方位角
#define DATA_THETA(N)                           (DATA_BASE(N) + 0x08) // 俯仰角

#define DATA_KP_FLAG(N)                         (DATA_BASE(N) + 0x0C) // 比例系数
#define DATA_KP(N)                              (DATA_BASE(N) + 0x10)

#define DATA_KI_FLAG(N)                         (DATA_BASE(N) + 0x14) // 积分系数
#define DATA_KI(N)                              (DATA_BASE(N) + 0x18)

#define DATA_KD_FLAG(N)                         (DATA_BASE(N) + 0x1C) // 微分系数
#define DATA_KD(N)                              (DATA_BASE(N) + 0x20)

#define DATA_UM_FLAG(N)                         (DATA_BASE(N) + 0x24) // 积分限幅
#define DATA_UM(N)                              (DATA_BASE(N) + 0x28)

#define DATA_W_LIM_FLAG(N)                      (DATA_BASE(N) + 0x2C) // 控制角速度限幅 °/s
#define DATA_W_LIM(N)                           (DATA_BASE(N) + 0x30)

#define DATA_A_LIM_FLAG(N)                      (DATA_BASE(N) + 0x34) // 控制角加速度限幅  °/s
#define DATA_A_LIM(N)                           (DATA_BASE(N) + 0x38)

#define DATA_A_MAX_FLAG(N)                      (DATA_BASE(N) + 0x3C) // 加速度限幅 °/s
#define DATA_A_MAX(N)                           (DATA_BASE(N) + 0x40)

#define DATA_KW_FLAG(N)                         (DATA_BASE(N) + 0x44) // 控制角速度限幅系数 °/s
#define DATA_KW_MAX(N)                          (DATA_BASE(N) + 0x48)

#define DATA_FAI_STEP_FLAG(N)                   (DATA_BASE(N) + 0x4C) // 偏航角最小搜索角度/步距角  单位: 度   [fai X 轴] [极值搜索参数]
#define DATA_FAI_STEP(N)                        (DATA_BASE(N) + 0x50)

#define DATA_THETA_STEP_FLAG(N)                 (DATA_BASE(N) + 0x54) // 俯仰角最小搜索角度/步距角  单位: 度   [theta Y 轴] [极值搜索参数]
#define DATA_THETA_STEP(N)                      (DATA_BASE(N) + 0x58)

#define DATA_FAI_STOP_FLAG(N)                   (DATA_BASE(N) + 0x5C) // 偏航角 搜索停止阈值  单位: 度 [极值搜索参数]
#define DATA_FAI_STOP(N)                        (DATA_BASE(N) + 0x60)

#define DATA_THETA_STOP_FLAG(N)                 (DATA_BASE(N) + 0x64) // 俯仰角 搜索停止阈值  单位: 度 [极值搜索参数]
#define DATA_THETA_STOP(N)                      (DATA_BASE(N) + 0x68)

#define DATA_FAI_MIN_FLAG(N)                    (DATA_BASE(N) + 0x6C) // 偏航角 X轴判断阈值 单位: 度 [极值搜索参数]
#define DATA_FAI_MIN(N)                         (DATA_BASE(N) + 0x70)

#define DATA_THETA_MIN_FLAG(N)                  (DATA_BASE(N) + 0x74) // 俯仰角 Y轴判断阈值  单位: 度 [极值搜索参数]
#define DATA_THETA_MIN(N)                       (DATA_BASE(N) + 0x78)

#define DATA_SIGNAL_POWER_LOW_FLAG(N)           (DATA_BASE(N) + 0x7C) // 偏航角 极值搜索完成信号强度阈值 [极值搜索参数]
#define DATA_SIGNAL_POWER_LOW(N)                (DATA_BASE(N) + 0x80)

#define DATA_SIGNAL_POWER_HIGH_FLAG(N)          (DATA_BASE(N) + 0x84) // 俯仰角 极值搜索完成信号强度阈值 [极值搜索参数]
#define DATA_SIGNAL_POWER_HIGH(N)               (DATA_BASE(N) + 0x88)

#define DATA_SWITCH_STEP_FLAG(N)                (DATA_BASE(N) + 0x8C) // 某一轴最大连续搜索步数 [极值搜索参数]
#define DATA_SWITCH_STEP(N)                     (DATA_BASE(N) + 0x90)

#define DATA_PRE_POINT_TIME_FLAG(N)             (DATA_BASE(N) + 0x94) // 天线跟踪控制前瞄时间
#define DATA_PRE_POINT_TIME(N)                  (DATA_BASE(N) + 0x98)

#define DATA_FAI_ERR_MIN_FLAG(N)                (DATA_BASE(N) + 0x9C) // 允许搜索的最小跟踪误差
#define DATA_FAI_ERR_MIN(N)                     (DATA_BASE(N) + 0xA0)

#define DATA_THETA_ERR_MIN_FLAG(N)              (DATA_BASE(N) + 0xA4) // 允许搜索的最小跟踪误差
#define DATA_THETA_ERR_MIN(N)                   (DATA_BASE(N) + 0xA8)

/*
#define DATA_STATION_POS_FLAG(N)           (DATA_BASE(N) + 0xAC) // 地面站位置矢量信息
//#define DATA_STATION_POS_NUM(N)               (DATA_BASE(N) + 0xAC)
#define DATA_STATION_POS_X(N)              (DATA_BASE(N) + 0xB0)
#define DATA_STATION_POS_Y(N)              (DATA_BASE(N) + 0xB4)
#define DATA_STATION_POS_Z(N)              (DATA_BASE(N) + 0xB8)
*/

#define DATA_STATION_POS_FLAG(N, idx)           (DATA_BASE(N) + 0xAC + (idx - 1)*STATION_POS_BLOCK_SIZE) // 地面站位置矢量信息
//#define DATA_STATION_POS_NUM(N)               (DATA_BASE(N) + 0xAC)
#define DATA_STATION_POS_X(N, idx)              (DATA_BASE(N) + 0xB0 + (idx - 1)*STATION_POS_BLOCK_SIZE)
#define DATA_STATION_POS_Y(N, idx)              (DATA_BASE(N) + 0xB4 + (idx - 1)*STATION_POS_BLOCK_SIZE)
#define DATA_STATION_POS_Z(N, idx)              (DATA_BASE(N) + 0xB8 + (idx - 1)*STATION_POS_BLOCK_SIZE)



extern void mram_data_write(uint32_t appxaddr, uint32_t val);
extern void mram_data_write_all_area(uint32_t appxaddr, uint32_t val, uint32_t addr_offset);
extern uint32_t mram_data_read(uint32_t appxaddr);
extern uint32_t mram_data_read_and_tmr(uint32_t appxaddr, uint32_t addr_offset);
extern void read_mram_data_to_str_init(void);
#endif
