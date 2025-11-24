/*
 * tm.h
 *
 *  Created on: 2025��7��9��
 *      Author: chengeng1
 */

#ifndef GALAXY_INC_TCTM_1553B_H_
#define GALAXY_INC_TCTM_1553B_H_

#include <stdio.h>
#include <stdint.h>
#include <string.h>

#define TM_SLOW_DATE_WORD_LEN        104   //104字 -> 208 字节

#pragma pack(1)

typedef union
{
    struct tc_back_info
    {
        uint16_t ver: 3;
        uint16_t type: 1;
        uint16_t aux_header_flag: 1;
        uint16_t apid: 11;

        uint16_t group_flag: 2;
        uint16_t src_pak_num: 14;

        uint16_t data_len;

        //应用数据开始
        uint8_t  tc_recv_num;
        uint8_t  tc_recv_sta;
        uint8_t  sc_recv_num;
        uint8_t  sc_recv_sta;
    } content;

    uint16_t val[6];
} tc_back_t;

typedef struct
{
    //数据头 6B
    uint16_t ver: 3;
    uint16_t type: 1;
    uint16_t aux_header_flag: 1;
    uint16_t apid: 11;  //0x6A0

    uint16_t group_flag: 2;
    uint16_t src_pak_num: 14;

    uint16_t data_len; //应用数据 + 校验和 = 18 B

    //应用数据开始 17B
    uint8_t  pkg_num;
    uint8_t  tc_exec_cnt;

    uint8_t  motor_en_sta: 2;
    uint8_t  x_work_mode: 3;
    uint8_t  x_move_sta: 3;

    uint16_t x_motor_freq;
    uint16_t x_tar_angle;
    uint16_t x_real_angle;

    uint8_t  y_work_mode:3;
    uint8_t  y_move_sta: 3;
    uint8_t  res1: 2;
    uint16_t y_motor_freq;
    uint16_t y_tar_angle;
    uint16_t y_real_angle;

    uint8_t  trace_flag:3;
    uint8_t  annt_sta:3;
    uint8_t  res2:2;

    //校验和 1B
    uint8_t  xor_check;

} eng_info;

typedef struct
{
    //数据头 6B
    uint16_t ver: 3;
    uint16_t type: 1;
    uint16_t aux_header_flag: 1;
    uint16_t apid: 11;  //0x6A1

    uint16_t group_flag: 2;
    uint16_t src_pak_num: 14;

    uint16_t data_len; // 16B

    //应用数据开始 14B
    uint8_t  now_time[6];
    uint16_t x_real_step;
    uint16_t y_real_step;
    uint16_t yaw_info;
    uint16_t pitch_info;

    //校验和 2B
    uint16_t  xor_check;

} time_info;

typedef struct
{
    //数据头 6B
    uint16_t ver: 3;
    uint16_t type: 1;
    uint16_t aux_header_flag: 1;
    uint16_t apid: 11; //0x6A2

    uint16_t group_flag: 2;
    uint16_t src_pak_num: 14;

    uint16_t data_len; // 12B

    //应用数据 10B
    uint8_t  pkg_num;
    uint8_t  power_board_temperature; // 将来温度是 8bit
    uint8_t  motor_board_temperature; // 将来温度是 8bit
    uint8_t  comm_board_temperature;  // 将来温度是 8bit
    uint8_t  fpga_health_sta;
    uint8_t  tc_recv_cnt;
    uint16_t azi_axis_0_angle;
    uint16_t pitch_axis_0_angle;

    //校验和 2B
    uint16_t  xor_check;
} board_info;

typedef struct
{
    uint16_t ver: 3;
    uint16_t type: 1;
    uint16_t aux_header_flag: 1;
    uint16_t apid: 11; //0x6A3

    uint16_t group_flag: 2;
    uint16_t src_pak_num: 14;

    uint16_t data_len;  //应用数据 + 校验 = 176

    //应用数据174B
    uint8_t  board_online_id: 4;
    uint8_t  a_b_bus_id: 4;
    uint16_t motor_speed_th;
    uint16_t motor_acc_th;
    uint16_t x_min_angle_th;
    uint16_t x_max_angle_th;
    uint16_t y_min_angle_th;
    uint16_t y_max_angle_th;

    uint8_t  tar_voltage_sta;  // 传入目标极值电压状态判定
    uint8_t  analog_info[31];  //将来模拟量包是 31 个
    uint8_t  emif_init_sta: 4;
    uint8_t  b1553_init_sta: 4;
    uint8_t  emif_uart_init_sta;
    uint8_t  err_code;
    uint8_t  res[2];

    uint8_t  mcu_src: 2;
    uint8_t  mcu_load_cnt: 2;
    uint8_t  mcu_rst_cnt: 2;
    uint8_t  update_sta: 2;

    uint16_t pack_total;
    uint16_t pack_cnt_right_recv;
    uint16_t pack_num_right_recv;
    uint16_t pack_num_cont_recv;

    uint8_t  pack_cont_flag:2;
    uint8_t  pack_check_flag:2;
    uint8_t  bootloader_check_flag:4;

    uint16_t bootloader_crc;
    uint16_t res1;
    uint16_t raw_image_crc; //片内Flash基础区程序包CRC校验
    uint16_t update_image_crc;
    uint8_t  res2;
    float    switch_step; //某一轴最大连续搜索步数
    float    fai_err_min;
    float    theta_err_min;
    float    pre_point_time;
    float    signal_power_low;
    float    signal_power_high;
    uint8_t  station_pos_num;
    uint8_t res3[18];

    float kp;
    float ki;
    float kd;
    float int_amp_th; //天线跟踪控制积分限幅
    float angle_vel_th_coef; //角速度限幅系数
    float angle_vel_th; //角速度限幅
    float angle_acc_th; //角加速度限幅
    float x_min_search_angle; //X轴最小搜索步距角
    float y_min_search_angle; //Y轴最小搜索步距角
    float x_v_th; //X轴停止搜索时极值电压阈值
    float y_v_th; //Y轴停止搜索时极值电压阈值
    float x_angle_th; //X轴搜索时运动角度判断阈值
    float y_angle_th; //Y轴搜索时运动角度判断阈值
    uint8_t res4[10];

    //校验和 2B
    uint16_t xor_check;
} sys_info;

typedef struct
{
    uint16_t ver: 3;
    uint16_t type: 1;
    uint16_t aux_header_flag: 1;
    uint16_t apid: 11; //0x6A4

    uint16_t group_flag: 2;
    uint16_t src_pak_num: 14;

    uint16_t data_len; // 2B

    uint8_t  fpga_ver;
    uint8_t  mcu_ver;
} ver_info;

typedef union
{
    struct{
        eng_info     eng_tm;
        time_info    time_tm;
    }tm;

    uint16_t val[23];
//    uint8_t  val[46];

} fast_tm_t;


typedef union
{
    struct{
        board_info  board_tm;
        sys_info    sys_tm;
        ver_info    ver_tm;
    }tm;

    uint16_t val[TM_SLOW_DATE_WORD_LEN];
} slow_tm_t;


typedef struct
{
    uint32_t front;       /* 队首指针 */
    uint32_t rear;        /* 队尾指针 */
    uint32_t size;        /* 队长 */
    uint16_t  data[20][3];
} b1553_tc_Queue;


#pragma pack()

#endif /* GALAXY_INC_TCTM_1553B_H_ */
