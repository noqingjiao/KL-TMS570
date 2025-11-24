#include "tctm_fpga.h"
#include "1553B_test.h"
#include "MrGlobal.h"
#include "math.h"


#define BOARD_A     0xF //主份
#define BOARD_B     0x0 //备份
#define MCU_SVER    0x10

#define T_US        (1000*10) //0。1ms -> 系数

//TmPacket_Data g_tm_data;
FpgaTmPacket_Data g_fpga_tm_data;
FpgaTmPacket_Data g_fpga_tm_data_b;
uint8_t g_fpga_tm_data_analog_value[31];

uint16_t Data_checksum( void *MsgPtr ,uint8_t buflen )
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
        wWordCheckSum = ~wWordCheckSum;
    }
    return wWordCheckSum;
}

void combine_time_parts(uint16_t *time_parts, double *time) {
    uint64_t combined = 0;
    combined |= ((uint64_t)time_parts[0]) << 32; // 高位部分
    combined |= ((uint64_t)time_parts[1]) << 16; // 中间部分
    combined |= time_parts[2];                   // 低位部分
    *time = (double)combined;
}

void split_double_to_uint32(double value, uint32_t* int_part, uint32_t* frac_part)
{
    // 分离整数和小数部分
    double integer_part;
    double fractional_part = modf(value, &integer_part);
//    uint32_t max_frac = 1000*10;//0。1ms -> 系数

    // 处理整数部分（强制转为 uint32_t，负数会截断）
    *int_part = (uint32_t)integer_part;

    // 处理小数部分（转换为 0-999999 的整数）
    *frac_part = (uint32_t)(fabs(fractional_part) * T_US);
}


// 将两个16位值组合成32位浮点数（大端序）
float be16_to_float(uint16_t high, uint16_t low)
{
    uint32_t combined = ((uint32_t)high << 16) | low;

    union {
        uint32_t i;
        float f;
    } converter;

    converter.i = combined;
    return converter.f;
}

// 在 1553B 存放数据时直接调用并解析数据，方便使用，防止一直调用赋值
//void assign_attitude_data(AttitudeData_info* data, const uint16_t* test_data)
void assign_attitude_data(TypeMrdrRadio *data, const uint16_t* test_data)
{
//    uint16 time_temp[3] = {0x0};
//    double time = 0.0;

    uint8_t i = 0, j = 0;
#if 0
    // 时间信息
    data->utc_time_high = ((uint32_t)test_data[0] << 16) | test_data[1];
    data->utc_time_low = test_data[2];

#endif

/*
    sci_printf("test_data: \r\n");
    for(i = 0; i< 29; i++)
    {
        sci_printf(" 0x%04X", test_data[i]);
    }
    sci_printf("\r\n");
*/
#if 1
    uint64_t utc_time_all = (uint64_t)test_data[0]<<32 | (uint64_t)test_data[1]<<16 | (uint64_t)test_data[2];

    data->t0_ms_double = (double)utc_time_all; //时间戳统一使用 姿态数据里的时间, // ???? 是否除以 10 -> 0.1 ms
    data->t0_ms = utc_time_all;               //时间戳统一使用 姿态数据里的时间, // ???? 是否除以 10 -> 0.1 ms

    recv_smu_sys_time.sys_time_sec = utc_time_all/1e4;
    recv_smu_sys_time.sys_time_20ns = (utc_time_all-recv_smu_sys_time.sys_time_sec*1e4)*5000;//单位为20ns
    send_time_to_fpga(recv_smu_sys_time.sys_time_sec,recv_smu_sys_time.sys_time_20ns); //closed by liubofei For to test

//    sci_printf("time=%0.1f  %llu\r\n",  data->t0_ms_double, data->t0_ms);

    // 姿态信息
    data->Quaternion.W = be16_to_float(test_data[3], test_data[4]);         // W // 姿态四元数标部

//    memcpy(&data->Quaternion.W, &test_data[3], 2);         // W // 姿态四元数标部

//    sci_printf("[4]Quaternion.W=%0.1f\r\n", data->Quaternion.W);

    data->Quaternion.Vec[0] = be16_to_float(test_data[5], test_data[6]);    // X // 姿态四元数x分量
    data->Quaternion.Vec[1]= be16_to_float(test_data[7], test_data[8]);     // Y
    data->Quaternion.Vec[2] = be16_to_float(test_data[9], test_data[10]);   // Z
/*
    for(i = 0; i < 3; i++ )
        sci_printf("[4]Quaternion.Vec[%d] %e ", i, data->Quaternion.Vec[i]);
    sci_printf("\r\n");
*/

    // 角速度信息
    data->wbi_deg[0] = be16_to_float(test_data[11], test_data[12]);  //W[x] // 滚动角速度
    data->wbi_deg[1] = be16_to_float(test_data[13], test_data[14]); //W[y] // 俯仰角速度
    data->wbi_deg[2] = be16_to_float(test_data[15], test_data[16]);   //W[z] // 偏航角速度
/*
    for(i = 0; i < 3; i++ )
        sci_printf("wbi_deg[%d]  %e", i, data->wbi_deg[i]);
    sci_printf("\r\n");
*/

    // 轨道六根数
    data->current_orbit.a = be16_to_float(test_data[17], test_data[18]);
    data->current_orbit.e = be16_to_float(test_data[19], test_data[20]);
    data->current_orbit.i = be16_to_float(test_data[21], test_data[22]);
    data->current_orbit.OMG = be16_to_float(test_data[23], test_data[24]);
    data->current_orbit.w = be16_to_float(test_data[25], test_data[26]);
    data->current_orbit.f = be16_to_float(test_data[27], test_data[28]);
/*
    sci_printf("[6]data->current_orbit.a:  %e", data->current_orbit.a);
    sci_printf("[6]data->current_orbit.e:  %e", data->current_orbit.a);
    sci_printf("[6]data->current_orbit.i:  %e", data->current_orbit.a);
    sci_printf("[6]data->current_orbit.OMG:  %e", data->current_orbit.a);
    sci_printf("[6]data->current_orbit.w:  %e", data->current_orbit.a);
    sci_printf("[6]data->current_orbit.f:  %e", data->current_orbit.a);
*/
#endif

/*
    // 太阳矢量
    data->sun_vector_x = be16_to_float(test_data[29], test_data[30]);
    data->sun_vector_y = be16_to_float(test_data[31], test_data[32]);
    data->sun_vector_z = be16_to_float(test_data[33], test_data[34]);

    // 星下点信息
    data->subsat_lat = be16_to_float(test_data[35], test_data[36]);
    data->subsat_lon = be16_to_float(test_data[37], test_data[38]);

    // 状态标志
    data->shadow_flag = test_data[39];
    data->control_mode = test_data[40];
*/
}
extern slow_tm_t tmp_slow_data;

void tm_slow_packed(void)
{
    //uint16_t epdu_calc;
    uint16_t i = 0;
    uint16_t buf[33];
    if(g_fpga_tm_data.bits.QV_State.Bits.A_B)// 1 备份  0 主份
        g_str_slow_tm_data.tm.sys_tm.board_online_id = BOARD_B;
    else
        g_str_slow_tm_data.tm.sys_tm.board_online_id = BOARD_A;

//    g_str_slow_tm_data.tm.a_b_bus_id = 0x0; //总线标识，在切换的时候赋值会好一点，暂时初始化默认值 // 块状态字 里 有 Bit——13 B/A 通道
    g_str_slow_tm_data.tm.sys_tm.motor_speed_th = g_fpga_tm_data.bits.SpeedFreq;
    g_str_slow_tm_data.tm.sys_tm.motor_acc_th = (uint16_t)MrdrParam.a_lim;  // 电机加速度
    g_str_slow_tm_data.tm.sys_tm.x_min_angle_th = g_fpga_tm_data.bits.X_MinLimit;
    g_str_slow_tm_data.tm.sys_tm.x_max_angle_th = g_fpga_tm_data.bits.X_MaxLimit;
    g_str_slow_tm_data.tm.sys_tm.y_min_angle_th = g_fpga_tm_data.bits.Y_MinLimit;
    g_str_slow_tm_data.tm.sys_tm.y_max_angle_th = g_fpga_tm_data.bits.Y_MaxLimit;
    g_str_slow_tm_data.tm.board_tm.azi_axis_0_angle = (uint16_t)(MrdrParam.fai_zero * 65536 / 360); //fai Y 方位
    g_str_slow_tm_data.tm.board_tm.pitch_axis_0_angle = (uint16_t)(MrdrParam.theta_zero * 65536 / 360); //theta X 俯仰
    g_str_slow_tm_data.tm.board_tm.power_board_temperature = g_fpga_tm_data.bits.Temp_1; //这几个温度待确定， FPGA遥测只有一个温度值
    g_str_slow_tm_data.tm.board_tm.motor_board_temperature = g_fpga_tm_data.bits.Temp_2;
    g_str_slow_tm_data.tm.board_tm.comm_board_temperature = g_fpga_tm_data.bits.Temp_3;
    g_str_slow_tm_data.tm.ver_tm.fpga_ver = g_fpga_tm_data.bits.SoftVer; // FPGA版本号
    g_str_slow_tm_data.tm.ver_tm.mcu_ver = MCU_SVER; // MCU版本号
    g_str_slow_tm_data.tm.sys_tm.tar_voltage_sta = MrdrParam.voltage_sta;  //极值电压 判定状态 , 传进来的极值电压判定是否是有效值，00:有效, FF:无效 55:]
    g_str_slow_tm_data.tm.sys_tm.emif_init_sta = 0x00;//&0xf
    g_str_slow_tm_data.tm.sys_tm.b1553_init_sta = 0x00;//&0xf
    g_str_slow_tm_data.tm.sys_tm.emif_uart_init_sta = 0x00;
    g_str_slow_tm_data.tm.sys_tm.err_code = 0x00;                  // 故障码字
    memcpy(g_str_slow_tm_data.tm.sys_tm.analog_info, g_fpga_tm_data_analog_value, 31); //29

    g_str_slow_tm_data.tm.sys_tm.station_pos_num = MrdrRadio.station_pos; //地面站编号
    g_str_slow_tm_data.tm.sys_tm.kp = MrdrParam.Kp;
    g_str_slow_tm_data.tm.sys_tm.ki = MrdrParam.Ki;
    g_str_slow_tm_data.tm.sys_tm.kd = MrdrParam.Kd;
    g_str_slow_tm_data.tm.sys_tm.int_amp_th = MrdrParam.Um;
    g_str_slow_tm_data.tm.sys_tm.angle_vel_th_coef = MrdrParam.kw;
    g_str_slow_tm_data.tm.sys_tm.angle_vel_th = MrdrParam.w_lim;
    g_str_slow_tm_data.tm.sys_tm.angle_acc_th = MrdrParam.a_lim;
    g_str_slow_tm_data.tm.sys_tm.x_min_search_angle = MrdrParam.fai_step;
    g_str_slow_tm_data.tm.sys_tm.y_min_search_angle = MrdrParam.theta_step;
    g_str_slow_tm_data.tm.sys_tm.x_v_th = MrdrParam.fai_stop;
    g_str_slow_tm_data.tm.sys_tm.y_v_th = MrdrParam.theta_stop;
    g_str_slow_tm_data.tm.sys_tm.x_angle_th = MrdrParam.fai_min;
    g_str_slow_tm_data.tm.sys_tm.y_angle_th = MrdrParam.theta_min;


    g_str_slow_tm_data.tm.sys_tm.switch_step = MrdrParam.switch_step; //某一轴最大连续搜索步数
    g_str_slow_tm_data.tm.sys_tm.fai_err_min = MrdrParam.fai_err_min;
    g_str_slow_tm_data.tm.sys_tm.theta_err_min = MrdrParam.theta_err_min;
    g_str_slow_tm_data.tm.sys_tm.pre_point_time = MrdrParam.pre_point_time;
    g_str_slow_tm_data.tm.sys_tm.signal_power_low = MrdrParam.signal_power_low;
    g_str_slow_tm_data.tm.sys_tm.signal_power_high = MrdrParam.signal_power_high;

    g_str_slow_tm_data.tm.sys_tm.mcu_load_cnt = 0x1; // mcu 加载次数
    g_str_slow_tm_data.tm.sys_tm.mcu_src = g_fpga_tm_data.bits.MCU_Cmd.Bits.src & 0x03; // MCU 加载源 2bit
    g_str_slow_tm_data.tm.sys_tm.mcu_rst_cnt = g_fpga_tm_data.bits.MCU_Cmd.Bits.reset_cnt; // MCU复位计数
    g_str_slow_tm_data.tm.board_tm.fpga_health_sta = 0x00; //FPGA健康状态字 , 暂时没有
//    g_str_slow_tm_data.tm.sys_tm.res = 0; // ??? 预留的 ???

//    g_str_slow_tm_data.tm.ver_tm.mcu_ver = 0x00; // MCU版本号
//    g_str_slow_tm_data.tm.ver_tm.fpga_ver = 0x00; // FPGA版本号


#if 0
    //For To Test 打印
//    void print_uint16_array(const uint16_t *data, int size)
    {
        for (i = 0; i < 104; i++)
        {
            sci_printf("0x%04X ", g_str_slow_tm_data.val[i]);  // 宽度为6，右对齐

            // 每8个数据换行，注意：i从0开始，所以是(i+1)%8
            if ((i + 1) % 8 == 0)
            {
                sci_printf("\r\n");
            }
        }
    }
#endif
}

void tm_fast_packed(void)
{
    uint64_t tmp = 0;
//    double time = 0.0;
//    uint32_t int_part = 0, frac_part = 0;

//    combine_time_parts(g_str_rx_data_from_bc.sys_time_code, &time);
//    split_double_to_uint32(time/T_US, &int_part, &frac_part);

//    sci_printf("time=%.0f, %ld, %ld\r\n", time, int_part, frac_part);

    if(g_fpga_tm_data.bits.QV_State.Bits.A_B)
        g_str_slow_tm_data.tm.sys_tm.board_online_id = BOARD_B;
    else
        g_str_slow_tm_data.tm.sys_tm.board_online_id = BOARD_A;

//    g_str_fast_tm_data.tm.a_b_bus_id = 0x0;
//    g_str_fast_tm_data.tm.tc_recv_cnt = 0x55;                 // 1553B 做统计 还是 我这边解析后做统计  // 遥控指令接收计数
//    g_str_fast_tm_data.tm.tc_exec_cnt = 0xAA;                 // 1553B 做统计 还是 我这边解析后做统计  // 遥控指令执行计数

//    g_str_fast_tm_data.tm.now_time_sec = int_part;              //当前时间-秒
//    g_str_fast_tm_data.tm.now_time_us = frac_part*100;          //0.1ms * 100 = us 当前时间-微秒

    tmp = (double)g_fpga_tm_data.bits.QVTimeS*10000 + (double)g_fpga_tm_data.bits.QVTimeU/5000;              //当前时间-0.1ms
//    tmp = (double)g_fpga_tm_data.bits.QVTimeS*10000;              //当前时间-0.1ms
    tmp = tmp<<16;
    memcpy(g_str_fast_tm_data.tm.time_tm.now_time,(uint8_t *)&tmp,6);

    if(g_fpga_tm_data.bits.QV_State.Bits.QV_EN)   //电机准禁状态
    {
        g_str_fast_tm_data.tm.eng_tm.motor_en_sta = 0x3; // 11 bit:2
    }
    else
    {
        g_str_fast_tm_data.tm.eng_tm.motor_en_sta = 0x0; // 11 bit:2
    }

    g_str_fast_tm_data.tm.eng_tm.x_work_mode = g_fpga_tm_data.bits.QV_X.Bits.Mode  & 0x7;
    g_str_fast_tm_data.tm.eng_tm.x_move_sta = g_fpga_tm_data.bits.QV_X.Bits.State & 0x7; // 3bit
    g_str_fast_tm_data.tm.eng_tm.x_motor_freq = g_fpga_tm_data.bits.X_ExpectedFreq;
    g_str_fast_tm_data.tm.eng_tm.x_tar_angle = g_fpga_tm_data.bits.X_ExpectedAngle;        //目标角度 【FPGA 控电机 闭环时使用】
    g_str_fast_tm_data.tm.time_tm.x_real_step = g_fpga_tm_data.bits.X_Step;
    g_str_fast_tm_data.tm.eng_tm.x_real_angle = g_fpga_tm_data.bits.X_ActualAngle;
    g_str_fast_tm_data.tm.eng_tm.y_work_mode = g_fpga_tm_data.bits.QV_Y.Bits.Mode  & 0x7;
    g_str_fast_tm_data.tm.eng_tm.y_move_sta = g_fpga_tm_data.bits.QV_Y.Bits.State & 0x7; // 3bit
    g_str_fast_tm_data.tm.eng_tm.res1 = 0;
    g_str_fast_tm_data.tm.eng_tm.y_motor_freq = g_fpga_tm_data.bits.Y_ExpectedFreq;;
    g_str_fast_tm_data.tm.eng_tm.y_tar_angle = g_fpga_tm_data.bits.Y_ExpectedAngle;        //目标角度 【FPGA 控电机 闭环时使用】;
    g_str_fast_tm_data.tm.time_tm.y_real_step = g_fpga_tm_data.bits.Y_Step;
    g_str_fast_tm_data.tm.eng_tm.y_real_angle = g_fpga_tm_data.bits.Y_ActualAngle;

    g_str_fast_tm_data.tm.eng_tm.trace_flag = MrdrCal.track_mode & 0x7;                // 程跟自跟标志 [后期填充]

    g_str_fast_tm_data.tm.eng_tm.annt_sta = MrdrRadio.track_mode & 0x7;//天线工作状态 =========

    g_str_fast_tm_data.tm.time_tm.yaw_info = (uint16_t)(MrdrCal.track_angle_fai * 65536 / 360);//(uint16_t)(MrdrParam.fai_zero * 65536 / 360);;                  // 解算出的偏航角角度信息 [后期填充][电机绝对角度]
    g_str_fast_tm_data.tm.time_tm.pitch_info = (uint16_t)(MrdrCal.track_angle_theta * 65536 / 360);//(uint16_t)(MrdrParam.fai_zero * 65536 / 360);;                // 解算出的俯仰角角度信息 [后期填充]


//    sci_printf("g_fpga_tm_data.bits.X_Step = 0x%X\r\n", g_fpga_tm_data.bits.X_Step);
//    sci_printf("g_fpga_tm_data.bits.Y_Step = 0x%X\r\n", g_fpga_tm_data.bits.Y_Step);

//    hexDump("FPGA_TM[0A]", (void *)g_fpga_tm_data.all, 49); //FPGA  TM log

#if 0
    //For To Test
    //liubofei
    sci_printf("\r\n QV_X.State = 0x%X  QV_Y.State = 0x%X\r\n", g_fpga_tm_data.bits.QV_X.Bits.State, g_fpga_tm_data.bits.QV_Y.Bits.State);
    sci_printf("g_str_fast_tm_data.tm.y_move_sta = 0x%X \r\n", g_str_fast_tm_data.tm.y_move_sta);

#endif
}

#if 0
void data_test(void)
{
    uint16_t i = 0;

    //test
    g_str_slow_tm_data.tm.sys_tm.board_online_id = 0xf;
    g_str_slow_tm_data.tm.sys_tm.a_b_bus_id = 0x0;
    g_str_slow_tm_data.tm.sys_tm.motor_speed_th = 0x1234;
    g_str_slow_tm_data.tm.sys_tm.motor_acc_th = 0x55AA;
    g_str_slow_tm_data.tm.sys_tm.x_min_angle_th = 0x0001;
    g_str_slow_tm_data.tm.sys_tm.x_max_angle_th = 0xffff;
    g_str_slow_tm_data.tm.sys_tm.y_min_angle_th = 0x0002;
    g_str_slow_tm_data.tm.sys_tm.y_max_angle_th = 0xffff;
    g_str_slow_tm_data.tm.sys_tm.azi_axis_0_angle = 0x00ff;
    g_str_slow_tm_data.tm.sys_tm.pitch_axis_0_angle = 0x00ff;
    g_str_slow_tm_data.tm.sys_tm.power_board_temperature = 0xA;
    g_str_slow_tm_data.tm.sys_tm.motor_board_temperature = 0xA;
    g_str_slow_tm_data.tm.sys_tm.comm_board_temperature = 0xA;
    g_str_slow_tm_data.tm.sys_tm.fpga_ver = 0x10;
    g_str_slow_tm_data.tm.sys_tm.mcu_ver = 0x10;
    g_str_slow_tm_data.tm.sys_tm.tar_voltage_sta = 0x0f;
    for(i=0;i<18;i++)
    {
        g_str_slow_tm_data.tm.sys_tm.analog_info[i] = i;
    }
    g_str_slow_tm_data.tm.sys_tm.mcu_rst_cnt = 0x01;
    g_str_slow_tm_data.tm.sys_tm.fpga_health_sta = 0x00;
//    g_str_slow_tm_data.tm.sys_tm.res = 0;


    g_str_fast_tm_data.tm.board_online_id = 0xf;
    g_str_fast_tm_data.tm.a_b_bus_id = 0x0;
    g_str_fast_tm_data.tm.tc_recv_cnt = 0x55;
    g_str_fast_tm_data.tm.tc_exec_cnt = 0xAA;
    g_str_fast_tm_data.tm.now_time_sec = 0x12345678;
    g_str_fast_tm_data.tm.now_time_us = 0x55aa55aa;
    g_str_fast_tm_data.tm.motor_en_sta = 0x3;
    g_str_fast_tm_data.tm.x_work_mode = 0x2;
    g_str_fast_tm_data.tm.x_move_sta = 0x5;
    g_str_fast_tm_data.tm.x_motor_freq = 0xEB90;
    g_str_fast_tm_data.tm.x_tar_angle = 320;
    g_str_fast_tm_data.tm.x_real_step = 50000;
    g_str_fast_tm_data.tm.x_real_angle = 308;
    g_str_fast_tm_data.tm.y_work_mode = 0x7;
    g_str_fast_tm_data.tm.y_move_sta = 0x5;
    g_str_fast_tm_data.tm.res1 = 0;
    g_str_fast_tm_data.tm.y_motor_freq = 0x146f;
    g_str_fast_tm_data.tm.y_tar_angle = 20;
    g_str_fast_tm_data.tm.y_real_step = 500;
    g_str_fast_tm_data.tm.y_real_angle = 18;
    g_str_fast_tm_data.tm.emif_init_sta = 0;
    g_str_fast_tm_data.tm.b1553_init_sta = 0x0f;
    g_str_fast_tm_data.tm.emif_uart_init_sta = 0x00;
    g_str_fast_tm_data.tm.trace_flag = 0x07;
    g_str_fast_tm_data.tm.yaw_info = 6553;
    g_str_fast_tm_data.tm.pitch_info = 6553;
    g_str_fast_tm_data.tm.err_code = 0x00;
}
#endif
