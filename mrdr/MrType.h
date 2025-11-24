/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrType.h
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：类型定义
 * 修改: liubofei
 */

#ifndef MRTYPE_H_
#define MRTYPE_H_

#define NUM_STATIONS    16    // 站点数量（编号0-10）
#define DIMENSIONS      3     // 每个站点的坐标维度（x, y, z）

typedef unsigned char   uint8_tt;
typedef signed   char   int8_tt;
typedef unsigned short  uint16_tt;
typedef signed   short  int16_tt;
typedef unsigned long   uint32_tt;
typedef signed   long   int32_tt;
typedef unsigned long long      uint64_tt;
typedef signed   long long      int64_tt;
typedef int32_tt  bool_tt;

/* 四元数类型 */
typedef struct
{
    double W;
    double Vec[3];
} TypeQuat;

// 轨道元素结构体【轨道六根数】//liubofei
typedef struct {
    double a;     // 半长轴 (m)
    double e;     // 偏心率
    double i;     // 轨道倾角 (rad)
    double OMG;   // 升交点赤经 (rad)
    double w;     // 近地点幅角 (rad)
    double f;     // 真近点角 (rad)
} OrbitElements;

/* 平台广播数据类型 */
typedef struct 
{            
    double  t0_ms_double;              // 平台广播时间戳，ms
    uint64_tt  t0_ms;              // 平台广播时间戳，ms
    uint8_tt track_mode;           // 跟踪模式，0/1，程控跟踪/自主跟踪
    double  fai_cmd;            // 平台的偏航角指令，°
    double  theta_cmd;          // 平台的俯仰角指令，°
    double  r0_aa[3];           // 惯性系下的本星位置矢量，m
    double  v0_aa[3];           // 惯性系下的本星速度矢量，m/s
    double  r0_bb[3];           // 惯性系下的邻星位置矢量，m
    double  v0_bb[3];           // 惯性系下的邻星速度矢量，m/s

    double R0_sat[3];           // 平台广播的 惯性系下的本星位置矢量，m
    double V0_sat[3];           // 平台广播的 惯性系下的本星速度矢量，m/s
    double R0_sta[3];           // 平台广播的 地固系下的信关站的位置矢量，m
    double V0_sta[3];           // 平台广播的 地固系下的信关站的速度矢量，m/s

    double  wbi_deg[3];         // 平台的本体系相对惯性系的角速度，°/s  // 目前单位是 rad 弧度
    double  Ai2b[3][3];         // 平台的惯性系到本体系的姿态转换矩阵

    double Ae2i[3][3];          // 平台的地固系到惯性系的姿态转换矩阵

    uint8_tt track_mode_last;    // 上拍跟踪模式

    uint8_tt station_pos;       // 来自平台的当前任务需要跟踪的地面站编号

    TypeQuat Quaternion;       // 平台广播的 四元数

    OrbitElements current_orbit; // 平台广播的 轨道六根数

} TypeMrdrRadio;

/* 微波控制器的配置 */
typedef struct 
{
    float pre_point_time;     // 前瞄时间 秒 double
    float redu_ratio;         // 减速比，默认100
    float step_angle;         // 步距角，默认1.8°
    double Ab2wb[3][3];        // 本体系到微波坐标系的转换矩阵，
    float fai_hlim;           // 偏航角限幅上限，90°
    float fai_llim;           // 偏航角限幅下限，-90°
    float theta_hlim;         // 俯仰角限幅上限，1°
    float theta_llim;         // 俯仰角限幅下限，-9°
#if 0
    double Kp[2];              // 比例系数，1.0，[0]/[1]，fai/theta
    double Ki[2];              // 积分系数，0.4，[0]/[1]，fai/theta
    double Um[2];              // 积分限幅，1.0
#else
    float Kp;              // 比例系数，
    float Kd;              // 微分系数
    float Ki;              // 积分系数，
    float Um;              // 积分限幅，
    float w_lim;            // 控制角速度限幅，1°/s
    float a_lim;            // 控制角加速度限幅 0.04 °/s
    float a_max;            // 加速度限幅
    float kw;               // 控制角速度限幅系数
    int8_tt kfai;           // 方位轴控制极性
    int8_tt ktheta;         // 俯仰轴控制极性

#endif
    float wfai_lim;           // 偏航角控制角速度限幅，2°/s
    float wtheta_lim;         // 俯仰角控制角速度限幅，2°/s
    float fai_zero;           // 零位偏航角，0°
    float theta_zero;         // 零位俯仰角，0°
    float fai_step;           // 偏航角最小搜索角度，0.01°
    float theta_step;         // 俯仰角最小搜索角度，0.01°
    float fai_stop;           // 偏航角搜索停止阈值，0.01°
    float theta_stop;         // 俯仰角搜索停止阈值，0.01°
    float fai_min;            // 偏航角判断阈值，0.05°
    float theta_min;          // 俯仰角判断阈值，0.05°
    float signal_power_lim;
    float signal_power_low;   // 搜索完成信号强度阈值，
    float signal_power_high;   // 搜索完成信号强度阈值，
    uint32_tt  switch_step;        //某一轴最大连续搜索步数
    uint32_tt rect_max;         // 矩形搜索的最大次数
    bool_tt   rect_allow;       // 允许矩形搜索， false/true，不允许/允许
    bool_tt   rect_adj;         // 矩形搜索的修正，false/true，不允许/允许
    float   fai_err_min;        // 允许搜索的最小跟踪误差
    float   theta_err_min;      // 允许搜索的最小跟踪误差
    float t_ctrl;           // 控制周期 s
    float signal_power;
    uint8_tt    voltage_sta;
} TypeMrdrParam;

/* 微波的采集值 */
typedef struct 
{
    uint8_tt work_flag;         // 工作标志，0/1，正常/故障
    double  fai_m;             // 扣除零位的采集角度，°
    double  theta_m;
    double  fai_m_xb;          // 采集的原始量，°
    double  theta_m_xb;
} TypeMrdrCollect;

/* 微波控制器的计算值 */
typedef struct 
{
    double ri_aa[3];           // 当前时刻惯性系下的本星位置矢量
    double ri_bb[3];           // 当前时刻惯性系下的邻星位置矢量

    double rsat_i[3];           // 当前时刻惯性系下的本星位置矢量
    double rsta_i[3];           // 当前时刻惯性系下的地面站的位置矢量

    double rwb_aa2bb[3];       // 微波坐标系下的目标矢量
    double fai_aim;            // 目标的偏航角，°
    double theta_aim;          // 目标的俯仰角，°
    double  eng_spdcmd[2];     // 电机的指令转速，[0]/[1]，偏航fai/俯仰theta
    int8_tt    eng_dir[2];          // 电机的转速方向，0/1，正向/反向
    double  eng_freq[2];       // 电机的频率
    double  eng_step[2];       // 电机的步长
    uint8_tt   eng_mode[2];         // 电机的工作模式 [0]/[1]，偏航fai/俯仰theta

    uint8_tt track_mode;       //跟踪标志
    double track_angle_fai;
    double track_angle_theta;

} TypeMrdrCal;

/* 微波的矩形搜索 */
typedef struct 
{ 
    uint8_tt  ok_flag;           // 搜索成功标志
    uint32_tt cyc_cnt;           // 节拍计数
    uint8_tt ck_cnt;            //程控首拍标志
    uint8_tt ck_cnt_fai;            //程控首拍标志
    uint8_tt ck_cnt_theta;            //程控首拍标志
    uint8_tt ck_cnt_serch;            //程控首拍标志
    int      search_flag;           // 搜索成功标志

    double   fai_cmd;           // 偏航角指令
    double   theta_cmd;
    double   fai_opt;
    double   theta_opt;
    double   fai_mdy;           // 搜索中计算的偏航角修正值，0°
    double   theta_mdy;         // 搜索中计算的俯仰角修正值，0°
    double   signalpower_last;  //

    uint32_tt search_cnt_cmd;

} TypeMrdrRect;

typedef struct 
{
    int8_tt   engaa_dir;        // 电机1的转速方向，0/1，正向/反向，X轴
    double engaa_freq;       // 电机1的频率
    double engaa_step;       // 电机1的步长
    uint8_tt  engaa_mode;       // 电机1的工作模式
    double engaa_angle;       // 电机1 绝对目标角度

    int8_tt   engbb_dir;        // 电机2的转速方向，0/1，正向/反向，Y轴
    double engbb_freq;       // 电机2的频率
    double engbb_step;       // 电机2的步长
    uint8_tt  engbb_mode;       // 电机2的工作模式
    double engbb_angle;       // 电机2 绝对目标角度

    uint8_tt   cnt;

} TypeMrdrEngOut;

typedef struct
{
    uint8_tt   eng_f_aa;
    uint8_tt   eng_f_bb;

} TypeMrdrEngFlag;

typedef struct 
{
    uint8_tt  eng_mode[2];
    double ang_aim[2];
} TypeMrdrEngIn;


/* PID控制参数结构体 */
typedef struct {
    float kp;   // 比例系数
    float ki;   // 积分系数
    float kd;   // 微分系数
    float wlim; // 速度限制
    float um;   // 积分项限制
    float alim; // 加速度限制
    float kw;   // 速度限制系数
} ControlParams;

/* PID状态变量结构体 */
typedef struct {
    float ui;        // 积分项累计值
    float v;         // 当前输出速度
    float v_last;    // 上一周期输出速度
    float Agl_last;  // 上一周期实际角度
    float Agl_T_last;// 上一周期目标角度
    float wT_last;   // 上一周期目标角速度
} PIDState;

// 双轴控制参数结构体, 方便以后扩展, 之前 fai,theta 使用的不是一套参数
typedef struct {
//    ControlParams fai;    // 偏航轴参数
//    ControlParams theta;  // 俯仰轴参数
    ControlParams fai_theta;  // 俯仰轴参数
} DualAxisParams;

// 双轴状态变量
typedef struct {
    PIDState fai;         // 偏航轴状态
    PIDState theta;       // 俯仰轴状态
} DualAxisState;

#if 0
/* 地固系下的信关站的位置矢量 */
typedef struct
{
    double station_pos0[3];           // 地面站编号 0
    double station_pos1[3];           // 地面站编号 1
    double station_pos2[3];           // 地面站编号 2
    double station_pos3[3];           // 地面站编号 3
    double station_pos4[3];           // 地面站编号 4
    double station_pos5[3];           // 地面站编号 5
    double station_pos6[3];           // 地面站编号 6
    double station_pos7[3];           // 地面站编号 7
    double station_pos8[3];           // 地面站编号 8
    double station_pos9[3];           // 地面站编号 9
    double station_pos10[3];          // 地面站编号 10
} Station_Pos_R0_sta;

#endif

#if 1
typedef struct
{
    // 时间信息 (UTC 2009-01-01起，0.1ms单位)
    uint32_tt utc_time_high;    // 高32位
    uint16_tt utc_time_low;     // 低16位
/*
    uint16_tt utc_time_high;    // 高16位
    uint16_tt utc_time_mid;     // 中间16位
    uint16_tt utc_time_low;     // 低16位
*/
    // 姿态信息
    float quat_w;              // 姿态四元数标部
    float quat_x;              // 姿态四元数x分量
    float quat_y;              // 姿态四元数y分量
    float quat_z;              // 姿态四元数z分量

    // 角速度信息 (rad/s)
    float roll_rate;           // 滚动角速度
    float pitch_rate;          // 俯仰角速度
    float yaw_rate;            // 偏航角速度

    // 轨道六根数
    float semi_major_axis;     // 轨道半长轴 (m)
    float eccentricity;        // 偏心率
    float inclination;         // 轨道倾角 (rad)
    float raan;                // 升交点赤经 (rad)
    float arg_periapsis;       // 近地点幅角 (rad)
    float true_anomaly;        // 真近点角 (rad)

    // 太阳矢量 (J2000惯性系)
    float sun_vector_x;        // 太阳矢量X分量
    float sun_vector_y;        // 太阳矢量Y分量
    float sun_vector_z;        // 太阳矢量Z分量

    // 星下点信息
    float subsat_lat;          // 星下点地理纬度 (rad)
    float subsat_lon;          // 星下点地理经度 (rad)

    // 状态标志
    uint16_tt shadow_flag;      // 星体阴影标志
    uint16_tt control_mode;     // 控制模式

} AttitudeData_info;
#endif

typedef union {
    float f_val;
    uint32_tt u_val;
} FloatUintConverter;


typedef struct
{
    uint8_tt time_start;
    uint8_tt time_cnt;
} EngOpenFlag_info;

#endif
