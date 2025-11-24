/**
 * 版权：银河航天平台研发部姿轨控组
 * 文件名：MrAlg.c
 * 设计师：LIF
 * 版本：1.00
 * 时间：2023
 * 说明：算法
 * 修改： liubofei
 */

#include <math.h>
#include <string.h>
#include "MrConf.h"
#include <xy_euart.h>

static double CtrlCmdInt[2] = {0.0, 0.0};       // 计算控制指令中的积分项

static DualAxisParams axis_params ; // fai&theta PID控制参数初始化
static DualAxisState axis_state ; // fai&theta PID状态变量初始化

/* 
 * 功能：星历时间补偿，广播的位置对齐当前时刻
 * 输入：当前时刻syst，广播时间戳t0、位置r0、速度v0
 * 输出：当前时刻的位置rt
 * 备注：计算正常返回true，否则返回false
 */
 bool_tt MrEpochTimeAlign(double syst_ms, double t0_ms, double t_pre_point_time, double r0[3], double v0[3], double rt[3])
{
    double delts = 0.0;
    uint32_tt i = 0;

    /* 微波时间和广播时间的差，是正值且小于10s，进行时间补偿，否则直接赋初值 [0, LIMIT_SEC_RADIO) */
    //XY 没有 pps ，则按 （系统时间 = 平台广播时间） + （100~200ms 延时） + （预先瞄时间） s
    //delts = (syst_ms - t0_ms) / 1000.0;
    delts = ((syst_ms - t0_ms))/10000.0; //s
    sci_printf("[Time] delts time val = %f  syst_ms = %f  MrdrRadio.t0_ms_double = %f  t_pre_point_time=%f\r\n", delts, syst_ms, MrdrRadio.t0_ms_double, t_pre_point_time);
#if 1
//与STK仿真法保持一致，暂时关闭 //暂时不需要前瞄时间
    if (((delts > 0.0) && (delts < LIMIT_SEC_RADIO))//条件1：时间差在有效范围内, 条件2：时间差近似为0，条件3：预先瞄时间 > 0
            || (DblEqual(delts, 0.0, DBL_MINI) == TRUE)
            || (t_pre_point_time > 0.0))
    {
        if(((delts < 0.0) || (delts > LIMIT_SEC_RADIO)))
        {
            delts = 0;
        }

        for (i = 0; i < 3; i++)
        {
            //if(((delts > 0.0) && (delts < LIMIT_SEC_RADIO)))
                rt[i] = r0[i] + v0[i] * ((delts + t_pre_point_time)); // m/s
            //else
            //    rt[i] = r0[i] + v0[i] * ((t_pre_point_time)); // m/s
        }
        return TRUE;
    }
    else
#endif
    { //暂时不需要前瞄时间
        for (i = 0; i < 3; i++)
        {
            rt[i] = r0[i]; // m/s
        }
        return FALSE;
    }
}

 /*
  * 功能：计算当前时刻惯性系下的地面站的位置矢量 [liubofei]
  */
 void MrRsta_i(double ae2i[3][3], double r0[3], double rt[3])
 {
     uint8_tt i = 0, j = 0;

     //memset(rt, 0, 3 * sizeof(double));  // 初始化输出向量

     for (i = 0; i < 3; i++)
     {
         rt[i] = 0.0;
         for(j = 0; j < 3; j++)
             rt[i] += ae2i[i][j] * r0[j];
     }
 }
/*
 * 功能：当前时刻微波系下指向矢量计算
 * 输入：当前时刻syst，广播时间戳t0，广播惯性系到本体系转换矩阵Ai2b，本体系相对惯性系角速度wbi
 * 输入：当前时刻惯性系的本星位置矢量r_aa，当前时刻惯性系的邻星的位置矢量r_bb。
 * 备注：
 */
bool_tt MrPointVecCal(double syst_ms, const TypeMrdrRadio *radio, TypeMrdrParam *param, TypeMrdrCal *pcal)
{
    uint32_tt i = 0;
    double delts = 0.0, wbi_rad[3] = {0.0, 0.0, 0.0}, modwbi_rad = 0.0, ri_aa2bb[3] = {0.0, 0.0, 0.0};
    TypeQuat quat_i2b = {1.0, {0.0, 0.0, 0.0}}, dquat = {1.0, {0.0, 0.0, 0.0}};
    TypeQuat quat_tmp = {1.0, {0.0, 0.0, 0.0}};
    double mat_tmp[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double vec_tmp[3] = {0.0, 0.0, 0.0};
    bool_tt result = FALSE;

    /* 计算惯性系下的地面站相对于本星的位置矢量并归一化 */
    for (i = 0; i < 3; i++) {
      #if 0
        wbi_rad[i] = radio->wbi_deg[i] * DEG2RAD; //将角度从度（°）转换为弧度（rad）
      #else
        wbi_rad[i] = radio->wbi_deg[i]; //目前单位是 弧度，不需要转换，直接赋值
      #endif
        ri_aa2bb[i] = pcal->rsta_i[i] - pcal->rsat_i[i]; //rsat2sta_i  第一步
        sci_printf("\r\n [0000] rsat2sta_i[%d]=%.10f \r\n", i, ri_aa2bb[i]);

    }
    modwbi_rad = ModuleVec(wbi_rad, 3); // => norm(wbi) //欧几里得范数：这是最常见的模长计算，适用于物理系统中的速度、加速度等向量。
    VecNormal(ri_aa2bb, 3); //归一化

    for(i = 0; i < 3; i++)
    {
        sci_printf("\r\n [1111] rsat2sta_i[%d]=%.10f \r\n", i, ri_aa2bb[i]);
    }


    /* 当前时刻惯性系到本体系的姿态转换矩阵 */
//    delts = ((syst_ms - radio->t0_ms) + 200) / 1000.0; //ms -> s
//    delts = (200) / 1000.0; //ms -> s
    delts = ((syst_ms - radio->t0_ms))/10000.0; //s
#if 1
    //与STK仿真法保持一致，暂时关闭 //暂时不需要前瞄时间
    if ((((delts > 0.0) && (delts < LIMIT_SEC_RADIO))
            || ((DblEqual(delts, 0.0, DBL_MINI) == TRUE))) //&& (DblEqual(modwbi_rad, 0.0, DBL_MINI) == FALSE)
            || (param->pre_point_time > 0)
            )
    {
        if(((delts < 0.0) || (delts > LIMIT_SEC_RADIO)))
        {
            delts = 0;
        }

        sci_printf("\r\n TIME ... TIME ... TIME ... \r\n");
        dquat.W = cos(0.5 * modwbi_rad * (delts + param->pre_point_time));// m/s

        for (i = 0; i < 3; i++)
        {
            dquat.Vec[i] = sin(0.5 * modwbi_rad * (delts + param->pre_point_time)) * wbi_rad[i] / modwbi_rad; //m/s
        }
        result = TRUE;
    }
    else
#endif
    {

        //暂时不需要前瞄时间
        dquat.W      = 1.0;
        dquat.Vec[0] = 0.0;
        dquat.Vec[1] = 0.0;
        dquat.Vec[2] = 0.0;

        result = FALSE;
    }

    // Fun_Q2C[Fun_C2Q(Ai2b) * q] 四元数
    quat_i2b = matrixConvQuat(radio->Ai2b); //余弦矩阵转四元数
    quat_tmp = QuatMulQuat(quat_i2b, dquat);
    QuatConvMatrix(quat_tmp, mat_tmp);

    /* 计算本星本体系下邻星相对于本星的位置矢量并归一化 */
    Matrix33MulVec3(mat_tmp, ri_aa2bb, vec_tmp);
    VecNormal(vec_tmp, 3);

    /* 计算在馈电坐标系下的表示并归一化 */
    Matrix33MulVec3(param->Ab2wb, vec_tmp, pcal->rwb_aa2bb);
    VecNormal(pcal->rwb_aa2bb, 3);

    return result;
}

/* 
 * 功能：指向角度计算
 * 输入：微波坐标系的相对矢量
 * 输出：指向角度
 * 备注
 */
/*
    //之前的对应关系
    
    .fai_zero     = 148.3642,           // 零位偏航角，0° //[Y轴 148.3642°]
    .theta_zero   = 168.2708,           // 零位俯仰角，0° //[X轴 168.2708°]
	
    【】【】【】【】【】【】【】【】【】【】【】【】
    【】
    【】	fai		->	方位角度    -> Y 轴
    【】	theta	->	俯仰角      -> X 轴
    【】
    【】【】【】【】【】【】【】【】【】【】【】【】
	
	//现在 昆仑是：[注意一下]
	【】【】【】【】【】【】【】【】【】【】【】【】
    【】
    【】	fai		->	方位角度    -> X 轴
    【】	theta	->	俯仰角      -> Y 轴
    【】
    【】【】【】【】【】【】【】【】【】【】【】【】
	
*/
void MrPointAngCal(const TypeMrdrParam *param, double rwb_aa2bb[3], double *pfai, double *ptheta)
{
    //liubofei
    double tmp = 0.0;
    double modrwb_aa2bb = 0.0;

    /* 指向角度计算 */
//    tmp     = sqrt(rwb_aa2bb[1] * rwb_aa2bb[1] + rwb_aa2bb[2] * rwb_aa2bb[2]); // 计算出来 和 使用 ModuleVec() 函数值一样
    modrwb_aa2bb = ModuleVec(&rwb_aa2bb[1], 2); // => norm(r_sat2sta_kd(2:3) //欧几里得范数：这是最常见的模长计算，适用于物理系统中的速度、加速度等向量。
    sci_printf("tmp =[ %.10f ]  modrwb_aa2bb = [ %.10f ]\r\n", tmp, modrwb_aa2bb);

    *pfai   = atan2(-rwb_aa2bb[1], rwb_aa2bb[2]); //方位角
    *ptheta = atan2(rwb_aa2bb[0], modrwb_aa2bb); //俯仰角 [对应算法里的 atan2d(r_sat2sta_kd(1),norm(r_sat2sta_kd(2:3))) ]

    /* 指向角度进行限幅处理 */
    *pfai   = *pfai * RAD2DEG; //弧度 -> 度
    *ptheta = *ptheta * RAD2DEG; //弧度 -> 度


    sci_printf("[0000] pfai =[ %.10f ]  ptheta = [ %.10f ]\r\n", *pfai, *ptheta);

    *pfai   = DblLimitRange(*pfai, param->fai_llim, param->fai_hlim); // 角度限幅
    *ptheta = DblLimitRange(*ptheta, param->theta_llim, param->theta_hlim); // 角度限幅

    sci_printf("[1111 Xian Fu] pfai =[ %f ]  ptheta = [ %f ]\r\n", *pfai, *ptheta);

    MrdrCal.track_angle_fai =   *pfai + MrdrParam.fai_zero; //电机的绝对角度 [目标角度] [遥测]
    MrdrCal.track_angle_theta =   *ptheta + MrdrParam.theta_zero;

    sci_printf("[Y-C] MrdrCal.track_angle_fai =[ %f ]  MrdrCal.track_angle_theta = [ %f ]\r\n", MrdrCal.track_angle_fai, MrdrCal.track_angle_theta);

    sci_printf("\r\n");

///目标角度 【参数复制到遥测里】
//    解算出的偏航角角度信息 *65536/360  返回给遥测 使用 int16,  负数需要补码
//    解算出的俯仰角角度信息
//    馈电的目标指向角度
}
#if 1
/*
 * 功能：控制指令计算
 * 输入：目标角度，采集角度
 * 输出：转速
 * 备注：
 */
void MrCtrlCmdCal_backup(const TypeMrdrEngIn *eng_in, const TypeMrdrCollect *collect, const TypeMrdrParam *param, double cmd[2])
{
    uint32_tt i;
    double dang[2] = {0.0, 0.0}, spdcmd[2] = {0.0, 0.0};        // [0]/[1],fai/theta

    /* 输入角度偏差PI控制计算转速, 对积分项进行限幅 */
    dang[0] = eng_in->ang_aim[0] - collect->fai_m;
    dang[1] = eng_in->ang_aim[1] - collect->theta_m;

    for (i= 0; i < 2; i++) {
        if (eng_in->eng_mode[i] == ENG_MODE_SPEED) {
            //CtrlCmdInt[i] = param->Ki[i] * dang[i];       //jinzhen
            //CtrlCmdInt[i] = DblLimitRange(CtrlCmdInt[i], -param->Um[i], param->Um[i]);
            spdcmd[i]   = param->Kp * dang[i] + CtrlCmdInt[i];
        }
    }
    cmd[0] = DblLimitRange(spdcmd[0], -param->wfai_lim, param->wfai_lim);
    cmd[1] = DblLimitRange(spdcmd[1], -param->wtheta_lim, param->wtheta_lim);

//    sci_printf("cmd[0] = %f cmd[1]=%f\r\n", cmd[0], cmd[1]);
}
#endif
/* 单轴PID控制计算 [XY_03 / KL] */
/*
 * 功能：控制指令计算
 * 输入：目标角度，采集角度，频率周期
 * 输出：转速
 * 备注：
 */
uint8_tt g_Agl_C_flag = 0;
static float calculateAxisControl(float Agl0, float Agl_T, float Fre_ctrl, ControlParams* param, PIDState* state)
{

/*
   // 首拍处理
    if(1 == MrdrRect.ck_cnt)
    {
        state_fai = {0};     // 状态初始化

        Agl_last = Agl0; // 当前角度 -> 上一拍的电机角度  //Agl_last = Agl0;
        Agl_T_last = Agl_T;         // 电机目标角度 ->  //Agl_T_last = Agl_T;
        state_fai。wT_last = 0; //上一拍指令角速度

        MrdrRect.ck_cnt = 0; // 重新赋值，防止一直进入
    }
*/
    float Agl_C, Ac, wT, wc, w_lim, Agl_lim, Agl_C_lim;

    g_Agl_C_flag = 0;

    // 计算控制用角度和角速度 // 计算角度
    Agl_C = Agl_T - Agl0; // fai - fai_m //Agl_T - Agl0 // //传入计算出的角度 - 实时采集的角度(扣除零位角度)


    sci_printf("-param->wlim=%f param->wlim=%f Agl_T=%f  Agl0=%f  Agl_C=%f\r\n", -param->wlim, param->wlim, Agl_T, Agl0, Agl_C);

#if 0
    // 需要转动的角度 绝对值 < 1.0 度 固定频率

    if(fabs(Agl_C) < 1.0)
    {
        g_Agl_C_flag = 1;
        return state->v_last;
    }
#endif

    // 计算目标角速度(带限制)
    wT = DblLimitRange_Track((Agl_T - state->Agl_T_last)*Fre_ctrl, state->wT_last, -param->wlim, param->wlim); // 角度限幅

    //计算角速度误差
    wc = wT - state->v_last;

    // 计算积分控制角
    w_lim = fmin(param->wlim, param->kw * sqrt(2 * param->alim * fabsf(Agl_C)));  //sqrt 是double  sqrtf 是float
    Agl_lim = param->kd / param->kp * w_lim;
    Agl_C_lim = fmax(-Agl_lim, fmin(Agl_C, Agl_lim));
    // 积分项计算(带抗饱和)
    state->ui = state->ui + param->ki * Agl_C_lim / Fre_ctrl;
    state->ui = DblLimitRange(state->ui, -param->um, -param->um);

    //加速度限幅
    Ac = param->kp * Agl_C_lim + param->kd *wc + state->ui;
    Ac = DblLimitRange(Ac, -param->alim, param->alim);

    //角速度限幅
    state->v = state->v_last + Ac / Fre_ctrl;
    state->v = DblLimitRange(state->v, -param->wlim, param->wlim);

    // 更新状态变量
    state->v_last = state->v;
    state->Agl_last = Agl0;
    state->Agl_T_last = Agl_T;
    state->wT_last = wT;

    sci_printf("state->v_last=%f state->Agl_last=%f, Agl_T_last=%f, state->wT_last=%f\r\n", state->v_last, state->Agl_last, state->Agl_T_last, state->wT_last);

    return state->v;
}

/*
 * [XY_03 / KL]
 * 功能：控制指令计算
 *
 */
void MrCtrlCmdCal(const TypeMrdrEngIn *eng_in, const TypeMrdrCollect *collect, const TypeMrdrParam *param, double cmd[2]) // 电机目标角度 [TypeMrdrEngIn *eng_in]， 当前角度 [TypeMrdrCollect *collect]
{
    uint32_tt i;
    double dang[2] = {0.0, 0.0}, spdcmd[2] = {0.0, 0.0};        // [0]/[1],fai/theta
//    uint32_tt Fre_ctrl = 10; //10HZ 0.1s 一次 ==> 1/0.1  0.1 是传进来的值
    float Fre_ctrl = 10; //10HZ 0.1s 一次 ==> 1/0.1  0.1 是传进来的值

    float v_ret = 0.0;

//    sci_printf("[0000]MrdrEngIn.ang_aim[fai X] =%f MrdrEngIn.ang_aim[theta Y] =%f collect->fai_m=%f collect->theta_m=%f\r\n", eng_in->ang_aim[0], eng_in->ang_aim[1], collect->fai_m, collect->theta_m); //MrdrEngIn.ang_aim
//    sci_printf("[0000]collect->fai_m_xb =%f collect->theta_m_xb =%f \r\n", collect->fai_m_xb, collect->theta_m_xb);

   // 首拍处理
    if(1 == MrdrRect.ck_cnt)
    {
//        sci_printf("Kd=%f ki=%f kp=%f mbjd_fai=%f mbjd_theta=%f\r\n", param->Kd, param->Ki, param->Kp, eng_in->ang_aim[0], eng_in->ang_aim[1]);

      //  axis_state.fai = (PIDState){0};       // 状态初始化清零
      //  axis_state.theta = (PIDState){0};     // 状态初始化清零
        memset(&axis_state.fai, 0, sizeof(PIDState));
        memset(&axis_state.theta, 0, sizeof(PIDState));
        memset(&axis_params.fai_theta, 0, sizeof(ControlParams));

        axis_params.fai_theta.kd = param->Kd;
        axis_params.fai_theta.ki = param->Ki;
        axis_params.fai_theta.kp = param->Kp;
        axis_params.fai_theta.alim = param->a_lim; // a 加速度 a_max
        axis_params.fai_theta.wlim = param->w_lim; // v 速度  v_max
        axis_params.fai_theta.kw = param->kw;
        axis_params.fai_theta.um = param->Um;

 //       Agl_T_fai = eng_in->ang_aim[0]; //Agl_T;
 //       Agl_T_theta = eng_in->ang_aim[1]; //Agl_T;

#if 1
        axis_state.fai.Agl_last = collect->fai_m; // 当前角度 -> 上一拍的电机角度  //Agl_last = Agl0;
        axis_state.theta.Agl_last = collect->theta_m; // 当前角度 -> 上一拍的电机角度  //Agl_last = Agl0;
#else
        axis_state.fai.Agl_last = collect->fai_m_xb; // 当前角度 -> 上一拍的电机角度  //Agl_last = Agl0;
        axis_state.theta.Agl_last = collect->theta_m_xb; // 当前角度 -> 上一拍的电机角度  //Agl_last = Agl0;
#endif
        axis_state.fai.Agl_T_last = eng_in->ang_aim[0]; //Agl_T_fai;         // 电机目标角度 ->  //Agl_T_last = Agl_T;
        axis_state.theta.Agl_T_last = eng_in->ang_aim[1]; //Agl_T_theta;     // 电机目标角度 ->  //Agl_T_last = Agl_T;

        axis_state.fai.wT_last = 0; //上一拍指令角速度
        axis_state.theta.wT_last = 0; //上一拍指令角速度

        axis_state.fai.v = 0;
        axis_state.theta.v = 0;
        axis_state.fai.v_last = 0;
        axis_state.theta.v_last = 0;

        MrdrRect.ck_cnt = 0; // 重新赋值，防止一直进入
    }

//    Agl0_fai = collect->fai_m;
//    Agl0_theta = collect->theta_m;
        if (eng_in->eng_mode[0] == ENG_MODE_SPEED) //fai
        {
            sci_printf("XXXXXXXX  collect->theta_m = %f  eng_in->ang_aim[0]=%f\r\n", collect->theta_m, eng_in->ang_aim[0]);
            cmd[0] = calculateAxisControl(collect->fai_m, eng_in->ang_aim[0], Fre_ctrl, &axis_params.fai_theta, &axis_state.fai);// 参数：采集角度，目标角度，频率。
        }
        if(eng_in->eng_mode[1] == ENG_MODE_SPEED) //theta
        {
            sci_printf("YYYYYYYY  collect->theta_m = %f  eng_in->ang_aim[1]=%f\r\n", collect->theta_m, eng_in->ang_aim[1]);
            cmd[1] = calculateAxisControl(collect->theta_m, eng_in->ang_aim[1], Fre_ctrl, &axis_params.fai_theta, &axis_state.theta);
        }
}

/* 控制指令的极性处理 */
void MrCtrlCmdPol(const TypeMrdrEngIn *eng_in, const TypeMrdrParam *param, TypeMrdrCal *pcal)
{
    uint32_tt i;
    for (i = 0; i < 2; i++) {
        if (eng_in->eng_mode[i] == ENG_MODE_SPEED) {
#if 0
//区分使用
            if(MrdrRadio.track_mode == MRDR_MODE_PROTRACK) //在程控模式下
#endif
            {

                sci_printf("MrdrCal.fai_aim=%f, MrdrParam.fai_zero=%f  [ MrdrCollect.fai_m = %f ]\r\n", MrdrCal.fai_aim, MrdrParam.fai_zero, MrdrCollect.fai_m_xb);
                sci_printf("MrdrCal.theta_aim=%f, MrdrParam.theta_zero=%f  [ MrdrCollect.theta_m = %f ]\r\n", MrdrCal.theta_aim, MrdrParam.theta_zero, MrdrCollect.theta_m_xb);

                if((eng_in->eng_mode[0] == ENG_MODE_SPEED) && (0 == i))
                {
                    if (((MrdrCal.fai_aim + MrdrParam.fai_zero) - (MrdrCollect.fai_m_xb)) > 0.0) //目标角度 - 实际角度  > 0 正转 ;   < 0 反转 //liubofei
                    {
                        pcal->eng_dir[0] = ENG_DIR_POS;  /* 电机正转向 */
                        sci_printf("[Cheng-Kong]-[fai]-[ZhengZhuan]ENG_DIR_POS...ENG_DIR_POS...\r\n");
                    } else
                    {
                        pcal->eng_dir[0] = ENG_DIR_NEG; /* 电机负转向 */
                        sci_printf("[Cheng-Kong]-[fai]-[FanZhuan]ENG_DIR_NEG...ENG_DIR_NEG...\r\n");
                    }
                }
                if((eng_in->eng_mode[1] == ENG_MODE_SPEED) && (1 == i))
                {
                    if (((MrdrCal.theta_aim + MrdrParam.theta_zero) - (MrdrCollect.theta_m_xb)) > 0.0) //目标角度 - 实际角度  > 0 正转 ;   < 0 反转 //liubofei
                    {
                        pcal->eng_dir[1] = ENG_DIR_POS;  /* 电机正转向 */
                        sci_printf("[Cheng-Kong]-[theta]-[ZhengZhuan]ENG_DIR_POS...ENG_DIR_POS...\r\n");
                    } else
                    {
                        pcal->eng_dir[1] = ENG_DIR_NEG; /* 电机负转向 */
                        sci_printf("[Cheng-Kong]-[theta]-[FanZhuan]ENG_DIR_NEG...ENG_DIR_NEG...\r\n");
                    }
                }
            }
#if 0
//区分使用
            else
            {
                if (pcal->eng_spdcmd[i] > 0.0)
                {
                    pcal->eng_dir[i] = ENG_DIR_POS;  /* 电机正转向 */
    //                sci_printf("[ZhengZhuan]ENG_DIR_POS...ENG_DIR_POS...\r\n");
                } else
                {
                    pcal->eng_dir[i] = ENG_DIR_NEG; /* 电机负转向 */
    //                sci_printf("[FanZhuan]ENG_DIR_NEG...ENG_DIR_NEG...\r\n");
                }
            }
#endif

            if (DblEqual(param->step_angle, 0.0, DBL_MINI) == FALSE) {
                if(g_Agl_C_flag)
                    pcal->eng_freq[i] = 7.0;
                else
                    pcal->eng_freq[i] = fabs(pcal->eng_spdcmd[i]) * 100.0 / param->step_angle; //param->redu_ratio = 100.0  //频率

            }
            pcal->eng_step[i] = 1000.0;

            sci_printf("... eng_freq[%d]=%f  eng_step[%d]=%f ...\r\n",  i, pcal->eng_freq[i], i, pcal->eng_step[i]);

        }
    }
}

/*
 * 功能：矩形搜索
 * 输入：广播的信号强度signal
 * 输出：
 * 备注：
 */
//void MrRecSearch(double signal, const TypeMrdrCollect *collect, const TypeMrdrParam *param, TypeMrdrRect *prect)
void MrRecSearch(float signal_power, double fai_cmd_deg, double theta_cmd_deg, const TypeMrdrCollect *collect, TypeMrdrRect *prect, const TypeMrdrParam *param)
{
#if 0
    if (prect->cyc_cnt++ > 0) {
        /* 当前信号强度大于信号初值，记下最优方位角 */
        if(signal > prect->signalpower_last) {
            prect->signalpower_last = signal;
            prect->fai_opt   = collect->fai_m;
            prect->theta_opt = collect->theta_m;   
        }
        /* 若广播信号强度大于阈值，置flag=1；否则判反馈角度和初始化的差值；
         * 否则计算角度指令
         */
        if (signal > param->signal_power_lim) { 
            prect->ok_flag   = 1;
            prect->fai_opt   = collect->fai_m;
            prect->theta_opt = collect->theta_m; 
            return;

        } else if(prect->cyc_cnt > param->rect_max) {
            prect->ok_flag = 2;
            return;

        }  else if ((fabs(prect->fai_cmd - collect->fai_m) < param->fai_min) && 
                    (fabs(prect->theta_cmd - collect->theta_m) < param->theta_min)) {
            if ((prect->cyc_cnt % 2) == 1) {
                prect->fai_cmd   = prect->fai_cmd  + pow(-1.0, 0.5*(prect->cyc_cnt-1)) * 0.5 * (prect->cyc_cnt+1) * param->fai_step;
            } else {
                prect->theta_cmd = prect->theta_cmd - pow(-1.0, 0.5*prect->cyc_cnt) * 0.5 * prect->cyc_cnt * param->theta_step; 
            }
        } else {
            ;
        }
    } else {
        prect->fai_cmd   = MrdrCal.fai_aim;   // 首拍进行初始化处理
        prect->theta_cmd = MrdrCal.theta_aim;
        prect->signalpower_last = signal;
        prect->fai_opt   = collect->fai_m;
        prect->theta_opt = collect->theta_m;
        prect->ok_flag   = 0;
     }
#else

    static int find_axis_last = 0;
    static double signal_power_last = 0.0;
    static int find_dir_last = 1;
    static int find_dir2_last = 1;
    static int find_axis = 0; //默认优先搜索X轴
    static int find_dir = 1; //默认优先正装搜索
    static int find_dir2 = 1; //默认优先正装搜索
    static int cnt1 = 0;
    static int cnt2 = 0;
    static int search_num = 0;
    static int search_flag_last = 0;


    if(1 == prect->ck_cnt_serch) //首拍
    {
        find_axis = 0;
        find_axis_last = find_axis;
        signal_power_last = signal_power;
        find_dir_last = find_dir;
        find_dir2_last = find_dir2;
        search_flag_last = 0;
        search_num = 0;

        cnt1 = 0;
        cnt2 = 0;

        sci_printf("\r\n find_dir_last=%d  find_dir=%d  find_axis_last=%d search_flag_last=%d\r\n", find_dir_last, find_dir, find_axis_last, search_flag_last);
        sci_printf("signal_power=%f\r\n", signal_power);
        prect->ck_cnt_serch = 0;
    }

    // 计算命令角度
    prect->fai_cmd = fai_cmd_deg + find_dir_last * find_axis_last * cnt1 * param->fai_step ;
    prect->theta_cmd = theta_cmd_deg + find_dir2_last * find_axis_last * cnt2 * param->theta_step;
    prect->search_flag = search_flag_last;

    sci_printf("prect->fai_cmd=%f  prect->theta_cmd=%f prect->search_flag=%d \r\n", prect->fai_cmd, prect->theta_cmd, prect->search_flag);


    // 检查是否进入搜索周期 搜索周期2s
//    if((MrdrRect.search_cnt_cmd % 20) != 0)
//    if(SEARCH_CNT == prect->search_cnt_cmd ) // 2s
    if(SEARCH_CNT != prect->search_cnt_cmd ) // 2s
    {
        sci_printf("... ... Serch Cnt <<<<<<<< 2S ... ... \r\n");
        // 不搜索，更新持久变量并返回
        find_axis_last = find_axis;
        signal_power_last = signal_power;
        find_dir_last = find_dir;
        find_dir2_last = find_dir2;
        search_flag_last = prect->search_flag;
        return;
    }
    else
    {
        sci_printf("... ... Serch Cnt ======== 2S ... ... \r\n");
        sci_printf("... ... Serch Cnt ======== 2S ... ... \r\n");
        prect->search_cnt_cmd = 0;
    }

    // 检查信号功率是否过低
    if (signal_power <= param->signal_power_low)
    {
        sci_printf(" signal_power <= param->signal_power_low return ...\r\n");
        prect->search_flag = 0;
        find_axis_last = find_axis;
        signal_power_last = signal_power;
        find_dir_last = find_dir;
        find_dir2_last = find_dir2;
        search_flag_last = prect->search_flag;
        return;
    }

    // 检查跟踪误差  需要转动到的目标角度 - 实际的目标角度(扣除零位的)
    if (fabs(prect->fai_cmd - collect->fai_m) > param->fai_err_min ||
        fabs(prect->theta_cmd - collect->theta_m) > param->theta_err_min)
    {
        sci_printf("   >>>>>>>> param->fai_err_min ... return\r\n");

        prect->search_flag = -1;
        find_axis_last = find_axis;
        signal_power_last = signal_power;
        find_dir_last = find_dir;
        find_dir2_last = find_dir2;
        search_flag_last = prect->search_flag;
        return;
    }

    // 检查禁止搜索条件
    if (fabs(find_dir * find_axis * cnt1 * param->fai_step) > param->fai_stop ||
        fabs(find_dir2 * (1 - find_axis) * cnt2 * param->theta_step) > param->theta_stop)
    {
        sci_printf(">>>>>>>> param->fai_stop\r\n");

        prect->search_flag = 4;
        find_axis_last = find_axis;
        signal_power_last = signal_power;
        find_dir_last = find_dir;
        find_dir2_last = find_dir2;
        search_flag_last = prect->search_flag;
        return;
    }

    // 检查信号功率是否足够高
    if (signal_power >= param->signal_power_high)
    {
        sci_printf("signal_power >>>>>>>>========== param->signal_power_high\r\n");

        prect->fai_cmd = fai_cmd_deg + find_dir * find_axis * cnt1 * param->fai_step;
        prect->theta_cmd = theta_cmd_deg + find_dir2 * (1 - find_axis) * cnt2 * param->theta_step;
        prect->search_flag = 3;
        find_axis_last = find_axis;
        signal_power_last = signal_power;
        find_dir_last = find_dir;
        find_dir2_last = find_dir2;
        search_flag_last = prect->search_flag;
        return;
    }

    // 开始搜索
    prect->search_flag = 0;

    switch (find_axis)
    {
        case 0:   // 绕X轴搜索
            sci_printf("Serch XXXXXXXXXXXXXXXXXXXX\r\n");
            prect->search_flag = 1;
            search_num++;

            if (signal_power >= signal_power_last) {
                cnt1++;
                prect->fai_cmd = fai_cmd_deg + find_dir * (1 - find_axis) * cnt1 * param->fai_step;
                prect->theta_cmd = theta_cmd_deg + find_dir2 * find_axis * cnt2 * param->theta_step;
            } else {
                cnt1++;
                if (find_dir == find_dir_last) {
                    find_dir = -find_dir;
                    prect->fai_cmd = fai_cmd_deg + find_dir * (1 - find_axis) * cnt1 * param->fai_step;
                    prect->theta_cmd = theta_cmd_deg + find_dir2 * find_axis * cnt2 * param->theta_step;
                } else {
                    find_axis = 1;
                    find_dir2 = find_dir2_last;
                }
            }

            if (search_num >= param->switch_step)
            {
                find_axis = 1;
                find_dir2 = find_dir2_last;
                search_num = 0;
            }
            break;

        case 1:   // 绕Y轴搜索
            sci_printf("Serch YYYYYYYYYYYYYYYYYYYYYYYY\r\n");

            prect->search_flag = 2;
            search_num++;

            if (signal_power >= signal_power_last)
            {
                cnt2++;
                prect->fai_cmd = fai_cmd_deg + find_dir * (1 - find_axis) * cnt1 * param->fai_step;
                prect->theta_cmd = theta_cmd_deg + find_dir2 * find_axis * cnt2 * param->theta_step;
            } else
            {
                cnt2++;
                if (find_dir2 == find_dir_last)
                {
                    find_dir2 = -find_dir2;
                    prect->fai_cmd = fai_cmd_deg + find_dir * (1 - find_axis) * cnt1 * param->fai_step;
                    prect->theta_cmd = theta_cmd_deg + find_dir2 * find_axis * cnt2 * param->theta_step;
                } else
                {
                    find_axis = 0;
                    find_dir = find_dir_last;
                }
            }

            if (search_num >= param->switch_step)
            {
                find_axis = 0;
                find_dir = find_dir_last;
                search_num = 0;
            }
            break;

        default:  // 不搜索
            prect->fai_cmd = fai_cmd_deg;
            prect->theta_cmd = theta_cmd_deg;
            break;
    }
    // 更新持久变量
    find_axis_last = find_axis;
    signal_power_last = signal_power;
    find_dir_last = find_dir;
    find_dir2_last = find_dir2;
    search_flag_last = prect->search_flag;

#endif
}

/* 极性零位处理 */
void MrPolZeroCal(const TypeMrdrParam *param, TypeMrdrCollect *collect)
{
    /* 采集的原始角度，减去零位。预设[-180°，180°] */
    collect->fai_m = collect->fai_m_xb - param->fai_zero;
    collect->theta_m = collect->theta_m_xb - param->theta_zero;

//    sci_printf(" fai_col-zero-adj is %f %f %f \r\n",collect->fai_m_xb, param->fai_zero, collect->fai_m);
//    sci_printf(" theta_col-zero-adj is %f %f %f \r\n",collect->theta_m_xb, param->theta_zero, collect->theta_m);

    collect->fai_m = MainRange(collect->fai_m, -180, 180);
    collect->theta_m = MainRange(collect->theta_m, -180, 180);
}
