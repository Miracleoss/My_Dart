/**
 * @file crt_booster.cpp
 * @brief Dart booster control.
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_booster.h"
#include <float.h>

/* Private constants ---------------------------------------------------------*/

static constexpr float kPullPrepTarget = 0.9f; //pull电机预备发射位置，单位：行程比（0~1）
static constexpr uint16_t kShootCooldownMs = 300;//发射后冷却时间，单位：ms
static constexpr uint16_t kDownLockServoCloseDelayMs = 400;//下锁舌闭合延时，单位：ms
static constexpr uint16_t kFireHoldMs = 500;//发射后保持时间，单位：ms
static constexpr uint16_t kPrepTimeoutMs = 3000;//预备发射超时，单位：ms
static constexpr uint16_t kDownLockTimeoutMs = 3000;//下锁到位超时，单位：ms
static constexpr float kPushDownLimitOvershoot = 0.035f;//位置环向下目标略超极限的量，单位：行程比
static constexpr float kPushUpLimitOvershoot = 0.050f;//位置环向上目标略超极限的量，单位：行程比
static constexpr float kPushBackoffRatio = 0.02f;//上极限回退比例，单位：行程比（0~1），需按实际机构调
static constexpr float kPullReadyTolerance = 0.005f;//预备发射位置误差容忍度，单位：行程比（0~1）

static constexpr float CalibrationFinishPushPosition = 0.90f;//push电机校准完成后的常驻位置，单位：行程比（0~1）
float pull_hold_after_calib_pos = 0.9f;//pull电机常驻位置0.9

// 锚点刷新偏差记录（度），实测打滑量后据此定钳位阈值
float debug_push_refresh_delta_forward = 0.0f;
float debug_push_refresh_delta_backward = 0.0f;

/* GPIO snapshots ------------------------------------------------------------*/

int PB3_GPIO = 0;
int PD7_GPIO = 0;
int PA5_GPIO = 0;

//新镖架暂时用IO口PA9作为压块上侧检测开关，后续改为光电开关
int PA9_GPIO = 0;
//新镖架暂时用IO口PE7作为压块下侧检测开关
int PE7_GPIO = 0;
//新镖架暂时用IO口PE2作为PUll电机上限检测开关
int PE2_GPIO = 0;

/* EXTI event latches --------------------------------------------------------*/

static volatile bool pb3_press_event_latched = false;
volatile uint32_t pb3_exti_irq_count = 0;
volatile uint32_t pb3_event_consumed_count = 0;

static volatile bool pd7_press_event_latched = false;
volatile uint32_t pd7_exti_irq_count = 0;
volatile uint32_t pd7_event_consumed_count = 0;

static volatile bool pa5_press_event_latched = false;
volatile uint32_t pa5_exti_irq_count = 0;
volatile uint32_t pa5_event_consumed_count = 0;

static volatile bool pa9_press_event_latched = false;
volatile uint32_t pa9_exti_irq_count = 0;
volatile uint32_t pa9_event_consumed_count = 0;

static volatile bool pe7_press_event_latched = false;
volatile uint32_t pe7_exti_irq_count = 0;
volatile uint32_t pe7_event_consumed_count = 0;

static volatile bool pe2_press_event_latched = false;
volatile uint32_t pe2_exti_irq_count = 0;
volatile uint32_t pe2_event_consumed_count = 0;

/* Cross-module state --------------------------------------------------------*/

uint8_t enable_booster_flag = 0;
bool Push_Calibration_Finished = false;
bool Pull_Calibration_Finished = false;
bool Referee_Allow_Shoot = false;

Class_MiniPC *MiniPC_For_Booster = nullptr;
Class_Referee *Referee_For_Booster = nullptr;

/* Shooting flow state -------------------------------------------------------*/

int dart_fired_count = 0;

static bool minipc_fallback_prev = false;
static bool referee_allow_prev = false;
static uint32_t shoot_cmd_token = 0;
static uint32_t shoot_cmd_token_consumed = 0;
static bool shooting_cycle_active = false;

static bool Pull_Is_Finite(float value)
{
    return value >= -FLT_MAX && value <= FLT_MAX;
}

static float Pull_Clamp_Unit_Ratio(float ratio)
{
    if (ratio < 0.0f)
    {
        return 0.0f;
    }
    if (ratio > 1.0f)
    {
        return 1.0f;
    }
    return ratio;
}

void Update_Referee_Allow_Edge()
{
    // ============ 上位机离线保底备案 ============
    // 条件: 上位机掉线 + 比赛已开始 + 舱门已开启 → 自动置位 Referee_Allow_Shoot
    // 使用裁判系统实时数据（UART10直连），非上位机转发
    if (MiniPC_For_Booster != nullptr && Referee_For_Booster != nullptr &&//空指针保护
        MiniPC_For_Booster->Get_MiniPC_Status() == MiniPC_Status_DISABLE)
    {
        bool game_started = (Referee_For_Booster->Get_Game_Stage() == Referee_Game_Status_Stage_BATTLE);
        bool hatch_open = (Referee_For_Booster->Get_Dart_Command_Status() == Referee_Data_Robot_Dart_Command_Status_OPEN);
        bool fallback_condition = game_started && hatch_open;
        if (fallback_condition && !minipc_fallback_prev && Push_Calibration_Finished && Pull_Calibration_Finished)
        {
            //一套流程 包括 yaw跑到固定的位置 发射
            // Referee_Allow_Shoot = true;//暂时不启用
        }
    }
    minipc_fallback_prev = (MiniPC_For_Booster != nullptr &&
                            MiniPC_For_Booster->Get_MiniPC_Status() == MiniPC_Status_DISABLE);

    // ============ 上位机联合自动化发射 ============
    // 空闲条件：校准完成 + booster使能 + 非发射中 + 非已允许 + 镖未打完
    // 冷却：每发结束后等 300ms 再发起下一次请求
    static uint16_t shoot_cooldown_ms = 0;
    if (shooting_cycle_active || Referee_Allow_Shoot)
    {
        shoot_cooldown_ms = 0;
    }
    else if (shoot_cooldown_ms < kShootCooldownMs)
    {
        shoot_cooldown_ms++;
    }

    bool is_idle_ready = Push_Calibration_Finished && Pull_Calibration_Finished
                         && (enable_booster_flag == 1)
                         && !shooting_cycle_active
                         && !Referee_Allow_Shoot
                         && (shoot_cooldown_ms >= kShootCooldownMs);

    if (MiniPC_For_Booster != nullptr)
    {
        // a) 发射申请：空闲时通过 CAN TX [7] 告诉上位机"我准备好了"
        MiniPC_For_Booster->Set_CAN_Tx_Shoot_Request(is_idle_ready ? 1u : 0u);

        // b) 上位机上升沿检测：CAN RX [4] 从 0→1 时置位 Referee_Allow_Shoot 一次
        static bool prev_allow_shoot_from_minipc = false;
        bool curr_allow_shoot = (MiniPC_For_Booster->Get_CAN_Rx_MiniPC_Allow_Shoot() != 0);
        
        // 暂停期间即使上位机提前给 Allow_Shoot，也不生成本次发射命令
        if (is_idle_ready && curr_allow_shoot && !prev_allow_shoot_from_minipc)
        {
            Referee_Allow_Shoot = true;
        }
        prev_allow_shoot_from_minipc = curr_allow_shoot;
    }

    // ============ 正常Referee_Allow_Shoot边沿检测 ============
    if (Referee_Allow_Shoot && !referee_allow_prev)
    {
        shoot_cmd_token++;
    }
    referee_allow_prev = Referee_Allow_Shoot;
}

extern "C" void Booster_On_PB3_Exti(void)
{
    pb3_exti_irq_count++;
    pb3_press_event_latched = true;
}

extern "C" void Booster_On_PD7_Exti(void)
{
    pd7_exti_irq_count++;
    pd7_press_event_latched = true;
}

extern "C" void Booster_On_PA5_Exti(void)
{
    pa5_exti_irq_count++;
    pa5_press_event_latched = true;
}

extern "C" void Booster_On_PA9_Exti(void)
{
    pa9_exti_irq_count++;
    pa9_press_event_latched = true;
}

extern "C" void Booster_On_PE7_Exti(void)
{
    pe7_exti_irq_count++;
    pe7_press_event_latched = true;
}

extern "C" void Booster_On_PE2_Exti(void)
{
    pe2_exti_irq_count++;
    pe2_press_event_latched = true;
}

bool Consume_PB3_Press_Event()
{
    __disable_irq();
    bool has_event = pb3_press_event_latched;
    pb3_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pb3_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PD7_Press_Event()
{
    __disable_irq();
    bool has_event = pd7_press_event_latched;
    pd7_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pd7_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PA5_Press_Event()
{
    __disable_irq();
    bool has_event = pa5_press_event_latched;
    pa5_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pa5_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PA9_Press_Event()
{
    __disable_irq();
    bool has_event = pa9_press_event_latched;
    pa9_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pa9_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PE7_Press_Event()
{
    __disable_irq();
    bool has_event = pe7_press_event_latched;
    pe7_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pe7_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PE2_Press_Event()
{
    __disable_irq();
    bool has_event = pe2_press_event_latched;
    pe2_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pe2_event_consumed_count++;
    }
    return has_event;
}

float Class_FSM_Push_Calibration::Linear_Map_Position(float curr_angle,
                                                       float angle_start,
                                                       float angle_end,
                                                       float max_length)
{
    if (fabs(angle_end - angle_start) < 0.001f)
    {
        return 0.0f;
    }

    float ratio = (curr_angle - angle_start) / (angle_end - angle_start);
    if (ratio < 0.0f)
    {
        ratio = 0.0f;
    }
    if (ratio > 1.0f)
    {
        ratio = 1.0f;
    }
    return ratio * max_length;
}

float Class_FSM_Pull_Calibration::Linear_Map_Position(float curr_angle,
                                                       float angle_start,
                                                       float angle_end,
                                                       float max_length)
{
    if (fabs(angle_end - angle_start) < 0.001f)
    {
        return 0.0f;
    }

    float ratio = (curr_angle - angle_start) / (angle_end - angle_start);
    if (ratio < 0.0f)
    {
        ratio = 0.0f;
    }
    if (ratio > 1.0f)
    {
        ratio = 1.0f;
    }
    return ratio * max_length;
}

void Class_Booster::Set_Pull_Stroke_Ratio(float stroke_ratio)
{
    if (!Pull_Is_Finite(stroke_ratio))
    {
        return;
    }

    target_position_pull = Pull_Clamp_Unit_Ratio(stroke_ratio);
}

void Class_FSM_Push_Calibration::Push_Calibration_TIM_Status_PeriodElapsedCallback()
{
    Status[Now_Status_Serial].Time++;

    switch (Now_Status_Serial)
    {
    case (0):
    {
        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Push_L.Set_Target_Omega_Radian(speed);
        Booster->Motor_Push_R.Set_Target_Omega_Radian(speed);

        if (Status[Now_Status_Serial].Time == 1)
        {
            (void)Consume_PA9_Press_Event();
        }

        if (PA9_GPIO == 1 && Consume_PA9_Press_Event())
        {
            Booster->Motor_Push_L.Set_Target_Omega_Radian(0.0f);
            Booster->Motor_Push_R.Set_Target_Omega_Radian(0.0f);
            Angle_Forward_L = Booster->Motor_Push_L.Get_Now_Angle();
            Angle_Forward_R = Booster->Motor_Push_R.Get_Now_Angle();
            Set_Status(1);
        }
    }
    break;

    case (1):
    {
        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Push_L.Set_Target_Omega_Radian(-speed);
        Booster->Motor_Push_R.Set_Target_Omega_Radian(-speed);

        if (Status[Now_Status_Serial].Time == 1)
        {
            (void)Consume_PE7_Press_Event();
        }

        if (PE7_GPIO == 1 && Consume_PE7_Press_Event())
        {
            Booster->Motor_Push_L.Set_Target_Omega_Radian(0.0f);
            Booster->Motor_Push_R.Set_Target_Omega_Radian(0.0f);
            Angle_Backward_L = Booster->Motor_Push_L.Get_Now_Angle();
            Angle_Backward_R = Booster->Motor_Push_R.Get_Now_Angle();
            Set_Status(2);
        }
    }
    break;

    case (2):
    {
        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Push_L.Set_Target_Omega_Radian(80.0f);
        Booster->Motor_Push_R.Set_Target_Omega_Radian(80.0f);

        if (Status[Now_Status_Serial].Time == 1)
        {
            (void)Consume_PA9_Press_Event();
        }

        if (PA9_GPIO == 1 && Consume_PA9_Press_Event())
        {
            Booster->Motor_Push_L.Set_Target_Omega_Radian(0.0f);
            Booster->Motor_Push_R.Set_Target_Omega_Radian(0.0f);
            Push_Calibration_Finished = true;
            Set_Status(3);
        }
    }
    break;

    case (3):
    {
        float now_position_l = Linear_Map_Position(Booster->Motor_Push_L.Get_Now_Angle(), Angle_Backward_L, Angle_Forward_L, 1.0f);
        float now_position_r = Linear_Map_Position(Booster->Motor_Push_R.Get_Now_Angle(), Angle_Backward_R, Angle_Forward_R, 1.0f);
        float now_position = (now_position_l + now_position_r) / 2.0f;
        Booster->Set_Now_position_push(now_position);
        Booster->Motor_Push_L.Set_Transform_Angle(now_position);
        Booster->Motor_Push_R.Set_Transform_Angle(now_position);

        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        //test这里用变量 正常用一个常数或者宏定义
        Booster->Motor_Push_L.Set_Target_Radian(CalibrationFinishPushPosition);
        Booster->Motor_Push_R.Set_Target_Radian(CalibrationFinishPushPosition);

        if (Push_Calibration_Finished && Pull_Calibration_Finished)
        {
            Booster->Set_Booster_Control_Type(Booster_Control_Type_NORMAL);
            Set_Status(4);
        }
    }
    break;

    case (4):
    {
        float now_position_l = Linear_Map_Position(Booster->Motor_Push_L.Get_Now_Angle(), Angle_Backward_L, Angle_Forward_L, 1.0f);
        float now_position_r = Linear_Map_Position(Booster->Motor_Push_R.Get_Now_Angle(), Angle_Backward_R, Angle_Forward_R, 1.0f);
        float now_position = (now_position_l + now_position_r) / 2.0f;
        Booster->Set_Now_position_push(now_position);
        Booster->Motor_Push_L.Set_Transform_Angle(now_position);
        Booster->Motor_Push_R.Set_Transform_Angle(now_position);
        //test
        // Booster->Motor_Push_L.Set_Target_Radian(target_position);
        // Booster->Motor_Push_R.Set_Target_Radian(target_position);
    }
    break;

    default:
    {
        Set_Status(0);
    }
    break;
    }
}

void Class_FSM_Pull_Calibration::Pull_Calibration_TIM_Status_PeriodElapsedCallback()
{
    Status[Now_Status_Serial].Time++;

    switch (Now_Status_Serial)
    {
    case (0):
    {
        Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Pull.Set_Target_Omega_Radian(speed);

        if (PE2_GPIO == 1 && Consume_PE2_Press_Event())
        {
            Angle_Forward = Booster->Motor_Pull.Get_Now_Angle();
            Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
            Booster->Motor_Pull.Set_Target_Omega_Radian(0.0f);
            Set_Status(1);
        }
    }
    break;

    case (1):
    {
        Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
        Booster->Motor_Pull.Set_Target_Omega_Radian(-speed);

        if (fabs(Booster->Motor_Pull.Get_Now_Torque()) > Torque_Threshold)
        {
            Set_Status(2);
        }
    }
    break;

    case (2):
    {
        if (Status[Now_Status_Serial].Time > 100)
        {
            Angle_Backward = Booster->Motor_Pull.Get_Now_Angle();
            Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
            Booster->Motor_Pull.Set_Target_Omega_Radian(0.0f);
            Set_Status(3);
        }
        else if (fabs(Booster->Motor_Pull.Get_Now_Torque()) < Torque_Threshold)
        {
            Set_Status(1);
        }
    }
    break;

    case (3):
    {
        Pull_Calibration_Finished = true;
        Set_Status(4);
    }
    break;

    case (4):
    {
        if (Status[Now_Status_Serial].Time == 1)
        {
            Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
            Booster->Motor_Pull.Set_Target_Radian(pull_hold_after_calib_pos);
        }

        float now_position = Linear_Map_Position(Booster->Motor_Pull.Get_Now_Angle(), Angle_Backward, Angle_Forward, 1.0f);
        Booster->Set_Now_position_pull(now_position);
        Booster->Motor_Pull.Set_Transform_Angle(now_position);

        if (Push_Calibration_Finished && Pull_Calibration_Finished)
        {
            Booster->Set_Booster_Control_Type(Booster_Control_Type_NORMAL);
        }
    }
    break;

    default:
    {
        Set_Status(0);
    }
    break;
    }
}

void Class_FSM_Shooting::Shooting_TIM_Status_PeriodElapsedCallback()
{
    Status[Now_Status_Serial].Time++;

    if (Booster->Get_Booster_Control_Type() != Booster_Control_Type_NORMAL)
    {
        shooting_cycle_active = false;
        Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_fire_angle);
        if (Now_Status_Serial != Shooting_Control_Type_IDLE)
        {
            Set_Status(Shooting_Control_Type_IDLE);
        }
        Shooting_Control_Type = static_cast<Enum_Shooting_Control_Type>(Now_Status_Serial);
        return;
    }

    switch (Now_Status_Serial)
    {
    case (Shooting_Control_Type_IDLE):
    {
        Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_fire_angle);
        Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Pull.Set_Target_Radian(pull_hold_after_calib_pos);
        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_L.Set_Target_Radian(1.0f - kPushBackoffRatio);
        Booster->Motor_Push_R.Set_Target_Radian(1.0f - kPushBackoffRatio);

        if (Status[Now_Status_Serial].Time == 1)
        {
            prep_task_b_done = false;
            prep_task_c_done = false;
            push_top_reached = false;
            down_lock_stage = 0;
            down_lock_close_start_time = 0;
        }

        if (!shooting_cycle_active && (shoot_cmd_token > shoot_cmd_token_consumed))
        {
            shoot_cmd_token_consumed = shoot_cmd_token;
            shooting_cycle_active = true;
            Set_Status(Shooting_Control_Type_DOWN_LOCK);
        }
    }
    break;

    case (Shooting_Control_Type_DOWN_LOCK):
    {
        if (Status[Now_Status_Serial].Time == 1)
        {
            (void)Consume_PE7_Press_Event();
            Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_fire_angle);
            down_lock_stage = 0;
            down_lock_close_start_time = 0;
        }

        Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Pull.Set_Target_Radian(pull_hold_after_calib_pos);
        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);

        if (down_lock_stage == 0)
        {
            Booster->Motor_Push_L.Set_Target_Radian(-kPushDownLimitOvershoot);
            Booster->Motor_Push_R.Set_Target_Radian(-kPushDownLimitOvershoot);

            if (PE7_GPIO == 1 && Consume_PE7_Press_Event())
            {
                float angle_l = Booster->Motor_Push_L.Get_Now_Angle();
                float angle_r = Booster->Motor_Push_R.Get_Now_Angle();
                float dl = fabs(angle_l - Booster->FSM_Push_Calibration.Angle_Backward_L);
                float dr = fabs(angle_r - Booster->FSM_Push_Calibration.Angle_Backward_R);
                debug_push_refresh_delta_backward = (dl > dr) ? dl : dr;
                Booster->FSM_Push_Calibration.Angle_Backward_L = angle_l;
                Booster->FSM_Push_Calibration.Angle_Backward_R = angle_r;

                Booster->Motor_Push_L.Set_Target_Radian(0.0f);
                Booster->Motor_Push_R.Set_Target_Radian(0.0f);
                Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_reset_angle);
                down_lock_close_start_time = static_cast<uint16_t>(Status[Now_Status_Serial].Time);
                down_lock_stage = 1;
            }
            else if (Status[Now_Status_Serial].Time > kDownLockTimeoutMs)
            {
                Booster->Motor_Push_L.Set_Target_Radian(0.0f);
                Booster->Motor_Push_R.Set_Target_Radian(0.0f);
                Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_reset_angle);
                down_lock_close_start_time = static_cast<uint16_t>(Status[Now_Status_Serial].Time);
                down_lock_stage = 1;
            }
        }
        else
        {
            Booster->Motor_Push_L.Set_Target_Radian(0.0f);
            Booster->Motor_Push_R.Set_Target_Radian(0.0f);
            Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_reset_angle);

            if ((Status[Now_Status_Serial].Time - down_lock_close_start_time) > kDownLockServoCloseDelayMs)
            {
                Set_Status(Shooting_Control_Type_PREP_FIRE);
            }
        }
    }
    break;

    case (Shooting_Control_Type_PREP_FIRE):
    {
        Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_reset_angle);

        if (Status[Now_Status_Serial].Time == 1)
        {
            (void)Consume_PA9_Press_Event();
            prep_task_b_done = false;
            prep_task_c_done = false;
            push_top_reached = false;
        }

        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        if (!push_top_reached)
        {
            Booster->Motor_Push_L.Set_Target_Radian(1.0f + kPushUpLimitOvershoot);
            Booster->Motor_Push_R.Set_Target_Radian(1.0f + kPushUpLimitOvershoot);

            if (PA9_GPIO == 1 && Consume_PA9_Press_Event())//这里的判据需要严格
            {
                float angle_l = Booster->Motor_Push_L.Get_Now_Angle();
                float angle_r = Booster->Motor_Push_R.Get_Now_Angle();
                float dl = fabs(angle_l - Booster->FSM_Push_Calibration.Angle_Forward_L);
                float dr = fabs(angle_r - Booster->FSM_Push_Calibration.Angle_Forward_R);
                debug_push_refresh_delta_forward = (dl > dr) ? dl : dr;
                Booster->FSM_Push_Calibration.Angle_Forward_L = angle_l;
                Booster->FSM_Push_Calibration.Angle_Forward_R = angle_r;

                push_top_reached = true;
            }
        }
        else if (!prep_task_b_done)
        {
            Booster->Motor_Push_L.Set_Target_Radian(1.0f - kPushBackoffRatio);
            Booster->Motor_Push_R.Set_Target_Radian(1.0f - kPushBackoffRatio);

            if (fabs(Booster->Get_Now_position_push() - (1.0f - kPushBackoffRatio)) < kPullReadyTolerance)
            {
                prep_task_b_done = true;
            }
        }
        else
        {
            Booster->Motor_Push_L.Set_Target_Radian(1.0f - kPushBackoffRatio);
            Booster->Motor_Push_R.Set_Target_Radian(1.0f - kPushBackoffRatio);
        }

        Booster->Set_Pull_Stroke_Ratio(kPullPrepTarget);
        Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Pull.Set_Target_Radian(Booster->Get_Target_Pull_Stroke_Ratio());

        if (fabs(Booster->Motor_Pull.Get_Now_Radian() - Booster->Get_Target_Pull_Stroke_Ratio()) < kPullReadyTolerance)
        {
            prep_task_c_done = true;
        }
        // 超时保护：超过超时时间未到位则强制放行
        if (Status[Now_Status_Serial].Time > kPrepTimeoutMs)
        {
            prep_task_b_done = true;
            prep_task_c_done = true;
        }

        if (prep_task_b_done && prep_task_c_done)
        {
            Set_Status(Shooting_Control_Type_READY);
        }
    }
    break;

    case (Shooting_Control_Type_READY):
    {
        Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_reset_angle);
        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_L.Set_Target_Radian(1.0f - kPushBackoffRatio);
        Booster->Motor_Push_R.Set_Target_Radian(1.0f - kPushBackoffRatio);
        Set_Status(Shooting_Control_Type_FIRE);
    }
    break;

    case (Shooting_Control_Type_FIRE):
    {
        if (Status[Now_Status_Serial].Time == 1)
        {
            Booster->Servo_Trigger.Set_Target_Angle(Booster->tirrger_fire_angle);
        }

        Booster->Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
        Booster->Motor_Push_L.Set_Target_Radian(1.0f - kPushBackoffRatio);
        Booster->Motor_Push_R.Set_Target_Radian(1.0f - kPushBackoffRatio);

        if (Status[Now_Status_Serial].Time > kFireHoldMs)
        {
            dart_fired_count += 1;
            shooting_cycle_active = false;
            Referee_Allow_Shoot = false;
            Set_Status(Shooting_Control_Type_IDLE);
        }
    }
    break;

    default:
    {
        Set_Status(Shooting_Control_Type_IDLE);
    }
    break;
    }

    Shooting_Control_Type = static_cast<Enum_Shooting_Control_Type>(Now_Status_Serial);
}

float Motor_L_test_P = 270.0f;
float Motor_L_test_I = 25.0f;
float Motor_R_test_P = 320.0f;
float Motor_R_test_I = 28.0f;

float Motor_Push_Angle_P_test = 4000.0f;
float Motor_Push_Angle_I_test = 0.0f;

float Motor_Pull_Omega_test_P = 900.0f;
float Motor_Pull_Omega_test_I = 145.0f;
float Motor_Pull_Angle_P_test = 1200.0f;
float Motor_Pull_Angle_I_test = 0.0f;

void Class_Booster::Init()
{
    FSM_Shooting.Booster = this;
    FSM_Shooting.Init(6, 0);//状态机上限是10

    FSM_Push_Calibration.Booster = this;
    FSM_Push_Calibration.Init(6, 0);

    FSM_Pull_Calibration.Booster = this;
    FSM_Pull_Calibration.Init(6, 0);

    Servo_Trigger.Init(&htim2, TIM_CHANNEL_1, 270);
    Servo_Trigger.Set_Target_Angle(tirrger_fire_angle);

    Motor_Pull.PID_Angle.Init(Motor_Pull_Angle_P_test, Motor_Pull_Angle_I_test, 0.0f, 0.0f, 5.0f * PI, 130.0f * PI);
    Motor_Pull.PID_Omega.Init(Motor_Pull_Omega_test_P, Motor_Pull_Omega_test_I, 0.0f, 0.0f, 2000, Motor_Pull.Get_Output_Max());
    Motor_Pull.Init(&hfdcan1, DJI_Motor_ID_0x201, DJI_Motor_Control_Method_OMEGA);

    Motor_Push_L.PID_Angle.Init(Motor_Push_Angle_P_test, Motor_Push_Angle_I_test, 0.0f, 0.0f, 5.0f * PI, 150.0f * PI);
    Motor_Push_L.PID_Omega.Init(Motor_L_test_P, Motor_L_test_I, 0.0f, 0.0f, Motor_Push_L.Get_Output_Max() * 0.5f, Motor_Push_L.Get_Output_Max());
    Motor_Push_L.Init(&hfdcan1, DJI_Motor_ID_0x202, DJI_Motor_Control_Method_OMEGA, 1.0f);

    Motor_Push_R.PID_Angle.Init(Motor_Push_Angle_P_test, Motor_Push_Angle_I_test, 0.0f, 0.0f, 5.0f * PI, 150.0f * PI);
    Motor_Push_R.PID_Omega.Init(Motor_R_test_P, Motor_R_test_I, 0.0f, 0.0f, Motor_Push_R.Get_Output_Max() * 0.5f, Motor_Push_R.Get_Output_Max());
    Motor_Push_R.Init(&hfdcan1, DJI_Motor_ID_0x203, DJI_Motor_Control_Method_OMEGA, 1.0f);
}

//按钮冷却保护
int button_cooldown_counter = 2000;

float test_L = 0.0f;
float test_R = 0.0f;

/**
 * @brief 输出到电机
 *
 */
void Class_Booster::Output()
{
    // //按钮PE7 侧边红色开关
    // static int last_dart_fired_count = 0;

    // if (dart_fired_count != last_dart_fired_count)
    // {
    //     last_dart_fired_count = dart_fired_count;
    //     button_cooldown_counter = 0;
    // }
    // else if (button_cooldown_counter < 2000)
    // {
    //     button_cooldown_counter++;
    // }

    // if (PE7_GPIO == 0 && button_cooldown_counter >= 2000)
    // {
    //     Referee_Allow_Shoot = true;
    // }

    /*-----------------------------------------------------------------------------*/
     // 设置电机控制模式（调试用）
    // Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
    // Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
    // Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_ANGLE);
   
    // Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
    // Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
    // Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);

    //角度环调参
    // Motor_Pull.PID_Angle.Set_K_P(Motor_Pull_Angle_P_test);
    // Motor_Pull.PID_Angle.Set_K_I(Motor_Pull_Angle_I_test);
    // Motor_Push_L.PID_Angle.Set_K_P(Motor_Push_Angle_P_test);
    // Motor_Push_R.PID_Angle.Set_K_P(Motor_Push_Angle_P_test);
    // Motor_Push_L.PID_Angle.Set_K_I(Motor_Push_Angle_I_test);
    // Motor_Push_L.PID_Angle.Set_K_I(Motor_Push_Angle_I_test);

    // //角度环测试
    // Motor_Pull.Set_Target_Radian(Target_test_b_pull);
    // Motor_Push_L.Set_Target_Radian(target_position);    
    // Motor_Push_R.Set_Target_Radian(target_position);

    

    // Motor_Push_L.Set_Target_Radian(target_position_L);
    // Motor_Push_R.Set_Target_Radian(target_position_R);
    // Motor_Reload_Linear.Set_Target_Radian(target_position_b);
    // Motor_Reload_Angle.Set_Target_Angle(test_angle_reload_multi_turn);

    // //速度环调参
    // Motor_Pull.PID_Omega.Set_K_P(Motor_Pull_Omega_test_P);
    // Motor_Pull.PID_Omega.Set_K_I(Motor_Pull_Omega_test_I);
    // Motor_Push_L.PID_Omega.Set_K_P(Motor_L_test_P);
    // Motor_Push_R.PID_Omega.Set_K_P(Motor_R_test_P);
    // Motor_Push_L.PID_Omega.Set_K_I(Motor_L_test_I);
    // Motor_Push_R.PID_Omega.Set_K_I(Motor_R_test_I);

    // //速度环测试
    // Motor_Pull.Set_Target_Omega_Radian(test_b);
    // Motor_Pull.Set_Transform_Angle(Motor_Pull.Get_Now_Radian());
    // Motor_Push_L.Set_Target_Omega_Radian(test_L);
    // Motor_Push_L.Set_Transform_Angle(Motor_Push_L.Get_Now_Radian());
    // Motor_Push_R.Set_Target_Omega_Radian(test_R);
    // Motor_Push_R.Set_Transform_Angle(Motor_Push_R.Get_Now_Radian());
    // Motor_Reload_Linear.Set_Target_Omega_Radian(test_b);
    // Motor_Reload_Linear.Set_Transform_Angle(Motor_Reload_Linear.Get_Now_Radian());
    // Motor_Reload_Linear.Set_Target_Omega_Radian(test_b);
    // Motor_Reload_Angle.Set_Transform_Angle(Motor_Reload_Angle.Get_Now_Angle());
    // Motor_Reload_Angle.Set_Target_Omega_Radian(test_b);

}

void Class_Booster::TIM_Calculate_PeriodElapsedCallback()
{
    // PB3_GPIO = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET ? 1 : 0;
    // PD7_GPIO = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_7) == GPIO_PIN_SET ? 1 : 0;
    // PA5_GPIO = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET ? 1 : 0;//pull电机上侧微动开关

    //新镖架
    PA9_GPIO = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_9) == GPIO_PIN_SET ? 1 : 0;
    PE7_GPIO = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_7) == GPIO_PIN_SET ? 1 : 0;
    PE2_GPIO = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_2) == GPIO_PIN_SET ? 1 : 0;//pull电机上限检测开关

    // //按钮PE7
    // PE7_GPIO = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_7) == GPIO_PIN_SET ? 1 : 0;


    Update_Referee_Allow_Edge();

    if (enable_booster_flag == 1)
    {
        FSM_Push_Calibration.Push_Calibration_TIM_Status_PeriodElapsedCallback();
        FSM_Pull_Calibration.Pull_Calibration_TIM_Status_PeriodElapsedCallback();
        FSM_Shooting.Shooting_TIM_Status_PeriodElapsedCallback();
    }
    else
    {
        // disable 或 Referee_Allow_Shoot 超限时：Push/Pull 停机，6020 角度电机锁定在安全角
        shooting_cycle_active = false;
        Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_TORQUE);
        Motor_Push_L.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_TORQUE);
        Motor_Push_R.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_TORQUE);

        Motor_Pull.Set_Target_Torque(0.0f);
        Motor_Push_L.Set_Target_Torque(0.0f);
        Motor_Push_R.Set_Target_Torque(0.0f);
        Servo_Trigger.Set_Target_Angle(tirrger_fire_angle);
    }

    // Output();

    // // PID输出
    Motor_Pull.TIM_PID_PeriodElapsedCallback();
    Motor_Push_L.TIM_PID_PeriodElapsedCallback();
    Motor_Push_R.TIM_PID_PeriodElapsedCallback();
    // Output();
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
