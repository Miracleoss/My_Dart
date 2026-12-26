/**
 * @file crt_booster.cpp
 * @brief Dart booster control.
 */

/* Includes ------------------------------------------------------------------*/

#include "crt_booster.h"
#include <float.h>

/* Private constants ---------------------------------------------------------*/

static constexpr float kPullPrepTarget = 0.1f; //pull电机预备发射位置，单位：行程比（0~1）
static constexpr uint16_t kShootCooldownMs = 300;//发射后冷却时间，单位：ms
static constexpr uint16_t kFireButtonCooldownMs = 2000;//发射按钮冷却时间，单位：ms
static constexpr uint16_t kDownLockServoCloseDelayMs = 400;//下锁舌闭合延时，单位：ms
static constexpr uint16_t kFireHoldMs = 500;//发射后保持时间，单位：ms
static constexpr uint16_t kPrepTimeoutMs = 3000;//预备发射超时，单位：ms
static constexpr uint16_t kDownLockTimeoutMs = 5000;//下锁到位超时，单位：ms
static constexpr float kPushDownLimitOvershoot = 0.035f;//位置环向下目标略超极限的量，单位：行程比
static constexpr float kPushUpLimitOvershoot = 0.050f;//位置环向上目标略超极限的量，单位：行程比
static constexpr float kPushBackoffRatio = 0.02f;//上极限回退比例，单位：行程比（0~1），需按实际机构调
static constexpr float kPullReadyTolerance = 0.005f;//预备发射位置误差容忍度，单位：行程比（0~1）
static constexpr uint32_t kPullFindTopTimeoutMs = 10000;//PULL 校准找上开关超时，单位：ms
static constexpr float kPullMinValidStrokeDeg = 30.0f;//PULL 校准最小有效行程，单位：度（输出轴），按实际总行程调

static constexpr float CalibrationFinishPushPosition = 0.90f;//push电机校准完成后的常驻位置，单位：行程比（0~1）
float pull_hold_after_calib_pos = 0.9f;//pull电机常驻位置0.9

// 锚点刷新偏差记录（度），实测打滑量后据此定钳位阈值
float debug_push_refresh_delta_forward = 0.0f;
float debug_push_refresh_delta_backward = 0.0f;

/* GPIO snapshots ------------------------------------------------------------*/

// 新微动开关：一端接 GPIO，另一端接地；常态上拉为高，按下拉低（低电平有效）
int PB8_GPIO = 0;   // PUSH 轨道上端微动开关
int PB9_GPIO = 0;   // PUSH 轨道下端微动开关
int PC10_GPIO = 0;  // PULL 轨道上端微动开关
int PC11_GPIO = 0;  // PULL 轨道下端微动开关
int PE14_GPIO = 0;  // 发射开关

/* EXTI event latches --------------------------------------------------------*/

static volatile bool pb8_press_event_latched = false;
volatile uint32_t pb8_exti_irq_count = 0;
volatile uint32_t pb8_event_consumed_count = 0;

static volatile bool pb9_press_event_latched = false;
volatile uint32_t pb9_exti_irq_count = 0;
volatile uint32_t pb9_event_consumed_count = 0;

static volatile bool pc10_press_event_latched = false;
volatile uint32_t pc10_exti_irq_count = 0;
volatile uint32_t pc10_event_consumed_count = 0;

static volatile bool pc11_press_event_latched = false;
volatile uint32_t pc11_exti_irq_count = 0;
volatile uint32_t pc11_event_consumed_count = 0;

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

extern "C" void Booster_On_PB8_Exti(void)
{
    pb8_exti_irq_count++;
    pb8_press_event_latched = true;
}

extern "C" void Booster_On_PB9_Exti(void)
{
    pb9_exti_irq_count++;
    pb9_press_event_latched = true;
}

extern "C" void Booster_On_PC10_Exti(void)
{
    pc10_exti_irq_count++;
    pc10_press_event_latched = true;
}

extern "C" void Booster_On_PC11_Exti(void)
{
    pc11_exti_irq_count++;
    pc11_press_event_latched = true;
}

bool Consume_PB8_Press_Event()
{
    __disable_irq();
    bool has_event = pb8_press_event_latched;
    pb8_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pb8_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PB9_Press_Event()
{
    __disable_irq();
    bool has_event = pb9_press_event_latched;
    pb9_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pb9_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PC10_Press_Event()
{
    __disable_irq();
    bool has_event = pc10_press_event_latched;
    pc10_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pc10_event_consumed_count++;
    }
    return has_event;
}

bool Consume_PC11_Press_Event()
{
    __disable_irq();
    bool has_event = pc11_press_event_latched;
    pc11_press_event_latched = false;
    __enable_irq();
    if (has_event)
    {
        pc11_event_consumed_count++;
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
            (void)Consume_PB8_Press_Event();
        }

        if (PB8_GPIO == 1 && Consume_PB8_Press_Event())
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
            (void)Consume_PB9_Press_Event();
        }

        if (PB9_GPIO == 1 && Consume_PB9_Press_Event())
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
            (void)Consume_PB8_Press_Event();
        }

        if (PB8_GPIO == 1 && Consume_PB8_Press_Event())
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

        bool top_found = false;
        if (Status[Now_Status_Serial].Time == 1)
        {
            (void)Consume_PC10_Press_Event(); // 清掉上电/上一轮遗留的陈旧事件
            if (PC10_GPIO == 1)
            {
                // 初始位置已压在开关上，不会再有下降沿，直接把当前位置当作上极限
                Angle_Forward = Booster->Motor_Pull.Get_Now_Angle();
                Angle_Forward_Valid = true;
                top_found = true;
            }
        }

        if (!top_found && PC10_GPIO == 1 && Consume_PC10_Press_Event())
        {
            Angle_Forward = Booster->Motor_Pull.Get_Now_Angle();
            Angle_Forward_Valid = true;
            top_found = true;
        }

        if (top_found)
        {
            Booster->Motor_Pull.Set_Target_Omega_Radian(0.0f);
            Set_Status(1);
        }
        else if (Status[Now_Status_Serial].Time > kPullFindTopTimeoutMs)
        {
            // 超时仍未找到上开关（可能已在开关上方/顶到上限位），反转退出避免堵转
            Angle_Forward_Valid = false;
            Booster->Motor_Pull.Set_Target_Omega_Radian(-speed);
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
        if (Angle_Forward_Valid && (Angle_Forward - Angle_Backward) > kPullMinValidStrokeDeg)
        {
            Pull_Calibration_Finished = true;
            Set_Status(4);
        }
        else
        {
            // 行程异常，判定校准失败重跑：从当前位置重新找上开关
            Pull_Calibration_Finished = false;
            Angle_Forward_Valid = false;
            Booster->Motor_Pull.Set_DJI_Motor_Control_Method(DJI_Motor_Control_Method_OMEGA);
            Booster->Motor_Pull.Set_Target_Omega_Radian(0.0f);
            Set_Status(0);
        }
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

float test_pull_error = 0.0f;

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
            (void)Consume_PB9_Press_Event();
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

            if (PB9_GPIO == 1 && Consume_PB9_Press_Event())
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
            (void)Consume_PB8_Press_Event();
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

            if (PB8_GPIO == 1 && Consume_PB8_Press_Event())//这里的判据需要严格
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
            //测试记录error
            test_pull_error = Booster->Motor_Pull.Get_Now_Radian() - Booster->Get_Target_Pull_Stroke_Ratio();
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

float test_L = 0.0f;
float test_R = 0.0f;

/**
 * @brief 发射开关处理：按下（低电平有效）时，满足安全条件则置位发射请求
 *
 */
void Class_Booster::Update_Fire_Button()
{
    static uint16_t button_cooldown_counter = kFireButtonCooldownMs;
    static int last_dart_fired_count = 0;

    // 每发射一发后重新计时冷却
    if (dart_fired_count != last_dart_fired_count)
    {
        last_dart_fired_count = dart_fired_count;
        button_cooldown_counter = 0;
    }
    else if (button_cooldown_counter < kFireButtonCooldownMs)
    {
        button_cooldown_counter++;
    }

    // 发射保护：使能 + 校准完成 + normal 模式 + 射击空闲 + 非发射中 + 冷却结束
    bool fire_allowed = (enable_booster_flag == 1)
                        && Push_Calibration_Finished
                        && Pull_Calibration_Finished
                        && (Get_Booster_Control_Type() == Booster_Control_Type_NORMAL)
                        && (Get_Shooting_Control_Type() == Shooting_Control_Type_IDLE)
                        && !shooting_cycle_active
                        && (button_cooldown_counter >= kFireButtonCooldownMs);

    if (PE14_GPIO == 1 && fire_allowed)
    {
        Referee_Allow_Shoot = true;
    }
}

/**
 * @brief 输出到电机
 *
 */
void Class_Booster::Output()
{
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
    // Servo_Trigger.Set_Target_Angle(test_servo);

}

void Class_Booster::TIM_Calculate_PeriodElapsedCallback()
{
    PB8_GPIO = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_SET ? 0 : 1;    // PUSH 轨道上端微动开关（低电平有效）
    PB9_GPIO = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_SET ? 0 : 1;    // PUSH 轨道下端微动开关（低电平有效）
    PC10_GPIO = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_10) == GPIO_PIN_SET ? 0 : 1;  // PULL 轨道上端微动开关（低电平有效）
    PC11_GPIO = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11) == GPIO_PIN_SET ? 0 : 1;  // PULL 轨道下端微动开关（低电平有效）
    PE14_GPIO = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14) == GPIO_PIN_SET ? 0 : 1;  // 发射开关（低电平有效）

    Update_Fire_Button();//发射开关处理
    Update_Referee_Allow_Edge();//Referee_Allow_Shoot边沿检测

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

    // PID输出
    Motor_Pull.TIM_PID_PeriodElapsedCallback();
    Motor_Push_L.TIM_PID_PeriodElapsedCallback();
    Motor_Push_R.TIM_PID_PeriodElapsedCallback();
    // Output();
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
