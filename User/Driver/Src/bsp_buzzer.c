#include "bsp_buzzer.h"
#include "tim.h"
#include "iwdg.h"

/* TIM12 计数频率：240MHz / (PSC=239 + 1) = 1MHz (1us/tick) */
#define BUZZER_TIM_CLK_HZ       (1000000U)
#define BUZZER_MAX_DUTY_PERCENT (50U)
#define BUZZER_STARTUP_DUTY     (50U)
#define BUZZER_IWDG_FEED_STEP   (50U)
#define BUZZER_NOTE_GAP_MS      (15U)
#define BUZZER_TEMPO_SCALE      (1.0f / 1.8f) /* 速度缩放系数：1.8 倍速（1.0f 为原速 80 BPM） */

/* B♭ 调高音区频率 (Hz)，适配 MLT-5020 贴片无源蜂鸣器（谐振频率约 4kHz） */
#define NOTE_REST   (0U)
#define NOTE_BB5    (932U)   /* 1' */
#define NOTE_C6     (1047U)  /* 2' */
#define NOTE_D6     (1175U)  /* 3' */
#define NOTE_F6     (1397U)  /* 5' */
#define NOTE_G6     (1568U)  /* 6' */
#define NOTE_A6     (1760U)  /* 7' */
#define NOTE_BB6    (1865U)
#define NOTE_C7     (2093U)
#define NOTE_D7     (2349U)

/* 《See You Again》主旋律开机音乐乐谱（原曲 B♭ 调，80 BPM，共 57 个条目） */
static const Buzzer_Note_t startup_music[] = {
    { NOTE_BB5,  375U, BUZZER_NOTE_GAP_MS },  /* It's */
    { NOTE_D6,   375U, BUZZER_NOTE_GAP_MS },  /* been */
    { NOTE_F6,   375U, BUZZER_NOTE_GAP_MS },  /* a */
    { NOTE_G6,  1125U, BUZZER_NOTE_GAP_MS },  /* long */
    { NOTE_F6,  1500U, BUZZER_NOTE_GAP_MS },  /* day */
    { NOTE_REST, 188U, 0U },                  /* (休止) */
    { NOTE_BB5,  188U, BUZZER_NOTE_GAP_MS },  /* with- */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* -out */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* you */
    { NOTE_BB5,  375U, BUZZER_NOTE_GAP_MS },  /* my */
    { NOTE_D6,  1500U, BUZZER_NOTE_GAP_MS },  /* friend. */
    { NOTE_D6,   188U, BUZZER_NOTE_GAP_MS },  /* And */
    { NOTE_F6,   188U, BUZZER_NOTE_GAP_MS },  /* I'll */
    { NOTE_G6,   375U, BUZZER_NOTE_GAP_MS },  /* tell */
    { NOTE_A6,   375U, BUZZER_NOTE_GAP_MS },  /* you */
    { NOTE_G6,   375U, BUZZER_NOTE_GAP_MS },  /* all */
    { NOTE_F6,   375U, BUZZER_NOTE_GAP_MS },  /* a- */
    { NOTE_D6,   375U, BUZZER_NOTE_GAP_MS },  /* -bout */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* it */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* when */
    { NOTE_BB5,  375U, BUZZER_NOTE_GAP_MS },  /* I */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* see */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* you */
    { NOTE_D6,   375U, BUZZER_NOTE_GAP_MS },  /* a- */
    { NOTE_BB5, 1125U, BUZZER_NOTE_GAP_MS },  /* -gain. */
    { NOTE_REST, 188U, 0U },                  /* (休止) */
    { NOTE_BB5,  188U, BUZZER_NOTE_GAP_MS },  /* We've */
    { NOTE_D6,   188U, BUZZER_NOTE_GAP_MS },  /* come */
    { NOTE_F6,   188U, BUZZER_NOTE_GAP_MS },  /* a */
    { NOTE_G6,  1125U, BUZZER_NOTE_GAP_MS },  /* long */
    { NOTE_F6,  1500U, BUZZER_NOTE_GAP_MS },  /* way */
    { NOTE_REST, 188U, 0U },                  /* (休止) */
    { NOTE_BB5,  188U, BUZZER_NOTE_GAP_MS },  /* from */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* where */
    { NOTE_C6,   375U, BUZZER_NOTE_GAP_MS },  /* we */
    { NOTE_BB5,  375U, BUZZER_NOTE_GAP_MS },  /* be- */
    { NOTE_D6,  1500U, BUZZER_NOTE_GAP_MS },  /* -gan */
    { NOTE_D6,   188U, BUZZER_NOTE_GAP_MS },  /* And */
    { NOTE_F6,   188U, BUZZER_NOTE_GAP_MS },  /* I'll */
    { NOTE_G6,   375U, BUZZER_NOTE_GAP_MS },  /* tell */
    { NOTE_BB6,  375U, BUZZER_NOTE_GAP_MS },  /* you */
    { NOTE_C7,   375U, BUZZER_NOTE_GAP_MS },  /* all */
    { NOTE_D7,   375U, BUZZER_NOTE_GAP_MS },  /* a- */
    { NOTE_C7,   375U, BUZZER_NOTE_GAP_MS },  /* -bout */
    { NOTE_BB6,  375U, BUZZER_NOTE_GAP_MS },  /* it */
    { NOTE_G6,   375U, BUZZER_NOTE_GAP_MS },  /* when */
    { NOTE_BB6,  375U, BUZZER_NOTE_GAP_MS },  /* I */
    { NOTE_C7,   375U, BUZZER_NOTE_GAP_MS },  /* see */
    { NOTE_C7,   375U, BUZZER_NOTE_GAP_MS },  /* you */
    { NOTE_BB6,  375U, BUZZER_NOTE_GAP_MS },  /* a- */
    { NOTE_BB6, 1125U, BUZZER_NOTE_GAP_MS },  /* -gain. */
    { NOTE_G6,   375U, BUZZER_NOTE_GAP_MS },  /* When */
    { NOTE_BB6,  375U, BUZZER_NOTE_GAP_MS },  /* I */
    { NOTE_C7,   375U, BUZZER_NOTE_GAP_MS },  /* see */
    { NOTE_C7,   375U, BUZZER_NOTE_GAP_MS },  /* you */
    { NOTE_BB6,  375U, BUZZER_NOTE_GAP_MS },  /* a- */
    { NOTE_BB6, 1125U, BUZZER_NOTE_GAP_MS },  /* -gain. */
};

/**
 * @brief 带独立看门狗喂狗的阻塞延时
 * @note  IWDG1 当前配置超时间隔约 250ms，分段 50ms 喂狗避免播歌期间复位
 */
static void Buzzer_DelayMs(uint32_t ms)
{
    while (ms > 0U)
    {
        uint32_t step = (ms > BUZZER_IWDG_FEED_STEP) ? BUZZER_IWDG_FEED_STEP : ms;
        HAL_Delay(step);
        HAL_IWDG_Refresh(&hiwdg1);
        ms -= step;
    }
}

void Buzzer_Init(void)
{
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
    Buzzer_Off();
}

void Buzzer_Off(void)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
}

void Buzzer_SetFreq(uint16_t freq_hz, uint8_t duty_percent)
{
    if (freq_hz == 0U || duty_percent == 0U)
    {
        Buzzer_Off();
        return;
    }

    if (duty_percent > BUZZER_MAX_DUTY_PERCENT)
    {
        duty_percent = BUZZER_MAX_DUTY_PERCENT;
    }

    uint32_t arr = (BUZZER_TIM_CLK_HZ / (uint32_t)freq_hz);
    if (arr > 0U)
    {
        arr -= 1U;
    }
    if (arr > 0xFFFFU)
    {
        arr = 0xFFFFU;
    }

    uint32_t ccr = ((arr + 1U) * (uint32_t)duty_percent) / 100U;

    /* 防止新 ARR 小于当前 CNT 导致一次异常长周期 */
    if (__HAL_TIM_GET_COUNTER(&htim12) > arr)
    {
        __HAL_TIM_SET_COUNTER(&htim12, 0U);
    }

    __HAL_TIM_SET_AUTORELOAD(&htim12, arr);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, ccr);
}

void Buzzer_PlayStartupMusic(void)
{
    const uint32_t note_count = sizeof(startup_music) / sizeof(startup_music[0]);

    for (uint32_t i = 0U; i < note_count; i++)
    {
        const Buzzer_Note_t *note = &startup_music[i];
        uint32_t total_ms = (uint32_t)((float)note->duration_ms * BUZZER_TEMPO_SCALE);

        if (note->freq_hz == NOTE_REST)
        {
            Buzzer_Off();
            Buzzer_DelayMs(total_ms);
        }
        else
        {
            uint32_t gap_ms = (total_ms > 20U) ? note->gap_ms : 0U;
            uint32_t play_ms = total_ms - gap_ms;

            Buzzer_SetFreq(note->freq_hz, BUZZER_STARTUP_DUTY);
            Buzzer_DelayMs(play_ms);

            if (gap_ms > 0U)
            {
                Buzzer_Off();
                Buzzer_DelayMs(gap_ms);
            }
        }
    }

    /* 播放完毕强制静音，防止持续导通导致线圈发热 */
    Buzzer_Off();
}
