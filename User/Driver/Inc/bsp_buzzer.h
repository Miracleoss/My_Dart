#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 蜂鸣器音符结构体
 */
typedef struct
{
    uint16_t freq_hz;     /* 音符频率 (Hz)，0 表示休止符 */
    uint16_t duration_ms; /* 音符发声持续时间 (ms) */
    uint16_t gap_ms;      /* 音符结束后的静音停顿时间 (ms)，用于区分连音 */
} Buzzer_Note_t;

/**
 * @brief 初始化蜂鸣器 PWM 输出（TIM12_CH2 / PB15）并确保初始静音
 */
void Buzzer_Init(void);

/**
 * @brief 设置蜂鸣器输出频率与占空比
 * @param freq_hz      目标频率 (Hz)，0 表示静音
 * @param duty_percent 占空比 (%)，内部限幅在 0~50，0 表示静音
 */
void Buzzer_SetFreq(uint16_t freq_hz, uint8_t duty_percent);

/**
 * @brief 立即关闭蜂鸣器输出（输出低电平以防线圈发热）
 */
void Buzzer_Off(void);

/**
 * @brief 阻塞式播放开机音乐（《小星星》，C6~C7 高八度）
 * @note  必须在 MX_TIM12_Init() 与 Buzzer_Init() 之后调用；
 *        内部延时使用 HAL_Delay() 并分段刷新 IWDG1 防止开机看门狗复位。
 */
void Buzzer_PlayStartupMusic(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BUZZER_H */
