#ifndef APP_INDICATOR_BUZZER_H
#define APP_INDICATOR_BUZZER_H

#include <stdint.h>

/**
  * @brief  TIM8のPWM出力を開始する(初期状態は無音)
  */
void Buzzer_Init(void);

/**
  * @brief  指定周波数で鳴らし続ける
  * @param  freq_hz 周波数[Hz]。0を指定すると停止(無音)。
  */
void Buzzer_SetTone(uint32_t freq_hz);

/**
  * @brief  指定周波数で指定時間だけ鳴らす(非ブロッキング)
  * @param  freq_hz     周波数[Hz]
  * @param  duration_ms 鳴動時間[ms]
  */
void Buzzer_Beep(uint32_t freq_hz, uint32_t duration_ms);

/**
  * @brief  Buzzer_Beep()の時間管理を行う。mainループから毎回呼ぶこと。
  */
void Buzzer_Update(void);

#endif /* APP_INDICATOR_BUZZER_H */
