#ifndef APP_INDICATOR_GEARPULSE_H
#define APP_INDICATOR_GEARPULSE_H

#include <stdbool.h>
#include <stdint.h>

/**
  * @brief  現在のエンコーダ位置を歯車の0°とし、PB0(GEAR_PULSE)をLOWにする。
  *         Encoder_Init()の後、モータを動かし始める前に呼ぶこと。
  */
void GearPulse_Init(void);

/**
  * @brief  歯車(モータ8回転で1回転)の角度に応じてPB0を更新する。
  *         正転で1回転(360°)を越えた瞬間にHIGH、半回転(180°)を越えた瞬間にLOWにする。
  *         mainループから毎回(高頻度で)呼ぶこと。
  */
void GearPulse_Update(void);

/**
  * @brief  診断用: 歯車の角度[0.1°](0〜3599)を返す
  */
uint32_t GearPulse_GetAngleX10(void);

/**
  * @brief  診断用: 起動してから歯車が回った回数(符号付き、正転で増える)を返す
  */
int32_t GearPulse_GetRevolutions(void);

#endif /* APP_INDICATOR_GEARPULSE_H */
