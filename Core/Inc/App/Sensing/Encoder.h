#ifndef APP_SENSING_ENCODER_H
#define APP_SENSING_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

/**
  * @brief  TIM3のエンコーダモードを開始する
  */
void Encoder_Init(void);

/**
  * @brief  TIM3の生カウンタを読み、累積カウントを更新する。
  *         オーバーフロー/アンダーフローを跨いでも正しく積算できるよう、
  *         mainループから毎回(高頻度で)呼ぶこと。
  */
void Encoder_Update(void);

/**
  * @brief  起動してからの累積カウントを返す(符号付き、TIM3のオーバーフロー/
  *         アンダーフローをまたいでも連続した値になる)
  */
int32_t Encoder_GetTotalCount(void);

/**
  * @brief  直近の方向を返す
  * @retval true: 正転(カウントアップ), false: 逆転(カウントダウン)
  */
bool Encoder_IsCountingUp(void);

/**
  * @brief  直近の速度[エンコーダカウント/秒](符号付き)を返す。
  *         Encoder_Update()内部で一定間隔(ENCODER_SPEED_CALC_INTERVAL_MS)ごとに
  *         再計算されるので、この間隔より速く変化を追うことはできない。
  */
int32_t Encoder_GetSpeedCps(void);

#endif /* APP_SENSING_ENCODER_H */
