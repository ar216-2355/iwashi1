#ifndef APP_MOTORCTRL_HAPTICKNOB_H
#define APP_MOTORCTRL_HAPTICKNOB_H

#include <stdbool.h>
#include <stdint.h>

/*
 * BLDC(A2212)の軸をつまみとして手で回し、位置に応じたトルクを返すハプティックノブ。
 * BldcMotorのトルク制御(BldcMotor_StartTorqueControl)の上で動く。
 *
 * 位置はアライメント完了位置を0とするエンコーダカウント(モータ軸1回転=200カウント、1カウント=1.8°)。
 * トルクの単位はDuty(BLDC_DUTY_MAX=1000が100%)。12V・巻線抵抗約0.2Ω(2相直列)なら
 * 停止時に Duty 10(1%) ≒ 0.6A ≒ 約6mNm(A2212 1000KV: Kt≒9.5mNm/A)。
 *
 * モード:
 *   FREE   : トルクなし(全相Hi-Zで空転)。位置だけ読む
 *   DETENT : 1回転あたりdetents個のクリック(カチカチ感)。無限回転
 *   LIMIT  : DETENTに加え、0〜(range-1)番目のクリックの外側に壁(端ストップ)を作る
 *   SPRING : 0の位置に戻ろうとするバネ
 */
typedef enum
{
  HAPTIC_MODE_FREE = 0,
  HAPTIC_MODE_DETENT,
  HAPTIC_MODE_LIMIT,
  HAPTIC_MODE_SPRING,
  HAPTIC_MODE_COUNT
} HapticMode_t;

#define HAPTIC_DETENTS_MIN   2u
#define HAPTIC_DETENTS_MAX   40u   /* 1クリック5カウント(9°)未満ではエンコーダの分解能が足りない */
#define HAPTIC_STRENGTH_MAX  100u  /* Duty 10%(停止時 約6A。電流上限でさらに絞られる) */
#define HAPTIC_RANGE_MIN     2u
#define HAPTIC_RANGE_MAX     200u

/**
  * @brief  トルク制御を開始する(アライメントに約1.4秒。その間はつまみに触らないこと)
  */
void HapticKnob_Start(void);

/**
  * @brief  モータを停止する(全相Hi-Z)
  */
void HapticKnob_Stop(void);

/**
  * @brief  位置からトルクを計算してBldcMotorに指令する。mainループでBldcMotor_Update()の
  *         直前に毎回呼ぶこと。保護でモータが止まった場合は自動では再開しない。
  */
void HapticKnob_Update(void);

/** @brief  ハプティックノブとしてトルク制御中(アライメント中を含む)ならtrue */
bool HapticKnob_IsActive(void);

void HapticKnob_SetMode(HapticMode_t mode);
HapticMode_t HapticKnob_GetMode(void);
const char *HapticKnob_GetModeName(HapticMode_t mode);

/** @brief  1回転あたりのクリック数(HAPTIC_DETENTS_MIN〜MAX)。範囲外ならfalse */
bool HapticKnob_SetDetents(uint32_t detents);
uint32_t HapticKnob_GetDetents(void);

/** @brief  クリック/バネの強さ[Duty](0〜HAPTIC_STRENGTH_MAX)。範囲外ならfalse */
bool HapticKnob_SetStrength(uint32_t strength);
uint32_t HapticKnob_GetStrength(void);

/** @brief  LIMITモードのクリック位置の数(HAPTIC_RANGE_MIN〜MAX)。範囲外ならfalse */
bool HapticKnob_SetRange(uint32_t range);
uint32_t HapticKnob_GetRange(void);

/** @brief  現在位置[カウント](トルク制御に入る前は0) */
int32_t HapticKnob_GetPosition(void);

/** @brief  最寄りのクリック番号(LIMITモードでは0〜range-1にクランプ) */
int32_t HapticKnob_GetDetentIndex(void);

/** @brief  診断用: 直近のトルク指令[0.1Duty] */
int32_t HapticKnob_GetTorqueX10(void);

#endif /* APP_MOTORCTRL_HAPTICKNOB_H */
