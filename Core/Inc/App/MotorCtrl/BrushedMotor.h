#ifndef APP_MOTORCTRL_BRUSHEDMOTOR_H
#define APP_MOTORCTRL_BRUSHEDMOTOR_H

#include <stdint.h>

/* モータの+端子=A相(INHA/INLA)、-端子=B相(INHB/INLB)、C相は未使用 */
#define BRUSHED_DUTY_MAX 1000 /* SetDutyの最大値(千分率) */

typedef enum
{
  BRUSHED_MODE_DUTY = 0, /* BrushedMotor_SetDuty()による直接指定 */
  BRUSHED_MODE_TORQUE,   /* BrushedMotor_SetTorque()による電流フィードバック制御 */
  BRUSHED_MODE_SPEED,    /* BrushedMotor_SetSpeed()によるエンコーダフィードバック制御 */
} BrushedMode_t;

/**
  * @brief  TIM1のPWM出力を開始し、DRV8323を有効化する
  */
void BrushedMotor_Init(void);

/**
  * @brief  モータ速度・方向を指定する(Duty直接指定モードに切り替わる)
  * @param  duty -1000〜+1000 (千分率)。符号が回転方向、絶対値がDuty比。0でコースト。
  *         方向が反転する場合は内部で一度両FETをOFFにし、短い猶予を置いてから
  *         新方向のPWMを開始する(同一相のハイサイド/ローサイドが瞬間的に
  *         同時ONになるのを避けるため)。
  */
void BrushedMotor_SetDuty(int16_t duty);

/**
  * @brief  両ローサイドをONにしてモータ端子を短絡する(回生ブレーキ)
  */
void BrushedMotor_Brake(void);

/**
  * @brief  全FETをOFFにする(自由回転)
  */
void BrushedMotor_Coast(void);

/**
  * @brief  目標電流(トルク)を指定し、電流フィードバック制御(トルク制御モード)に
  *         切り替える。符号が回転方向、絶対値が目標電流[mA]。
  *         実際のDuty調整はBrushedMotor_Update()が継続的に行うので、
  *         mainループから毎回呼び続けること。
  *         BrushedMotor_SetDuty()/Brake()/Coast()を呼ぶとこのモードは解除される。
  * @param  target_current_ma 目標電流[mA]
  */
void BrushedMotor_SetTorque(int16_t target_current_ma);

/**
  * @brief  目標速度を指定し、エンコーダフィードバックによる速度制御モードに
  *         切り替える。単位はエンコーダの生カウント/秒(符号付き、回転方向を含む)。
  *         実際のDuty調整はBrushedMotor_Update()が継続的に行うので、
  *         mainループから毎回呼び続けること。
  *         BrushedMotor_SetDuty()/SetTorque()/Brake()/Coast()を呼ぶと
  *         このモードは解除される。
  * @param  target_speed_cps 目標速度[エンコーダカウント/秒]
  */
void BrushedMotor_SetSpeed(int32_t target_speed_cps);

/**
  * @brief  トルク制御/速度制御モード中、センサの最新値を見てDutyを調整する。
  *         Duty直接指定モードのときは何もしない。mainループから毎回呼ぶこと。
  */
void BrushedMotor_Update(void);

/**
  * @brief  診断用: 現在の実効Duty(符号付き、-1000〜+1000)を返す
  */
int16_t BrushedMotor_GetEffectiveDuty(void);

/**
  * @brief  診断用: 速度制御モード中の目標速度[エンコーダカウント/秒]を返す。
  *         速度制御モードでないときの値は不定(直近にSetSpeed()された値が残る)。
  */
int32_t BrushedMotor_GetTargetSpeedCps(void);

/**
  * @brief  診断用: トルク制御モード中の目標電流[mA]を返す。
  *         トルク制御モードでないときの値は不定(直近にSetTorque()された値が残る)。
  */
int16_t BrushedMotor_GetTargetCurrentMa(void);

/**
  * @brief  診断用: 現在の制御モードを返す
  */
BrushedMode_t BrushedMotor_GetMode(void);

#endif /* APP_MOTORCTRL_BRUSHEDMOTOR_H */
