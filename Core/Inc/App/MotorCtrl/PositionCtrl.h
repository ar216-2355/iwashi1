#ifndef APP_MOTORCTRL_POSITIONCTRL_H
#define APP_MOTORCTRL_POSITIONCTRL_H

#include <stdbool.h>
#include <stdint.h>

/*
 * BLDC(A2212)の位置制御。BldcMotorのトルク制御(BldcMotor_StartTorqueControl)の上で動く。
 *
 * 角度はエンコーダ軸の角度[0.1°](エンコーダはモータの1/2の速度で回る)。
 * エンコーダ1回転 = 400カウント なので 1カウント = 0.9°(モータ軸では1.8°)。
 * 0°はアライメント完了位置(Start()から約1.6秒後のロータ位置)。
 *
 * 目標へは台形速度プロファイル(最高速度・加速度を制限)で動かし、その軌道に
 * PID(位置P + 速度D + 積分I)でトルク(Duty)指令を出す(1ms周期)。
 */

/**
  * @brief  位置制御を開始する(アライメントに約1.6秒。その間は軸に触らないこと)。目標は0°。
  *         トルク制御のアライメントが既に終わっていれば(BldcMotor_IsTorqueReady())、
  *         アライメントはせずに今の位置から制御を始める(0°の基準もそのまま)
  */
void PositionCtrl_Start(void);

/**
  * @brief  位置制御をやめる。モータ(トルク制御)は止めずにそのまま残す(他の制御に引き継ぐ用)
  */
void PositionCtrl_Release(void);

/**
  * @brief  モータを停止する(全相Hi-Z)
  */
void PositionCtrl_Stop(void);

/**
  * @brief  mainループでBldcMotor_Update()の直前に毎回呼ぶ。
  *         保護でモータが止まった場合は自動では再開しない
  */
void PositionCtrl_Update(void);

/** @brief  位置制御中(アライメント中を含む)ならtrue */
bool PositionCtrl_IsActive(void);

/** @brief  アライメントが終わり、目標に追従している状態ならtrue */
bool PositionCtrl_IsReady(void);

/**
  * @brief  ティーチング&プレイバックを始める(Start()の後に呼ぶ)。
  *         力を抜いて待ち、手で回した動き(最大8秒、1秒止めると終わり)を記録して、
  *         記録の始めの位置に戻ってから同じ動きを3回再生する。その後また手で回されるのを待つ。
  *         黄LED: 消灯=待機、点灯=記録中、点滅=再生中。SetTargetX10()を呼ぶとやめる
  */
void PositionCtrl_StartTeach(void);

/**
  * @brief  仮想フライホイールにする(Start()の後に呼ぶ)。手で回すと重いはずみ車のような手応えで、
  *         離すと惰性で回り続け、約20秒かけて止まる。つかめば止められる。黄LED: 回転中に点灯。
  *         重さ・減衰はg_fly_j / g_fly_b(SWDで変更可)。SetTargetX10()を呼ぶとやめる
  */
void PositionCtrl_StartFlywheel(void);

/** @brief  目標角度[0.1°、エンコーダ軸]を設定する(ティーチング中ならやめて位置制御に戻る) */
void PositionCtrl_SetTargetX10(int32_t deg_x10);
int32_t PositionCtrl_GetTargetX10(void);

/** @brief  現在角度[0.1°、エンコーダ軸] */
int32_t PositionCtrl_GetPositionX10(void);

/** @brief  main.cの位置制御デモ(自動で目標を切り替える)を動かすか。UARTのPOSコマンドでfalseになる */
extern bool g_pos_demo_enabled;

/** @brief  軌道が目標に着き、誤差が許容内に収まっていればtrue */
bool PositionCtrl_IsSettled(void);

#endif /* APP_MOTORCTRL_POSITIONCTRL_H */
