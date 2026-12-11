#ifndef APP_MOTORCTRL_SERVOPARAMS_H
#define APP_MOTORCTRL_SERVOPARAMS_H

#include <stdbool.h>
#include <stdint.h>
#include "App/Comm/ServoCanProtocol.h"

/*
 * サーボの設定値(番号はServoCanProtocol.hのSCP_P_*)。
 * 起動時にFlash(バンク2の最終ページ)から読み、壊れていれば初期値を使う。
 * 0x00〜0x0Fは起動時の値を使い続ける(書き換えはSAVE→再起動で反映)。
 */

/** @brief  Flashから読む(無効なら初期値)。起動時に1回呼ぶ */
void ServoParams_Load(void);

/** @brief  動作に使う設定値を返す(再起動で反映するものは起動時の値。未定義の番号は0) */
float ServoParams_Get(uint8_t id);

/** @brief  書き込まれている設定値を返す(再起動で反映するものも、書いた値。読み出しの応答用) */
float ServoParams_GetWritten(uint8_t id);

/** @brief  設定値を書く。SCP_RES_OK / BAD_ID / BAD_VALUE */
uint8_t ServoParams_Set(uint8_t id, float value);

/** @brief  番号が定義されていればtrue */
bool ServoParams_IsValid(uint8_t id);

/** @brief  全設定を初期値に戻す(RAM) */
void ServoParams_SetDefaults(void);

/** @brief  全設定をFlashに保存する。SCP_RES_OK / SCP_RES_FLASH */
uint8_t ServoParams_Save(void);

/** @brief  SCP_PF_*(再起動待ち・未保存) */
uint8_t ServoParams_GetFlags(void);

#endif /* APP_MOTORCTRL_SERVOPARAMS_H */
