#ifndef APP_COMM_CANBUS_H
#define APP_COMM_CANBUS_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h" /* CAN_SERVO_MODE */

/*
 * CAN_SERVO_MODE=1(main.h): サーボ基板のプロトコル。IDの決め方・データの形は ServoCanProtocol.h、
 *   説明は docs/can_protocol.md。基板番号(1〜16)は設定値 SCP_P_BOARD_ID(Flashに保存)。
 * CAN_SERVO_MODE=0: ブラシ付きモータの旧テストモード(main.cのBRUSHED_TEST_MODE)。基板番号はCAN_BOARD_ID:
 *   受信ID = 0x300 + CAN_BOARD_ID … 電圧(Duty)・方向
 *   送信ID = 0x400 + CAN_BOARD_ID … エンコーダ累積カウント
 */
#ifndef CAN_BOARD_ID
#define CAN_BOARD_ID 1u
#endif

/**
  * @brief  FDCAN1のフィルタ・割り込みを設定し、通信を開始する。
  *         自基板宛てのIDだけを受け付け、それ以外はハードウェアフィルタで破棄する。
  *         CAN_SERVO_MODEではServoParams_Load()の後に呼ぶ(基板番号を使うため)。
  */
void CanBus_Init(void);

/**
  * @brief  Bus-Off等のエラー状態が発生しているかどうかを返す(PC15点滅の判定に使う)
  */
bool CanBus_HasError(void);

/**
  * @brief  CAN受信割り込みで保存された最新のコマンドを、メインループのコンテキストで適用する。
  *         CAN_SERVO_MODE=0: 電圧(Duty)・方向をBrushedMotorへ適用する。タイムアウトによる
  *         自動停止は行わない(最後に受け取ったコマンドを保持し続ける)。
  *         CAN_SERVO_MODE=1: 受信したフレームを処理し(Servoへの指令・設定値の読み書き)、状態を送信する。
  *         mainループから毎回呼ぶこと。
  */
void CanBus_Update(void);

/**
  * @brief  エンコーダの累積カウントをID=0x400+CAN_BOARD_IDで送信する(byte[0-3]にint32_t、リトルエンディアン)。
  *         送信FIFOに空きが無いときは何もしない。
  */
void CanBus_SendEncoderCount(int32_t count);

#endif /* APP_COMM_CANBUS_H */
