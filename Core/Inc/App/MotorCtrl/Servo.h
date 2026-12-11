#ifndef APP_MOTORCTRL_SERVO_H
#define APP_MOTORCTRL_SERVO_H

#include <stdbool.h>
#include <stdint.h>

/*
 * BLDC / BDC(ブラシ付き)共通のサーボ。電圧(BDCのみ)・電流・速度・位置を基板内で制御する。
 * 設定値はServoParams(ServoCanProtocol.hのSCP_P_*)、モードはSCP_MODE_*。
 *
 *   位置ループ: 台形速度プロファイルの参照 → 速度指令 = 参照速度 + Kp·誤差 + I       (1kHz)
 *   速度ループ: 電流指令 = Kp·誤差 + I(電流上限でクランプ)                          (1kHz)
 *   電流ループ: 電圧 = Kp·誤差 + I(電圧上限・電源電圧でクランプ)                      (1kHz)
 *   BLDC: 電圧をエンコーダ転流のトルク制御(BldcMotor)に渡す。起動時に自動でアライメントする
 *   BDC : 電圧をH橋(BrushedMotor)のDutyにする
 */

/** @brief  設定値に従ってモータのドライバと電流センサを初期化する(ServoParams_Load()の後) */
void Servo_Init(void);

/* 起動音を鳴らす(終わるまで戻らない、1秒弱)。BDC: スピーカーで ド↗ソ↗ド↗ソ、
 * BLDC: モータで ド↗ソ↗ド↗ソ↗ド + スピーカーで長3度上の和音。
 * 電源電圧が読めてから(BoardId_Init()の後に)呼ぶ */
void Servo_PlayStartupSound(void);

/** @brief  mainループから毎回呼ぶ(制御は1ms周期、BLDCの転流も中で行う) */
void Servo_Update(void);

/**
  * @brief  指令を受け付ける(SCP_MODE_*、値の単位はServoCanProtocol.h)。
  *         異常で止まっている間はOFF以外を受け付けない(OFFで解除)。非常停止中も受け付けない。
  * @retval 受け付けたらtrue
  */
bool Servo_SetCommand(uint8_t mode, float value);

/** @brief  非常停止の通知を受けた(released: 0x001ならtrue、0x000ならfalse) */
void Servo_OnEstopFrame(bool released, bool drive); /* 0x000: (false, false)、0x001: (true, 値のbit0) */
void Servo_SetSolo(bool on);                       /* 単独モード(非常停止・READY/DRIVEを無視)。再起動で戻る */
bool Servo_IsSolo(void);
bool Servo_IsBdc(void); /* モータの種類(基板のスイッチ PA5 で決まる) */
bool Servo_IsWaiting(void);

/** @brief  今の位置をdeg[出力軸]とする */
void Servo_SetPosition(float deg);

/* 経路の通過点を1つ足す(dt_msのbit15 = 最後の点)。経路追従モードで開始待ち・実行中のときだけ受け付ける */
bool Servo_TrajPoint(float pos_deg, float speed_rpm, uint16_t dt_ms);
void Servo_GetTrajState(uint8_t *state, uint8_t *queued, uint8_t *dropped, uint32_t *time_ms);

/** @brief  モータに何も出力していなければtrue(電流センサのゼロ点の再校正に使う) */
bool Servo_IsOutputOff(void);

float   Servo_GetPositionDeg(void);
float   Servo_GetSpeedRpm(void);
float   Servo_GetCurrentA(void);
float   Servo_GetVbusV(void);
uint8_t Servo_GetModeFlags(void); /* SCP_MODE_* | SCP_SF_* */
uint8_t Servo_GetFault(void);     /* SCP_FAULT_* */

#endif /* APP_MOTORCTRL_SERVO_H */
