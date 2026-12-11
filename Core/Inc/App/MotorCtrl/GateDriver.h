#ifndef APP_MOTORCTRL_GATEDRIVER_H
#define APP_MOTORCTRL_GATEDRIVER_H

#include <stdbool.h>

/**
  * @brief  DRV8323のENABLE/CALピンを初期状態(無効・非キャリブレーション)にする
  */
void GateDriver_Init(void);

/**
  * @brief  DRV8323をゲート出力可能な状態にする
  */
void GateDriver_Enable(void);

/**
  * @brief  DRV8323のゲート出力を止める(フェイルセーフ用)
  */
void GateDriver_Disable(void);

/**
  * @brief  nFAULTピンの状態を読む
  * @retval true: フォルト発生中(Low), false: 正常
  */
bool GateDriver_IsFaulted(void);

/**
  * @brief  電流センスアンプのキャリブレーションモードを切り替える
  *         (CAL=Highでアンプ入力を内部短絡し、オフセット電圧のみを出力させる)
  * @param  enable true: キャリブレーションモードにする, false: 通常動作に戻す
  */
void GateDriver_SetCalibrationMode(bool enable);

#endif /* APP_MOTORCTRL_GATEDRIVER_H */
