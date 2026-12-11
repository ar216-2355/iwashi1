#ifndef APP_SENSING_CURRENTSENSOR_H
#define APP_SENSING_CURRENTSENSOR_H

#include <stdbool.h>
#include <stdint.h>

/* DRV8323電流センスアンプのハードウェア仕様(基板依存の値) */
#define CURRENT_SENSE_GAIN_V_PER_V 40.0f  /* CSAゲイン [V/V] */
#define CURRENT_SENSE_SHUNT_OHM    0.001f /* シャント抵抗 [Ω] */

typedef struct
{
  float voltage_a_mv; /* SOAのADC電圧[mV] */
  float voltage_b_mv; /* SOBのADC電圧[mV] */
  float voltage_c_mv; /* SOCのADC電圧[mV] */
  float current_a_a;  /* A相電流[A] */
  float current_b_a;  /* B相電流[A] */
  float current_c_a;  /* C相電流[A] */
  float offset_a_mv;  /* CALで測定したA相のゼロ電流点[mV] */
  float offset_b_mv;  /* 同B相 */
  float offset_c_mv;  /* 同C相 */
  float vdda_mv;       /* VREFINTから実測したADC基準電圧[mV] */
  uint32_t sample_seq; /* 更新されるたびに+1。同一サンプルの重複検知に使う */
  bool is_valid;       /* false: 直近のサンプルがADCレンジの端に張り付いた異常値のため無効
                           (DRV8323がフォルト等でCSA出力を駆動できていない状態を示す) */
} CurrentSensorData_t;

/**
  * @brief  ADCキャリブレーション・VDDA実測・電流センスアンプのオフセット測定を行い、
  *         その後TIM1の更新イベント(PWM周期)に同期した連続サンプリングを開始する。
  * @note   呼び出し中はDRV8323のCALピンを一時的にHighにするため、呼び出し時に
  *         モータへ電流が流れていないこと。また、この関数を呼ぶ時点でTIM1の
  *         PWM出力が開始されている(周期的な更新イベントが発生している)こと。
  */
void CurrentSensor_Init(void);

/**
  * @brief  直近のサンプルで得られた値を取得する(TIM1周期ごとに割り込みで自動更新される)
  */
const CurrentSensorData_t *CurrentSensor_GetData(void);

/**
  * @brief  診断用: CurrentSensor_Init()内のADCキャリブレーション結果(HAL_StatusTypeDef)
  */
uint32_t CurrentSensor_GetCalibrationStatus(void);

/**
  * @brief  診断用: 起動時のVDDA/オフセット測定がタイムアウトしたかどうか
  */
bool CurrentSensor_DidCalibrationTimeout(void);

/**
  * @brief  直近のサンプル値を新しいゼロ電流点(オフセット)として採用し直す。
  *         CurrentSensor_Init()内のCALピンによるオフセット測定は、基板の配線や
  *         部品ばらつきにより実機動作時の真のゼロ点と系統的にずれることがある
  *         (Duty=0でFETがHi-Zなのに数百〜千mA台の電流が見え続ける場合はこれが原因)。
  *         必ずモータに電流が流れていない(全FETがHi-Zの)ことが保証された状態、かつ
  *         CurrentSensor_Init()呼び出し後に連続サンプリングが最低1回は完了した
  *         状態(is_valid==trueのサンプルが得られている状態)で呼ぶこと。
  */
void CurrentSensor_ZeroCalibrate(void);

/**
  * @brief  電源電圧(PB2、1/16分圧)の変換が終わっていれば取り込み、次の変換を始める。
  *         mainループから毎回呼ぶ(非ブロッキング)。CurrentSensor_Init()の後で呼ぶこと
  */
void CurrentSensor_UpdateVbus(void);

/**
  * @brief  平滑化した電源電圧[mV]。まだ1回も測れていなければ0
  */
float CurrentSensor_GetVbusMv(void);

/**
  * @brief  基板番号の電圧(PA6)のVDDAに対する比(0〜1、平滑化済み)。まだ測っていなければ負。
  *         CurrentSensor_UpdateVbus()が電源電圧と交互に変換して更新する
  */
float CurrentSensor_GetBoardIdRatio(void);

#endif /* APP_SENSING_CURRENTSENSOR_H */
