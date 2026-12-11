#ifndef APP_MOTORCTRL_BLDCMOTOR_H
#define APP_MOTORCTRL_BLDCMOTOR_H

#include <stdbool.h>
#include <stdint.h>

#define BLDC_DUTY_MAX 1000 /* Start()に渡すDutyの最大値(千分率) */

/**
  * @brief  TIM1のPWM出力を開始し、DRV8323を有効化する
  */
void BldcMotor_Init(void);

/**
  * @brief  V/f制御を有効にする。目標Duty = boost_duty + duty_per_krpm × rpm / 1000 とし、
  *         回転数に比例して増える逆起電力に合わせて加速中もDutyを上げていく。
  * @param  boost_duty    0rpmでのDuty(巻線抵抗で電流を流すための分)
  * @param  duty_per_krpm 1000rpm当たりに足すDuty。0でV/f無効(Start()のDuty固定)
  */
void BldcMotor_SetVoltagePerSpeed(uint16_t boost_duty, uint16_t duty_per_krpm);

/**
  * @brief  アライメント→加速→定常回転のシーケンスを開始する(非ブロッキング、エンコーダ不使用)。
  *         転流はTIM7の割り込みで行う(TIM7を占有する)
  * @param  run_duty 定常運転時の目標Duty比(0〜BLDC_DUTY_MAX)。V/f有効時は
  *         回転数から求めたDutyの上限になる。実際の出力は電流上限
  *         (BldcMotor_SetTorqueLimit)を超えない範囲に自動で絞られる。
  */
void BldcMotor_Start(uint16_t run_duty);

/**
  * @brief  エンコーダを使わない正弦波駆動を開始する(非ブロッキング)。
  *         起動〜1500rpmは電流制御のI/f(一定の電流ベクトルを回す)、その先はシャント電流と電圧から
  *         推定したロータ角度でループを閉じたセンサレスFOCになり、SetTargetRpm()の回転数を
  *         速度PIで保つ(負荷がかかると電流を最大5Aまで増やして踏ん張る)。
  *         PWMは16kHzになり、TIM1の更新割り込みを使う(停止すると10kHzに戻る)。
  *         状態はBLDC_STATE_SINE(7)。脱調・過電流を検知すると停止する
  */
void BldcMotor_StartSine(void);

/**
  * @brief  モータで音を鳴らす(回転はしない)。A→BとB→Aの通電を音の周波数で切り替える。
  *         鳴らしている間、状態はBLDC_STATE_TONE(8)になり、TIM7を使う。
  * @param  freq_hz 音の周波数[Hz](50〜4000にクランプ)。0で止める(全相Hi-Z)
  * @param  duty    音量(Duty、BLDC_DUTY_MAX=100%)。12Vなら40(4%)で巻線電流 約1.5A
  */
void BldcMotor_SetTone(uint32_t freq_hz, uint16_t duty);

/**
  * @brief  StartSine()で回している最中に音を鳴らす。推定したロータのq軸方向に、音の周波数の
  *         矩形波電圧を重ねて巻線・ロータを振動させる(平均トルクは0なので回転は乱れない)。
  *         回転していない時(StartSine()以外)は何もしない。
  * @param  freq_hz 音の周波数[Hz](0で無音、4000Hzまで)
  * @param  amp_a   音の電流の目安の振幅[A](2.5Aまで。高い音ほど巻線のインダクタンスで実際は小さくなる)
  */
void BldcMotor_SetSineTone(uint32_t freq_hz, float amp_a);

/**
  * @brief  StartSine()で回転を保てずに止まった時(負荷で止められた等)、1秒後に自動で起動し直すか
  *         (デフォルト: しない)。過電流・nFAULTで止まった場合は再起動しない
  */
void BldcMotor_SetSineAutoRestart(bool enable);

/**
  * @brief  StartSine()で、シャント電流によるセンサレスFOC(閉ループ)に切り替わっていればtrue
  *         (1500rpmまではI/fで回し、そこで切り替わる)
  */
bool BldcMotor_IsSineClosedLoop(void);

/**
  * @brief  診断用: StartSine()で到達した最高の指令回転数[rpm]
  */
float BldcMotor_GetSineMaxRpm(void);

/**
  * @brief  エンコーダ転流+速度PI制御を開始する(非ブロッキング)。
  *         アライメントでエンコーダの電気角基準を取った後、BldcMotor_SetTargetRpm()の
  *         回転数(モータ軸)になるようDutyを自動調整する。V/f設定の傾き(duty_per_krpm)は
  *         フィードフォワードとして使う。Encoder_Init()を先に呼んでおくこと。
  *         上限Dutyでも回らない状態や逆回転が続くと自動で停止する。
  * @param  duty_cap PIが出力するDutyの上限(0〜BLDC_DUTY_MAX)。電流上限も別途効く。
  */
void BldcMotor_StartSpeedControl(uint16_t duty_cap);

/**
  * @brief  トルク制御を開始する(非ブロッキング、ハプティックノブ用)。
  *         速度制御と同じアライメント(約1.4秒、ロータが電気角1周分=機械角約51°往復する)の後、
  *         BLDC_STATE_TORQUE(6)になり、BldcMotor_SetTorqueCommand()の指令を出力する。
  *         指令0の間は全相Hi-Zで空転する。拘束・逆転の保護は効かない(手で回されるため)が、
  *         電流上限・過電流・nFAULTでの停止は通常どおり働く。Encoder_Init()を先に呼ぶこと。
  * @param  duty_cap 出力Duty(指令+逆起電力補償)の上限(0〜BLDC_DUTY_MAX)
  */
void BldcMotor_StartTorqueControl(uint16_t duty_cap);

/**
  * @brief  トルク制御の指令を設定する。単位はDuty(BLDC_DUTY_MAX=100%)で、
  *         停止時の巻線電流 ≒ 指令×電源電圧/巻線抵抗 に比例したトルクになる。
  *         正でエンコーダカウントが増える向き。±duty_capにクランプされる。
  */
void BldcMotor_SetTorqueCommand(float duty);

/**
  * @brief  アライメントが終わり、トルク指令を受け付けている状態ならtrue
  */
bool BldcMotor_IsTorqueReady(void);

/**
  * @brief  トルク制御に入った時点(アライメント完了位置)からのエンコーダカウント
  *         (モータ1回転=200カウント、正 = 正トルクの向き)
  */
int32_t BldcMotor_GetTorquePosition(void);

/**
  * @brief  モータとエンコーダの定数を設定する(Start〜()より前に呼ぶ。初期値はA2212: 7, 200, -1)
  * @param  pole_pairs           極対数
  * @param  counts_per_motor_rev モータ1回転当たりのエンコーダのカウント数(4逓倍後、小数可)
  * @param  enc_sign             通電パターンを正転の順に進めたときカウントが増えるなら+1、減るなら-1
  */
void BldcMotor_Configure(uint32_t pole_pairs, float counts_per_motor_rev, int32_t enc_sign);

/**
  * @brief  トルク制御中(BLDC_STATE_TORQUE)のトルク電流[mA](Low相のシャント電流を平滑化したもの)。
  *         正 = 正トルク(エンコーダカウントが増える向き)。全相Hi-Z中・トルク制御以外では0
  */
int32_t BldcMotor_GetTorqueCurrentMa(void);

/**
  * @brief  モータの巻線で音を鳴らす(終わるまで戻らない)。停止中(IDLE)だけ鳴らす
  * @param  freq_hz     周波数[Hz]
  * @param  duration_ms 長さ[ms]
  * @param  duty        かける電圧のDuty(千分率)
  */
void BldcMotor_Beep(uint32_t freq_hz, uint32_t duration_ms, uint16_t duty);

/**
  * @brief  速度/トルク制御中の実測回転数[rpm](モータ軸、符号付き。それ以外は0)。
  *         更新は10msごと
  */
float BldcMotor_GetMeasuredRpm(void);

/**
  * @brief  診断用: 速度制御中の実測回転数[0.1rpm](モータ軸)を返す(速度制御中以外は0)
  */
int32_t BldcMotor_GetMeasuredRpmX10(void);

/**
  * @brief  診断用: 速度制御の保護(拘束/逆転検知)で停止した回数を返す
  */
uint32_t BldcMotor_GetSpeedFaultCount(void);

/**
  * @brief  診断用: オープンループ(Start())で電流上限超えが続き、脱調とみなして停止した回数
  */
uint32_t BldcMotor_GetOpenLoopFaultCount(void);

/**
  * @brief  診断用: 指定した通電パターン(0〜5)を転流せずに保持する。
  *         電流制限・過電流保護・nFAULT停止は通常どおり働く。
  */
void BldcMotor_HoldStep(uint8_t step_index, uint16_t duty);

/**
  * @brief  Start()(オープンループ)の加速時間[ms]を設定する(START_RPM→目標回転数、デフォルト4000ms)
  */
void BldcMotor_SetRampTime(uint32_t ramp_ms);

/**
  * @brief  Start()の2段階加速: from_rpmに達した後はrate_rpm_per_s[rpm/秒]でゆっくり加速する。
  *         (それまではSetRampTime()の傾き)。rate_rpm_per_s=0で無効
  */
void BldcMotor_SetSlowRamp(uint32_t from_rpm, uint32_t rate_rpm_per_s);

/**
  * @brief  定常回転時の目標回転数を設定する(モータ軸[rpm]、デフォルト500rpm、10〜12000rpmにクランプ)。
  *         速度制御中(StartSpeedControl)はいつ呼んでもよく、PIが新しい目標へ追従させる。
  *         回転中に呼んだ場合、RUN状態では即座に新しい転流間隔に切り替わる
  *         (急な変更は脱調しうるので、大きく変える場合は停止→Startし直すこと)。
  */
void BldcMotor_SetTargetRpm(uint32_t rpm);

/**
  * @brief  診断用: 現在転流している速度に対応する回転数[rpm]を返す(停止中は0)
  */
uint32_t BldcMotor_GetCommandRpm(void);

/**
  * @brief  トルク制御用の電流上限を設定する(電流フィードバックでDutyを自動調整する)
  * @param  limit_ma 相電流の上限[mA](絶対値)。0を指定すると制限なし(既存動作)になる。
  */
void BldcMotor_SetTorqueLimit(uint32_t limit_ma);

/**
  * @brief  診断用: 電流フィードバック後の実効Duty(0〜BLDC_DUTY_MAX)を返す
  */
uint16_t BldcMotor_GetEffectiveDuty(void);

/**
  * @brief  診断用: 直近のサンプルで見た相電流のピーク値(絶対値、mA)を返す
  */
int32_t BldcMotor_GetPeakCurrentMa(void);

/**
  * @brief  即座に全相をHi-Zにして停止する
  */
void BldcMotor_Stop(void);

/**
  * @brief  起動シーケンス/転流の状態機械を進める。mainループから毎回呼ぶこと。
  *         nFAULTを検知した場合は自動的に停止する。
  */
void BldcMotor_Update(void);

bool BldcMotor_IsRunning(void);

/**
  * @brief  診断用: 現在の状態を返す(0=IDLE,1=ALIGN,2=RAMP,3=RUN,4=HOLD,5=SPEED,6=TORQUE,7=SINE,8=TONE)
  */
uint32_t BldcMotor_GetState(void);

/**
  * @brief  診断用: 現在の転流ステップ番号(0〜5)を返す
  */
uint32_t BldcMotor_GetStepIndex(void);

/**
  * @brief  診断用: nFAULTで停止した回数を返す
  */
uint32_t BldcMotor_GetFaultCount(void);

/**
  * @brief  診断用: ソフトウェア電流保護で停止した回数を返す
  */
uint32_t BldcMotor_GetOvercurrentCount(void);

#endif /* APP_MOTORCTRL_BLDCMOTOR_H */
