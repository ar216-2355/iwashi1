/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "fdcan.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdio.h>
#include "App/MotorCtrl/BrushedMotor.h"
#include "App/MotorCtrl/BldcMotor.h"
#include "App/MotorCtrl/HapticKnob.h"
#include "App/MotorCtrl/PositionCtrl.h"
#include "App/Indicator/Buzzer.h"
#include "App/Indicator/Melody.h"
#include "App/Indicator/GearPulse.h"
#include "App/Sensing/CurrentSensor.h"
#include "App/Sensing/Encoder.h"
#include "App/Comm/CanBus.h"
#include "App/Comm/UartComm.h"
#include "App/MotorCtrl/Servo.h"
#include "App/MotorCtrl/ServoParams.h"
#include "App/Indicator/BoardId.h"
#include "App/Comm/ServoCanProtocol.h"
#include "App/MotorCtrl/GateDriver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 1: PC13/14/15のLED点灯確認のみ行う(モータは一切駆動しない)
   0: 通常動作(BLDCを500rpmで回す) */
#define LED_CHECK_MODE 0
#define LED_CHECK_STEP_MS 500u /* LED確認パターンの1ステップの時間 [ms] */

/* 1: ブラシ付きモータをCAN(ID=0x300+CAN_BOARD_ID)で受けた電圧・方向で駆動し、
 *    エンコーダ(PB4/PB5, TIM3)の累積カウントをCAN(ID=0x400+CAN_BOARD_ID)で10msごとに送信する。
 *    BLDCは駆動しない
 * 0: BLDC動作確認(BldcMotorを使う) */
#define BRUSHED_TEST_MODE 0
/* サーボ基板として動かす(CANで電圧・電流・速度・位置制御、設定値はFlash)かどうかは main.h の CAN_SERVO_MODE。
 * 1にすると、ここにあるテストモードはすべて使われない */
#if CAN_SERVO_MODE && BRUSHED_TEST_MODE
#error "CAN_SERVO_MODE(main.h)とBRUSHED_TEST_MODEは同時に使えない"
#endif
#define ENCODER_CAN_SEND_INTERVAL_MS 10u /* エンコーダカウントのCAN送信間隔 [ms] */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#if 0 /* CAN通信確認中につき無効化(PC13/14/15をCANのステータス表示に使うため) */
#define LED_PWM_PERIOD_MS   2u      /* ソフトウェアPWMのキャリア周期 [ms] */
#define LED_CYCLE_MS        3000u  /* 1色が明滅を一巡する周期 [ms] */


typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  uint32_t phase_offset_ms; /* 他の色に対する位相のずれ */
} LedChannel_t;

static const LedChannel_t led_channels[3] =
{
  { Yellow_GPIO_Port, Yellow_Pin, 0u },
  { Green_GPIO_Port,  Green_Pin,  LED_CYCLE_MS / 3u },
  { Red_GPIO_Port,    Red_Pin,    (LED_CYCLE_MS * 2u) / 3u },
};
#endif

/* --- CAN通信確認用 --- */
#define STATUS_LED_BLINK_MS 500u /* 緑LED: 制御基板の指示で待っている間の点滅(点灯・消灯それぞれ) */
#define ERROR_LED_BLINK_INTERVAL_MS 200u /* PC15(Red)の点滅周期 [ms] */

/* --- ブラシ付きモータ出力確認用の一時テストコード(BLDC動作確認中は無効) ---
   入力電圧の1/2(Duty50%)と1/4(Duty25%)を交互に出力する */
#define MOTOR_TEST_INTERVAL_MS 2000u /* 切り替え間隔 [ms] */
#define MOTOR_TEST_DUTY_HALF   (BRUSHED_DUTY_MAX / 2)
#define MOTOR_TEST_DUTY_QUARTER (BRUSHED_DUTY_MAX / 4)

/* --- BLDC動作確認用の一時テストコード --- */
/* 対象モータ: A2212 1000KV(アウターロータ、12N14P=7極対、巻線抵抗 約0.1Ω、定格3S=12V)。
 * 逆起電力は回転数に比例する(1000KVなら1000rpm当たり1V)ため、固定Dutyでは
 * 高回転で電圧が足りず脱調する。そこでV/f制御で
 *   出力電圧 = ブースト電圧(巻線抵抗に電流を流す分) + 回転数/KV(逆起電力分)
 * となるようDutyを回転数に比例させて上げる。12V電源の想定で
 *   500rpm → 0.3V+0.5V = 0.8V ≒ Duty 6.6%(固定Duty 6%で回った実績に近い)
 *  1500rpm → 0.3V+1.5V = 1.8V ≒ Duty 15%
 *  2000rpm → 0.3V+2.0V = 2.3V ≒ Duty 19%
 * 電源電圧が違う場合はBLDC_SUPPLY_MVを実測値に直すこと。
 * 加速中に脱調(振動して回らない)するならBLDC_VF_BOOST_MVを上げ、
 * 発熱・電流が大きいなら下げる。 */
#define BLDC_SUPPLY_MV      12000u /* モータ電源電圧[mV] */
#define BLDC_MOTOR_KV       1000u  /* モータのKV値[rpm/V] */
#define BLDC_VF_BOOST_MV    300u   /* 0rpmでの出力電圧[mV] */
#define BLDC_VF_BOOST_DUTY  ((BLDC_VF_BOOST_MV * BLDC_DUTY_MAX) / BLDC_SUPPLY_MV)
#define BLDC_VF_DUTY_PER_KRPM ((1000000u / BLDC_MOTOR_KV) * BLDC_DUTY_MAX / BLDC_SUPPLY_MV)
#define BLDC_TEST_RUN_DUTY 250u /* V/fで求めたDutyの上限(25%)。実際の出力は電流上限に自動で絞られる */
#define BLDC_TEST_TARGET_RPM 480u /* 定常運転時の目標回転数[rpm](モータ軸。エンコーダ軸はその1/2) */
#define BLDC_TEST_TORQUE_LIMIT_MA 3000u /* 電流(トルク)上限[mA]。無負荷のA2212なら十分な値 */

/* 1: エンコーダ転流+速度PI制御でBLDC_TEST_TARGET_RPMに保つ(BldcMotor_StartSpeedControl)
 * 0: オープンループ(V/f)で回す(BldcMotor_Start) */
#define BLDC_SPEED_CONTROL_MODE 1
/* 1: 電源投入後すぐにモータを回し始める
 * 0: 起動後は停止したまま待ち、UARTのSTARTコマンド(Arduino NanoのD2スイッチ等)で回し始める */
#define BLDC_AUTO_START 1
/* 速度PIが出せるDutyの上限(60%)。最高5000rpmでは逆起電力だけで約5V(Duty 42%)、
 * 巻線抵抗・負荷の分を足して50%前後必要なので、加速の余裕を見てこの値にしている。
 * 拘束時に流れうる電流もこれに比例して大きくなるが、電流上限(BLDC_TEST_TORQUE_LIMIT_MA)で
 * Dutyが自動で絞られ、上限に張り付いたまま回らない状態が2秒続くと自動停止する */
#define BLDC_SPEED_DUTY_CAP 600u

/* 1: ハプティックノブ。起動後(約1.4秒のアライメントの後)、BLDCの軸を手で回すと
 *    クリック感(1回転20クリック)が出る。モードや強さはUARTのKNOB/DET/STR/RANGEで変更できる。
 *    BLDC_AUTO_STARTの速度制御の代わりに動く。アライメント中はつまみに触らないこと
 * 0: 従来どおり(BLDC_AUTO_STARTに従う) */
#define HAPTIC_KNOB_MODE 0

/* 1: エンコーダを一切使わず(TIM3を読まない)、オープンループ(V/f)でA2212の最高速度まで回す。
 *    A2212 1000KVの無負荷回転数は 12V × 1000KV = 12000rpm が理論上限で、実際は損失分で
 *    1割ほど下がるため、余裕を見てOPENLOOP_MAX_RPMを目標にする。
 *    位置を見ずに回すので、加速が速すぎたり電圧が足りなかったりすると脱調する(振動して止まる)。
 *    その場合はOPENLOOP_RAMP_MSを延ばすかOPENLOOP_MAX_RPMを下げること。
 *    エンコーダを読まないのでPB0(GearPulse)とUARTの歯車情報は更新されない。
 *    HAPTIC_KNOB_MODE / BLDC_AUTO_STARTより優先する
 * 0: 無効 */
#define OPENLOOP_MAX_SPEED_MODE 0
/* 1: エンコーダ転流(BldcMotor_StartSpeedControl)で最高速度まで回す。
 *    目標を理論上限(12000rpm)にし、速度PIをDuty上限に張り付かせて電源電圧なりの最高速度を出す。
 *    エンコーダはモータの1/2の速度で回る(BldcMotor.cのMOTOR_REVS_PER_ENCODER_REV=2)。
 *    加速の速さは電流上限(ENCODER_MAX_TORQUE_LIMIT_MA)で決まる。
 *    回転数はUARTのSTAT(rpm=、モータ軸)で確認する。
 *    HAPTIC_KNOB_MODE / BLDC_AUTO_STARTより優先する(OPENLOOP_MAX_SPEED_MODE=0のときのみ有効)
 * 0: 無効 */
#define ENCODER_MAX_SPEED_MODE  0
#define ENCODER_MAX_RPM         12000u /* 目標回転数(モータ軸)[rpm]。届かない値にしてDuty上限まで出させる */
/* Duty上限(95%)。100%にするとApplyStepCcr()のローサイドON区間(period - ccr)が負になり
 * 電流サンプリングの位置が壊れるため、少し手前で止める */
#define ENCODER_MAX_DUTY_CAP    950u
#define ENCODER_MAX_TORQUE_LIMIT_MA 4000u /* 電流上限[mA](加速中の電流をここで抑える) */
/* 3: 仮想フライホイール。起動後(約1.6秒のアライメントの後)、軸を手で回すと重いはずみ車のような
 *    手応えになり、勢いをつけて離すと惰性で回り続けて約20秒かけて止まる。つかめば止められる。
 *    回転中は黄LED点灯。重さ・減衰はPositionCtrl.cのg_fly_j / g_fly_b
 * 2: ティーチング&プレイバック。起動後(約1.6秒のアライメントの後)は力が抜けているので、
 *    手で軸を回して動きを教える(黄LED点灯=記録中、最大8秒、1秒止めると記録終了)。
 *    するとモータが記録の始めの位置に戻り、同じ動きを同じ速さで3回再生する(黄LED点滅)。
 *    終わるとまた力が抜け、次の教示を待つ。UARTの「POS <角度>」で通常の位置制御に切り替わる
 * 1: 位置制御(PositionCtrl)。起動後(約1.6秒のアライメントの後)、エンコーダ軸の角度で
 *    POS_DEMO_TARGETSの位置へ順に動かし、それぞれPOS_DEMO_HOLD_MSずつ止める(繰り返す)。
 *    角度はエンコーダ軸(モータの1/2の速度)で、0°はアライメント完了位置。
 *    UARTの「POS <角度>」で任意の位置へ動かすと、デモの自動移動は止まる。
 *    アライメント中は軸に触らないこと。ENCODER_MAX_SPEED_MODE / HAPTIC_KNOB_MODEより優先する
 *    (OPENLOOP_MAX_SPEED_MODE=0のときのみ有効)
 * 0: 無効 */
#define POSITION_CTRL_MODE      3
/* 1: エンコーダ無しのモータを低速で回すテスト(現在: BDUAV 5065-140KV、14極=7極対)。
 *    電流制御した一定の大きさ(SINE_I_REF_A=1.5A peak)の電流ベクトルを、一定の回転数で回す(I/f)。
 *    指令は600rpm(BldcMotor.cのLAMBDA_MIN_RPM)未満に留めること。そうすればλ補正・FOC切替・
 *    脱調判定は働かず、純粋なI/fのまま回る(モータ定数がA2212のままでも問題にならない)。
 *    BldcMotorの回転数はMOTOR_POLE_PAIRS(=7)基準。電流上限超過が続くと停止する。
 *    (マブチ IA/IB-A3BZAで試したときは電気8Hz=68rpm指令だった)
 *    他のモードより優先する
 * 0: 無効 */
#define SLOW_SINE_TEST_MODE     1
#define SLOW_SINE_RPM           200u   /* [rpm](7極対基準)。140KV×12Vの無負荷上限は約1700rpm */
#define SLOW_SINE_CURRENT_LIMIT_MA 3000u
#define POS_DEMO_HOLD_MS        1500u
#define POS_TORQUE_LIMIT_MA     3000u /* 電流上限[mA] */
#define OPENLOOP_MAX_RPM      12000u /* 目標回転数(モータ軸)[rpm]。どこまで上がるか探るため理論上限にしている */
#define OPENLOOP_RAMP_MS        120000u /* 10rpm→目標回転数を一気に加速した場合の時間[ms](約100rpm/秒) */
/* 2段階加速: 前回の実機ではこの傾きのまま8193rpmでDRV8323の過電流(nFAULT)で停止したため、
 * その手前からゆっくり加速して、どこまで同期を保てるか探る */
#define OPENLOOP_SLOW_FROM_RPM  7500u  /* ここから先はゆっくり加速 */
#define OPENLOOP_SLOW_RATE      100u   /* [rpm/秒] 7500→12000rpmに45秒 */
#define OPENLOOP_DUTY_CAP       1000u  /* V/fで決まるDutyの上限(100%)。10000rpmで約86%になる */
#define OPENLOOP_TORQUE_LIMIT_MA 4000u /* 電流上限[mA] */
/* 1: BLDCモータを回しながら音楽を鳴らす。Melody.cの曲(山の魔王の宮殿にて)を繰り返し再生する。
 *    回転はエンコーダを使わない正弦波駆動(BldcMotor_StartSine)。音は回転用の電流に、音の周波数の
 *    電流を重ねて出す(BldcMotor_SetSineTone)。曲が加速して盛り上がるのに合わせて回転数と音量も上げる。
 *    他のモードより優先する
 * 2: 回さずに鳴らす(A→BとB→Aの通電を音の周波数で切り替える。ESCの起動音と同じ原理)
 * 0: 無効 */
#define MOTOR_MUSIC_MODE        0
/* 回転数[rpm]: 曲の盛り上がり0→100でMIN→MAX(前回の試験で約4400rpmまで安定して回った) */
#define MOTOR_MUSIC_RPM_MIN     1500u
#define MOTOR_MUSIC_RPM_MAX     4000u
/* 音量: 回しながらの場合は音の電流の振幅[mA]、回さない場合はDuty。盛り上がりに合わせてMIN→MAX */
#define MOTOR_MUSIC_TONE_MA_MIN 1200u
#define MOTOR_MUSIC_TONE_MA_MAX 2500u
#define MOTOR_MUSIC_DUTY_MIN    35u
#define MOTOR_MUSIC_DUTY_MAX    70u
/* 電流上限(脱調判定)[mA]。回転用(最大3A)と音の電流(最大2A)が重なるので広めにしておく */
#define MOTOR_MUSIC_CURRENT_LIMIT_MA 6000u

/* 1: 正弦波駆動(BldcMotor_StartSine)。1500rpmまではI/f、その先はシャント電流で角度を推定する
 *    センサレスFOC(閉ループ)でSENSORLESS_RPMを保つ。負荷をかけても電流を増やして脱調せずに回り続け、
 *    止められたら1秒後に自動で起動し直す(ESCと同じ振る舞い)。
 *    (OPENLOOP_RAMP_MS等は使わない。加速の速さ等はBldcMotor.cのSINE_～とFOC_～で設定)
 * 0: 6ステップ(矩形波)のV/fで回す(BldcMotor_Start)。12Vでも500〜600rpmで脱調していた */
#define OPENLOOP_SINE           1
#define SENSORLESS_RPM          3000u  /* 正弦波駆動で保つ回転数[rpm] */
#define SENSORLESS_CURRENT_LIMIT_MA 6500u /* 平滑化した相電流がこれを超え続けたら停止(FOCの電流上限は5A) */
/* ハプティックノブ時の電流上限[mA]。端ストップを強く押し込み続けた時の発熱を抑える */
#define HAPTIC_TORQUE_LIMIT_MA 4000u

/* 1: 相テスト。6つの通電パターンを1つずつPHASE_TEST_STEP_MSずつ保持する(回転はさせない)。
 *    正常なら1パターンごとにロータが同じ向きに少しずつ(機械角で約8.6°)動き、
 *    UARTの電流は「High相=+、Low相=-、Hi-Z相≒0」になる。
 *    断線している相があると、その相を使う4パターンで電流が流れずロータが動かない。
 * 0: 通常動作(500rpmで回す) */
#define BLDC_PHASE_TEST_MODE 0
#define PHASE_TEST_STEP_MS 1000u
#define PHASE_TEST_DUTY 30u /* 3%。停止中は逆起電力が無いので、12Vで約0.36V/(2相直列 約0.2Ω)≒1.8A */

#define CURRENT_REPORT_INTERVAL_MS 200u /* 電流値のUART送信間隔 [ms] */

/* --- エンコーダ単体動作確認用 --- */
#define ENCODER_REPORT_INTERVAL_MS 200u /* エンコーダ値のUART送信間隔 [ms] */

/* 電流センスアンプの出力は温度ドリフト等で時間とともにオフセットがずれていく
   (起動時の1回だけの校正では追従できない)。Duty=0(モータ非通電)が続いている間、
   この間隔で実測値を新しいゼロ点として採用し直す */
#define CURRENT_ZERO_RECAL_INTERVAL_MS 500u
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
#if 0 /* CAN通信確認中につき無効化 */
static uint8_t LED_GetBrightness(uint32_t now_ms, uint32_t phase_offset_ms);
static void LED_Update(void);
#endif
#if 0 /* BLDC動作確認中につき無効化 */
static void MotorTest_Update(void);
#endif
#if 0 /* UARTはUartCommのコマンド通信に使うため無効化 */
static void CurrentReport_Update(void);
#endif
#if BLDC_PHASE_TEST_MODE
static void PhaseTest_Update(void);
#endif
#if 0 /* BLDC動作確認中につき無効化(UARTをCurrentReportと取り合うため) */
static void EncoderReport_Update(void);
#endif
static void ErrorLed_Update(void);
static void CurrentZeroRecal_Update(void);
#if BRUSHED_TEST_MODE
static void EncoderCan_Update(void);
#endif
#if LED_CHECK_MODE
static void LedCheck_Update(void);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if LED_CHECK_MODE
/**
  * @brief  PC13(Yellow)/PC14(Green)/PC15(Red)の点灯確認。
  *         Yellow→Green→Red→全点灯→全消灯 をLED_CHECK_STEP_MSごとに繰り返す。
  *         非ブロッキング、mainループから毎回呼ぶ。
  */
static void LedCheck_Update(void)
{
  static uint32_t last_tick = 0u;
  static uint8_t step = 0u;
  static bool initialized = false;
  uint32_t now = HAL_GetTick();

  if (initialized && ((now - last_tick) < LED_CHECK_STEP_MS))
  {
    return;
  }
  if (initialized)
  {
    step = (uint8_t)((step + 1u) % 5u);
  }
  initialized = true;
  last_tick = now;

  bool yellow = (step == 0u) || (step == 3u);
  bool green  = (step == 1u) || (step == 3u);
  bool red    = (step == 2u) || (step == 3u);

  HAL_GPIO_WritePin(Yellow_GPIO_Port, Yellow_Pin, yellow ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(Green_GPIO_Port,  Green_Pin,  green  ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(Red_GPIO_Port,    Red_Pin,    red    ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#endif

#if 0 /* CAN通信確認中につき無効化 */
/**
  * @brief  三角波で0-100[%]の明るさを計算する(呼吸するような明滅効果)
  */
static uint8_t LED_GetBrightness(uint32_t now_ms, uint32_t phase_offset_ms)
{
  uint32_t t = (now_ms + phase_offset_ms) % LED_CYCLE_MS;
  uint32_t half = LED_CYCLE_MS / 2u;
  uint32_t level = (t < half) ? t : (LED_CYCLE_MS - t); /* 0→half→0 と往復 */
  return (uint8_t)((level * 100u) / half);
}

/**
  * @brief  ソフトウェアPWMで3色LEDを更新する(非ブロッキング、mainループから毎回呼ぶ)
  */
static void LED_Update(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t pwm_phase = now % LED_PWM_PERIOD_MS;

  for (uint8_t i = 0u; i < 3u; i++)
  {
    uint8_t brightness = LED_GetBrightness(now, led_channels[i].phase_offset_ms);
    uint32_t on_time = (brightness * LED_PWM_PERIOD_MS) / 100u;
    GPIO_PinState state = (pwm_phase < on_time) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(led_channels[i].port, led_channels[i].pin, state);
  }
}
#endif

/**
  * @brief  何か問題があれば(CANのBus-Off/エラー)PC15(Red)を点滅させる。
  *         問題が無ければ消灯したままにする。非ブロッキング、mainループから毎回呼ぶ。
  */
#if BLDC_PHASE_TEST_MODE
/**
  * @brief  相テスト: 通電パターン0〜5を順番にPHASE_TEST_STEP_MSずつ保持する。
  *         パターンが変わるたびにYellow LEDをトグルする(目視でタイミングを合わせる用)。
  *         過電流やnFAULTでBLDCが停止した場合はそのまま停止状態を保つ。
  */
static void PhaseTest_Update(void)
{
  static uint32_t last_tick = 0u;
  static uint8_t step = 0u;
  static bool started = false;
  uint32_t now = HAL_GetTick();

  if (started && !BldcMotor_IsRunning())
  {
    return;
  }
  if (started && ((now - last_tick) < PHASE_TEST_STEP_MS))
  {
    return;
  }
  if (started)
  {
    step = (uint8_t)((step + 1u) % 6u);
  }
  started = true;
  last_tick = now;

  BldcMotor_HoldStep(step, PHASE_TEST_DUTY);
  HAL_GPIO_TogglePin(Yellow_GPIO_Port, Yellow_Pin);
}
#endif

#if MOTOR_MUSIC_MODE
/* Melodyの音の出力先: モータで鳴らす */
static void MotorMusic_Tone(uint32_t freq_hz)
{
  uint32_t intensity = Melody_GetIntensity();
#if MOTOR_MUSIC_MODE == 1
  uint32_t rpm = MOTOR_MUSIC_RPM_MIN + (((MOTOR_MUSIC_RPM_MAX - MOTOR_MUSIC_RPM_MIN) * intensity) / 100u);
  uint32_t tone_ma = MOTOR_MUSIC_TONE_MA_MIN + (((MOTOR_MUSIC_TONE_MA_MAX - MOTOR_MUSIC_TONE_MA_MIN) * intensity) / 100u);
  BldcMotor_SetTargetRpm(rpm); /* 回転数はBldcMotor側で少しずつ追従する */
  BldcMotor_SetSineTone(freq_hz, (float)tone_ma / 1000.0f);
#else
  uint32_t duty = MOTOR_MUSIC_DUTY_MIN + (((MOTOR_MUSIC_DUTY_MAX - MOTOR_MUSIC_DUTY_MIN) * intensity) / 100u);
  BldcMotor_SetTone(freq_hz, (uint16_t)duty);
#endif
}
#endif

#if (POSITION_CTRL_MODE == 1) && !OPENLOOP_MAX_SPEED_MODE && !CAN_SERVO_MODE
/* 位置制御のデモ: 目標角度[0.1°、エンコーダ軸]を順に切り替える */
static const int16_t s_pos_demo_targets[] = { 900, 1800, 3600, 0, -1800, 450, 0 };

static void PosDemo_Update(void)
{
  static uint32_t last_tick = 0u;
  static uint8_t index = 0u;
  static bool was_ready = false;
  uint32_t now = HAL_GetTick();
  bool ready = PositionCtrl_IsReady();

  if (!ready || !g_pos_demo_enabled)
  {
    was_ready = ready;
    return;
  }
  if (!was_ready)
  {
    was_ready = true;
    last_tick = now; /* 0°で一度止まってから動き出す */
    index = 0u;
    return;
  }
  if ((now - last_tick) >= POS_DEMO_HOLD_MS)
  {
    last_tick = now;
    PositionCtrl_SetTargetX10(s_pos_demo_targets[index]);
    HAL_GPIO_TogglePin(Yellow_GPIO_Port, Yellow_Pin); /* 目標が変わるたびに点滅 */
    index = (uint8_t)((index + 1u) % (sizeof(s_pos_demo_targets) / sizeof(s_pos_demo_targets[0])));
  }
}
#endif

#if CAN_SERVO_MODE
/* 緑LED: 点灯 = 動かせる(DRIVE、単独モード、ESTOP_WATCH=0)、
 * ゆっくり点滅 = 制御基板の指示で待っている(非常停止・READY) */
static void StatusLed_Update(void)
{
  bool on = !Servo_IsWaiting() || (((HAL_GetTick() / STATUS_LED_BLINK_MS) & 1u) == 0u);
  HAL_GPIO_WritePin(Green_GPIO_Port, Green_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
#endif

static void ErrorLed_Update(void)
{
  static uint32_t last_toggle_tick = 0u;
  uint32_t now = HAL_GetTick();

#if CAN_SERVO_MODE
  if ((Servo_GetModeFlags() & SCP_SF_FAULT) != 0u)
  {
    HAL_GPIO_WritePin(Red_GPIO_Port, Red_Pin, GPIO_PIN_SET); /* 異常で停止中は点灯 */
    return;
  }
#endif
  if (!CanBus_HasError())
  {
    HAL_GPIO_WritePin(Red_GPIO_Port, Red_Pin, GPIO_PIN_RESET);
    return;
  }

  if ((now - last_toggle_tick) >= ERROR_LED_BLINK_INTERVAL_MS)
  {
    last_toggle_tick = now;
    HAL_GPIO_TogglePin(Red_GPIO_Port, Red_Pin);
  }
}

/**
  * @brief  電流センスアンプの出力オフセットが温度ドリフト等で経時変化するのを
  *         追従するため、モータが非通電(Duty=0)の間、定期的にゼロ点を実測値で
  *         再校正する。Dutyがかかっている間は実電流が乗っているので校正しない。
  */
static void CurrentZeroRecal_Update(void)
{
  static uint32_t last_tick = 0u;
  uint32_t now = HAL_GetTick();

  if ((now - last_tick) < CURRENT_ZERO_RECAL_INTERVAL_MS)
  {
    return;
  }
  last_tick = now;

#if CAN_SERVO_MODE
  if (Servo_IsOutputOff())
#elif BRUSHED_TEST_MODE
  if (BrushedMotor_GetEffectiveDuty() == 0)
#else
  if (!BldcMotor_IsRunning())
#endif
  {
    CurrentSensor_ZeroCalibrate();
  }
}

#if BRUSHED_TEST_MODE
/**
  * @brief  エンコーダの累積カウントをENCODER_CAN_SEND_INTERVAL_MSごとにCANで送信する
  */
static void EncoderCan_Update(void)
{
  static uint32_t last_tick = 0u;
  uint32_t now = HAL_GetTick();

  if ((now - last_tick) < ENCODER_CAN_SEND_INTERVAL_MS)
  {
    return;
  }
  last_tick = now;

  CanBus_SendEncoderCount(Encoder_GetTotalCount());
}
#endif

#if 0 /* BLDC動作確認中につき無効化 */
/**
  * @brief  モータ出力を入力電圧の1/2と1/4に交互に切り替える(動作確認用)
  */
static void MotorTest_Update(void)
{
  static uint32_t last_switch_tick = 0u;
  static bool is_half = true; /* true: 1/2出力中, false: 1/4出力中 */
  static bool initialized = false;
  uint32_t now = HAL_GetTick();

  if (!initialized)
  {
    initialized = true;
    last_switch_tick = now;
    BrushedMotor_SetDuty(MOTOR_TEST_DUTY_HALF);
    return;
  }

  if ((now - last_switch_tick) >= MOTOR_TEST_INTERVAL_MS)
  {
    last_switch_tick = now;
    is_half = !is_half;
    BrushedMotor_SetDuty(is_half ? MOTOR_TEST_DUTY_HALF : MOTOR_TEST_DUTY_QUARTER);
  }
}
#endif

#if 0 /* UARTはUartCommのコマンド通信に使うため無効化 */
/**
  * @brief  電流・トルク制御の状態を一定間隔でUART1にテキスト送信する。
  *         CurrentSensorはTIM1周期ごとに割り込みで自動更新されるので、
  *         ここではCurrentSensor_GetData()で最新値を読むだけでよい。
  */
static void CurrentReport_Update(void)
{
  static uint32_t last_tick = 0u;
  static char msg[256]; /* 割り込み送信中も参照され続けるためstaticにする */
  uint32_t now = HAL_GetTick();

  if ((now - last_tick) < CURRENT_REPORT_INTERVAL_MS)
  {
    return;
  }

  /* 前回の送信がまだ完了していなければ今回は送らずスキップする(非ブロッキング送信) */
  if (HAL_UART_GetState(&huart1) != HAL_UART_STATE_READY)
  {
    return;
  }
  last_tick = now;

  const CurrentSensorData_t *d = CurrentSensor_GetData();

  /* newlib-nanoでは%fが使えないため、mA単位の整数に変換して出力する */
  int32_t ma_a = (int32_t)(d->current_a_a * 1000.0f);
  int32_t ma_b = (int32_t)(d->current_b_a * 1000.0f);
  int32_t ma_c = (int32_t)(d->current_c_a * 1000.0f);

  int len = snprintf(msg, sizeof(msg),
                     "IA=%ldmA IB=%ldmA IC=%ldmA | V=%ld,%ld,%ldmV | OFF=%ld,%ld,%ldmV | VDDA=%ldmV seq=%lu valid=%d | "
                     "BLDC state=%lu rpm=%lu step=%lu duty=%u peak=%ldmA faults=%lu ocp=%lu nFAULT=%d ENABLE=%d\r\n",
                     (long)ma_a, (long)ma_b, (long)ma_c,
                     (long)d->voltage_a_mv, (long)d->voltage_b_mv, (long)d->voltage_c_mv,
                     (long)d->offset_a_mv, (long)d->offset_b_mv, (long)d->offset_c_mv,
                     (long)d->vdda_mv, (unsigned long)d->sample_seq, (int)d->is_valid,
                     (unsigned long)BldcMotor_GetState(), (unsigned long)BldcMotor_GetCommandRpm(),
                     (unsigned long)BldcMotor_GetStepIndex(),
                     (unsigned)BldcMotor_GetEffectiveDuty(), (long)BldcMotor_GetPeakCurrentMa(),
                     (unsigned long)BldcMotor_GetFaultCount(),
                     (unsigned long)BldcMotor_GetOvercurrentCount(),
                     (int)HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin),
                     (int)HAL_GPIO_ReadPin(ENABLE_GPIO_Port, ENABLE_Pin));
  HAL_UART_Transmit_IT(&huart1, (uint8_t *)msg, (uint16_t)len);
}
#endif

#if 0 /* BLDC動作確認中につき無効化 */
/**
  * @brief  エンコーダの速度・目標速度・電流・DRV8323のフォルト状態を一定間隔で
  *         UART1にテキスト送信する(速度制御の暴走/急停止の原因切り分け用)。
  *         Encoder_Update()はmainループから別途毎回呼ばれている前提(ここでは呼ばない)。
  *         見るポイント:
  *           - duty=+-1000に張り付いたまま速度が目標から乖離し続ける場合、
  *             エンコーダとモータの回転方向の符号が逆(正帰還)の疑いが強い
  *             (BrushedMotor.cのENCODER_SIGNを反転してみること)。
  *           - nFAULT=1(フォルト中)になった直後にspeedが0に落ちる場合、
  *             DRV8323の過電流保護(OCP)でゲート出力がラッチ停止したのが原因。
  *             ENABLEをOFF→ONし直すまでnFAULTは解除されない。
  */
static void EncoderReport_Update(void)
{
  static uint32_t last_tick = 0u;
  static char msg[160];
  uint32_t now = HAL_GetTick();

  if ((now - last_tick) < ENCODER_REPORT_INTERVAL_MS)
  {
    return;
  }
  if (HAL_UART_GetState(&huart1) != HAL_UART_STATE_READY)
  {
    return;
  }
  last_tick = now;

  const CurrentSensorData_t *cur = CurrentSensor_GetData();
  int32_t ma_a = (int32_t)(cur->current_a_a * 1000.0f);
  int32_t ma_b = (int32_t)(cur->current_b_a * 1000.0f);

  int len = snprintf(msg, sizeof(msg),
                     "ENC mode=%d speed=%ldcps tgt_spd=%ldcps tgt_cur=%dmA duty=%d IA=%ldmA IB=%ldmA valid=%d nFAULT=%d EN=%d\r\n",
                     (int)BrushedMotor_GetMode(),
                     (long)Encoder_GetSpeedCps(),
                     (long)BrushedMotor_GetTargetSpeedCps(),
                     (int)BrushedMotor_GetTargetCurrentMa(),
                     (int)BrushedMotor_GetEffectiveDuty(),
                     (long)ma_a, (long)ma_b, (int)cur->is_valid,
                     (int)(HAL_GPIO_ReadPin(nFAULT_GPIO_Port, nFAULT_Pin) == GPIO_PIN_RESET),
                     (int)HAL_GPIO_ReadPin(ENABLE_GPIO_Port, ENABLE_Pin));
  HAL_UART_Transmit_IT(&huart1, (uint8_t *)msg, (uint16_t)len);
}
#endif
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
#if LED_CHECK_MODE
  /* 診断用: クロック設定(HSE起動)より前にLEDを全点灯させる。
   * これで光らなければ、プログラムが書き込まれていないかハードウェア(VBAT/LED回路)の問題。
   * これは光るがLedCheckのパターンに進まなければ、SystemClock_Config以降で止まっている。 */
  {
    GPIO_InitTypeDef led_init = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    led_init.Pin = Yellow_Pin | Green_Pin | Red_Pin;
    led_init.Mode = GPIO_MODE_OUTPUT_PP;
    led_init.Pull = GPIO_NOPULL;
    led_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &led_init);
    HAL_GPIO_WritePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin, GPIO_PIN_SET);
    for (volatile uint32_t i = 0u; i < 2000000u; i++) { } /* HSI 16MHzで約1秒保持 */
  }
#endif

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_FDCAN1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM8_Init();
  MX_ADC2_Init();
  /* USER CODE BEGIN 2 */
#if CAN_SERVO_MODE
  /* サーボ基板: 設定値(Flash)を読み、その設定でモータ(BLDC/BDC)と電流センサを初期化する。
   * 位置は起動時のエンコーダが基準(BLDCはアライメントが終わった位置を0にする) */
  Encoder_Init();
  ServoParams_Load();
  Servo_Init(); /* モータ非通電のまま電流センサのゼロ点を取る */
  BoardId_Init(); /* 基板番号(ジャンパで決まるPA6の電圧)を読む。CanBus_Init()より前に */
  if (BoardId_GetBoot() == 0u)
  {
    /* 基板番号が決められない: モータを止めたまま赤LEDを速く点滅させ続ける(電源を入れ直すまで) */
    GateDriver_Disable();
    for (;;)
    {
      HAL_GPIO_TogglePin(Red_GPIO_Port, Red_Pin);
      HAL_Delay(50);
    }
  }
  Servo_PlayStartupSound(); /* BDC: スピーカー、BLDC: モータで鳴らす(電源電圧が読めてから) */
  /* 起動表示: モータ非通電のまま全LEDを約1秒点灯させる */
  HAL_GPIO_WritePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);
  HAL_GPIO_WritePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin, GPIO_PIN_RESET);
  CanBus_Init(); /* 基板番号のIDで受信する */
  HAL_GPIO_WritePin(Green_GPIO_Port, Green_Pin, GPIO_PIN_SET); /* マイコン正常動作の表示 */
#elif !LED_CHECK_MODE && !CAN_SERVO_MODE
  /* 電源投入時の位置を歯車(モータ8回転で1回転)の0°とするため、TIM3の初期化直後に
   * エンコーダを開始して基準を取る。以降の起動待ち(約1秒)の間に回されてもカウントは続く */
#if !OPENLOOP_MAX_SPEED_MODE
  Encoder_Init();
  GearPulse_Init();
#endif
  UartComm_Init(); /* PB6=TX/PB7=RXのコマンド通信(Arduino等から操作・状態取得) */
#endif
#if !LED_CHECK_MODE && !CAN_SERVO_MODE && BRUSHED_TEST_MODE
  BrushedMotor_Init(); /* BldcMotorと同じTIM1/GPIOを使うため排他。全相Hi-Zで初期化される */
  CurrentSensor_Init(); /* モータ非通電の状態で呼ぶ */
  HAL_Delay(20); /* 連続サンプリングが最低1回は完了するのを待つ */
  CurrentSensor_ZeroCalibrate();
  /* 起動表示: モータ非通電のまま全LEDを約1秒点灯させる */
  HAL_GPIO_WritePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);
  HAL_GPIO_WritePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin, GPIO_PIN_RESET);
  CanBus_Init(); /* 0x30nでモータ電圧を受信し、0x40nでエンコーダカウントを送信する(n=CAN_BOARD_ID) */
  HAL_GPIO_WritePin(Green_GPIO_Port, Green_Pin, GPIO_PIN_SET); /* マイコン正常動作の表示 */
#elif !LED_CHECK_MODE && !CAN_SERVO_MODE
  BldcMotor_Init(); /* 全相Hi-Zで初期化される */
  CurrentSensor_Init(); /* BLDCの電流制限に使う。モータに電流が流れていない状態
                            (BldcMotor_Init()直後)で呼ぶ */
  HAL_Delay(20); /* 連続サンプリングが最低1回は完了するのを待つ */
  CurrentSensor_ZeroCalibrate(); /* CALピンでのオフセット測定と実機の系統誤差を、
                                     全相Hi-Z時点の実測値で上書き補正する。
                                     モータ非通電が保証されたこの時点でのみ呼べる */
  BldcMotor_SetTorqueLimit(BLDC_TEST_TORQUE_LIMIT_MA);
  BldcMotor_SetTargetRpm(BLDC_TEST_TARGET_RPM);
  BldcMotor_SetVoltagePerSpeed(BLDC_VF_BOOST_DUTY, BLDC_VF_DUTY_PER_KRPM);
  // Buzzer_Init();
  /* 起動表示: モータ非通電のまま全LEDを約1秒点灯させる。
   * リセットが効いたかどうか(起動し直したか)を目で確認できるようにするため */
  HAL_GPIO_WritePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);
  HAL_GPIO_WritePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin, GPIO_PIN_RESET);
#if !BLDC_PHASE_TEST_MODE && SLOW_SINE_TEST_MODE
  BldcMotor_SetTorqueLimit(SLOW_SINE_CURRENT_LIMIT_MA);
  BldcMotor_SetTargetRpm(SLOW_SINE_RPM);
  BldcMotor_SetSineAutoRestart(false);
  BldcMotor_StartSine(); /* エンコーダ不使用。0.4秒引き込み→I/fでゆっくり回す */
#elif !BLDC_PHASE_TEST_MODE && MOTOR_MUSIC_MODE
  BldcMotor_SetTorqueLimit(MOTOR_MUSIC_CURRENT_LIMIT_MA);
#if MOTOR_MUSIC_MODE == 1
  BldcMotor_SetTargetRpm(MOTOR_MUSIC_RPM_MIN);
  BldcMotor_StartSine(); /* エンコーダ不使用。約0.4秒の引き込みの後、目標回転数まで加速する */
#endif
  Melody_SetToneOutput(MotorMusic_Tone);
  Melody_Start();
#elif !BLDC_PHASE_TEST_MODE && OPENLOOP_MAX_SPEED_MODE
  BldcMotor_SetTorqueLimit(OPENLOOP_TORQUE_LIMIT_MA);
  BldcMotor_SetTargetRpm(OPENLOOP_MAX_RPM);
  BldcMotor_SetRampTime(OPENLOOP_RAMP_MS);
  BldcMotor_SetSlowRamp(OPENLOOP_SLOW_FROM_RPM, OPENLOOP_SLOW_RATE);
#if OPENLOOP_SINE
  BldcMotor_SetTorqueLimit(SENSORLESS_CURRENT_LIMIT_MA);
  BldcMotor_SetTargetRpm(SENSORLESS_RPM);
  BldcMotor_SetSineAutoRestart(true);
  BldcMotor_StartSine(); /* エンコーダ不使用。I/fで起動→シャント電流のセンサレスFOC */
#else
  BldcMotor_Start(OPENLOOP_DUTY_CAP); /* エンコーダを使わないオープンループ(6ステップ) */
#endif
#elif !BLDC_PHASE_TEST_MODE && POSITION_CTRL_MODE
  BldcMotor_SetTorqueLimit(POS_TORQUE_LIMIT_MA);
  PositionCtrl_Start(); /* アライメント(約1.6秒)→0°で保持 */
#if POSITION_CTRL_MODE == 2
  PositionCtrl_StartTeach(); /* アライメント後は力を抜いて、手で回されるのを待つ */
#elif POSITION_CTRL_MODE == 3
  PositionCtrl_StartFlywheel();
#endif
#elif !BLDC_PHASE_TEST_MODE && ENCODER_MAX_SPEED_MODE
  BldcMotor_SetTorqueLimit(ENCODER_MAX_TORQUE_LIMIT_MA);
  BldcMotor_SetTargetRpm(ENCODER_MAX_RPM);
  BldcMotor_StartSpeedControl(ENCODER_MAX_DUTY_CAP); /* アライメント(約1.6秒)→エンコーダ転流で加速 */
#elif !BLDC_PHASE_TEST_MODE && HAPTIC_KNOB_MODE
  BldcMotor_SetTorqueLimit(HAPTIC_TORQUE_LIMIT_MA);
  HapticKnob_Start();
#elif !BLDC_PHASE_TEST_MODE && BLDC_SPEED_CONTROL_MODE && BLDC_AUTO_START
  BldcMotor_StartSpeedControl(BLDC_SPEED_DUTY_CAP);
#elif !BLDC_PHASE_TEST_MODE && BLDC_AUTO_START
  BldcMotor_Start(BLDC_TEST_RUN_DUTY);
#endif
  CanBus_Init(); /* Bus-Off等のエラー表示用。CanBus_Update()はBrushedMotorを操作するため呼ばない */
  HAL_GPIO_WritePin(Green_GPIO_Port, Green_Pin, GPIO_PIN_SET); /* マイコン正常動作の表示 */
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
#if CAN_SERVO_MODE
    CanBus_Update(); /* 指令・設定値の受信と状態の送信 */
    Servo_Update(); /* 1ms周期の制御とBLDCの転流 */
    CurrentSensor_UpdateVbus(); /* 電源電圧(PB2)の取り込み */
    ErrorLed_Update(); /* 赤LED: 点灯 = 異常で停止中、点滅 = CANのエラー(直ると消える) */
    StatusLed_Update(); /* 緑LED: 点灯 = 動かせる、ゆっくり点滅 = 非常停止・READYで待っている */
    BoardId_UpdateLed(); /* 黄LED: 基板番号の回数だけ点滅 */
    Buzzer_Update(); /* スピーカーの音を止める時刻の管理 */
    CurrentZeroRecal_Update(); /* 出力していない間、電流センスのゼロ点を補正する */
#elif LED_CHECK_MODE
    LedCheck_Update();
#else
    // LED_Update(); /* CAN通信確認中につき無効化 */
    // MotorTest_Update();
#if BLDC_PHASE_TEST_MODE
    PhaseTest_Update();
#endif
#if BRUSHED_TEST_MODE
    Encoder_Update(); /* 送信直前に最新のカウントへ更新する */
    CanBus_Update(); /* 受信した0x30nの電圧・方向をBrushedMotorに適用する */
    BrushedMotor_Update();
    EncoderCan_Update();
#else
    HapticKnob_Update(); /* 位置からトルク指令を計算する(BldcMotor_Update()の直前に呼ぶ) */
    PositionCtrl_Update(); /* 同上(位置制御) */
#if (POSITION_CTRL_MODE == 1) && !OPENLOOP_MAX_SPEED_MODE && !CAN_SERVO_MODE
    PosDemo_Update();
#endif
    BldcMotor_Update(); /* 転流タイミングを逃さないよう毎ループ呼ぶ(2000rpmで約0.71ms間隔) */
#endif
    // Buzzer_Update();
#if MOTOR_MUSIC_MODE
    Melody_Update(); /* 音符の切り替え(モータで鳴らす) */
#endif
    CurrentSensor_UpdateVbus(); /* 電源電圧(PB2)の取り込み */
    UartComm_Update(); /* UARTコマンドの受信処理と状態/イベントの送信 */
#if !OPENLOOP_MAX_SPEED_MODE
    Encoder_Update(); /* オーバーフローを取りこぼさないよう毎ループ呼ぶ */
    GearPulse_Update(); /* 歯車が1回転でPB0をHIGH、半回転でLOWにする */
#endif
    // EncoderReport_Update();
    ErrorLed_Update();
    CurrentZeroRecal_Update(); /* 電流センスのゼロ点ドリフトを継続的に補正(BLDC停止中のみ) */
    // CanBus_Update();      /* BrushedMotorを操作するためBLDC動作確認中は無効 */
    // BrushedMotor_Update();
#endif
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
#if LED_CHECK_MODE
    /* 診断用: Error_Handlerに入ったことが分かるよう全LEDを高速点滅させる
     * (割り込み禁止中でHAL_Delayは使えないため空ループで待つ) */
    HAL_GPIO_TogglePin(GPIOC, Yellow_Pin | Green_Pin | Red_Pin);
    for (volatile uint32_t i = 0u; i < 300000u; i++) { }
#endif
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
