#include "App/MotorCtrl/BrushedMotor.h"
#include "App/MotorCtrl/GateDriver.h"
#include "App/Sensing/CurrentSensor.h"
#include "App/Sensing/Encoder.h"
#include "main.h"
#include "tim.h"
#include <stdbool.h>
#include <stdlib.h>

/*
 * DRV8323は3x PWM Mode(MODE=47kΩ to AGND)で使用している。
 * このモードでのINLx/INHxの意味は「独立ハイ/ローサイド制御」ではない点に注意:
 *   INLx=0        : INHxの値によらず常にHi-Z
 *   INLx=1,INHx=0 : Low (ローサイドON)
 *   INLx=1,INHx=1 : High(ハイサイドON、実体はINHxのPWMに追従)
 * つまりPWM駆動したい相はINLxを常時Highに固定し、Hi-Zにしたい相はINLxを常時Lowにする。
 * (DRV8320/DRV8323データシート SLVSDJ3, Table 8-3参照)
 */

/* トルク制御(電流フィードバック)のパラメータ。値は経験的なものなので、
 * 実機の応答を見ながら調整すること。 */
#define TORQUE_DUTY_STEP           5   /* invalidサンプル時のフォールバック減衰幅 */
/* PID制御のゲイン。誤差[mA]を入力、Duty[0-TORQUE_DUTY_CAP]を出力とする単位系。
 * 評価周期はPWM周期(TIM1のUpdateイベント)に同期しており一定だが、正確なdt[秒]は
 * 折り込んでいない。つまりKi/Kdは物理的な積分/微分ゲインそのものではなく、
 * 「1サンプルあたりのゲイン」として実機で調整するパラメータ。
 * Kd=0から始めているのは、電流measured値のノイズ(EMAフィルタ後でも残る変動)を
 * そのまま増幅してしまいやすいため。必要になったら小さい値から試すこと。 */
#define TORQUE_PID_KP 0.4f
#define TORQUE_PID_KI 0.002f
#define TORQUE_PID_KD 0.0f
/* アンチワインドアップ用の積分項クランプ */
#define TORQUE_PID_INTEGRAL_MAX ((float)TORQUE_DUTY_CAP * 2.0f)
/* Duty=BRUSHED_DUTY_MAX(=100%)にするとPWM駆動相が常時Highに固定され、ローサイドが
 * ONになる瞬間(同期整流区間)が消滅する。電流センシングはこの区間でのサンプリングを
 * 前提にしているため、100%張り付きは電流測定そのものを破綻させる(実機ログで
 * duty=995〜1000付近でIA/IBが数千〜1万mA超の異常値・invalidを頻発したのはこれが原因)。
 * 常に同期整流区間を残すため、トルク制御でのDuty上限はBRUSHED_DUTY_MAXより低くする。 */
#define TORQUE_DUTY_CAP            900
/* 電流測定1サンプルのノイズで大きく暴れないよう簡易移動平均(EMA)を掛ける。
 * shift=2は直近サンプルを1/4の重みで反映する(≒直近4サンプルの移動平均相当)。 */
#define TORQUE_CURRENT_FILTER_SHIFT 2
/* ADCスキャンの同期ズレ等で、無関係なチャンネルの値を読んでしまうゴーストスパイクが
 * 稀に発生する(実機ログでDuty=0(無通電)のはずの状態で数千mA超の値が散発した)。
 * フィルタ済み値からこれ以上急激に乖離したサンプルはスパイクとみなし、
 * フィルタの更新にもDuty調整にも使わず1サンプル分無視する。 */
#define TORQUE_CURRENT_SPIKE_THRESHOLD_MA 3000

/* 速度制御(エンコーダフィードバック)のパラメータ。こちらも経験的な値。
 * EncoderのENCODER_SPEED_CALC_INTERVAL_MSと同じ間隔で評価する。 */
#define SPEED_UPDATE_INTERVAL_MS 20u  /* 速度フィードバックを評価する間隔 */
#define SPEED_DUTY_STEP          3    /* 1回の評価で増減させるDuty幅 */
#define SPEED_DEADBAND_CPS       10   /* 誤差がこの範囲内ならDutyを変更しない */
/* エンコーダのカウント符号と、モータ正転(Duty>0)の回転方向の符号が一致している
 * とは限らない(配線依存)。速度制御が収束せずどんどん加速する場合は、実際には
 * 符号が逆で正のフィードバックになっている可能性が高いので、これを-1にすること。
 * 実機ログ(target=256cps固定でdutyが21→951まで単調増加し続け、speedは0→-30550cps
 * まで逆方向に発散)でこの正帰還が確認されたため、-1に反転済み。 */
#define ENCODER_SIGN (-1)

/* 直前に出力していた回転方向。0=停止/コースト、+1=正転、-1=逆転 */
static int8_t s_last_direction = 0;
static int16_t s_effective_duty = 0; /* 現在出力しているDuty(符号付き) */

static BrushedMode_t s_mode = BRUSHED_MODE_DUTY;
static int16_t s_target_current_ma = 0;
static uint32_t s_last_checked_sample_seq = 0u;
static int32_t s_filtered_current_ma = 0; /* トルク制御の電流フィードバック用EMAフィルタ */
static float s_torque_integral = 0.0f;    /* トルクPIDの積分項 */
static int32_t s_torque_prev_error_ma = 0; /* トルクPIDの微分項用(前回誤差) */
static int32_t s_target_speed_cps = 0;
static uint32_t s_last_speed_update_tick = 0u;

static void SetChannelDuty(uint32_t channel, uint32_t ccr)
{
  __HAL_TIM_SET_COMPARE(&htim1, channel, ccr);
}

/* 全相をHi-Zにする(INLxを全てLowにする) */
static void AllFetsOff(void)
{
  SetChannelDuty(TIM_CHANNEL_3, 0); /* INHA */
  SetChannelDuty(TIM_CHANNEL_2, 0); /* INHB */
  HAL_GPIO_WritePin(INLA_GPIO_Port, INLA_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(INLB_GPIO_Port, INLB_Pin, GPIO_PIN_RESET);
}

/* Duty出力の共通処理(方向反転の安全処理・CCR計算・INLx制御)。
 * BrushedMotor_SetDuty()とフィードバック制御(BrushedMotor_Update())の両方から使う。
 * duty==0(コースト)は呼び出し側でBrushedMotor_Coast()を使うこと。 */
static void ApplyDuty(int16_t duty)
{
  if (duty > BRUSHED_DUTY_MAX)
  {
    duty = BRUSHED_DUTY_MAX;
  }
  else if (duty < -BRUSHED_DUTY_MAX)
  {
    duty = -BRUSHED_DUTY_MAX;
  }

  if (duty == 0)
  {
    AllFetsOff();
    s_last_direction = 0;
    s_effective_duty = 0;
    return;
  }

  int8_t direction = (duty > 0) ? 1 : -1;

  /* 回転方向が反転する場合、一度両相をHi-Zにしてから新方向を出力する
     (DRV8323内部の同期整流動作が完全に止まるまでの猶予を見る)。
     この関数はmainループのコンテキストからのみ呼ぶこと(HAL_Delay()を含むため、
     割り込みの中で呼ぶとSysTickが進められずデッドロックする)。 */
  if ((s_last_direction != 0) && (s_last_direction != direction))
  {
    AllFetsOff();
    HAL_Delay(1);
  }
  s_last_direction = direction;

  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);
  uint32_t abs_duty = (direction > 0) ? (uint32_t)duty : (uint32_t)(-duty);
  uint32_t ccr = (abs_duty * (period + 1u)) / BRUSHED_DUTY_MAX;

  if (direction > 0)
  {
    /* 正転: A相(INHA)をPWM駆動(INLA=1固定)、B相はLow固定(INLB=1,INHB=0)で電流帰還路にする */
    SetChannelDuty(TIM_CHANNEL_2, 0);
    HAL_GPIO_WritePin(INLB_GPIO_Port, INLB_Pin, GPIO_PIN_SET);
    SetChannelDuty(TIM_CHANNEL_3, ccr);
    HAL_GPIO_WritePin(INLA_GPIO_Port, INLA_Pin, GPIO_PIN_SET);
  }
  else
  {
    /* 逆転: B相(INHB)をPWM駆動(INLB=1固定)、A相はLow固定(INLA=1,INHA=0) */
    SetChannelDuty(TIM_CHANNEL_3, 0);
    HAL_GPIO_WritePin(INLA_GPIO_Port, INLA_Pin, GPIO_PIN_SET);
    SetChannelDuty(TIM_CHANNEL_2, ccr);
    HAL_GPIO_WritePin(INLB_GPIO_Port, INLB_Pin, GPIO_PIN_SET);
  }

  s_effective_duty = duty;
}

void BrushedMotor_Init(void)
{
  /* C相(INHC/INLC)は未使用のため常時Hi-Zに固定(INLC=0) */
  SetChannelDuty(TIM_CHANNEL_1, 0);
  HAL_GPIO_WritePin(INLC_GPIO_Port, INLC_Pin, GPIO_PIN_RESET);

  AllFetsOff();
  s_last_direction = 0;
  s_effective_duty = 0;
  s_mode = BRUSHED_MODE_DUTY;

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

  GateDriver_Init();
  GateDriver_Enable();
}

void BrushedMotor_SetDuty(int16_t duty)
{
  s_mode = BRUSHED_MODE_DUTY;

  if (duty == 0)
  {
    BrushedMotor_Coast();
    return;
  }

  ApplyDuty(duty);
}

void BrushedMotor_Brake(void)
{
  s_mode = BRUSHED_MODE_DUTY;

  /* 両相ともLow固定(INLx=1,INHx=0)にして、両ローサイドONでモータ端子を短絡する */
  SetChannelDuty(TIM_CHANNEL_3, 0);
  SetChannelDuty(TIM_CHANNEL_2, 0);
  HAL_GPIO_WritePin(INLA_GPIO_Port, INLA_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(INLB_GPIO_Port, INLB_Pin, GPIO_PIN_SET);
  s_last_direction = 0;
  s_effective_duty = 0;
}

void BrushedMotor_Coast(void)
{
  s_mode = BRUSHED_MODE_DUTY;
  AllFetsOff();
  s_last_direction = 0;
  s_effective_duty = 0;
}

void BrushedMotor_SetTorque(int16_t target_current_ma)
{
  if (s_mode != BRUSHED_MODE_TORQUE)
  {
    /* 別モードから遷移した直後は前回値を引きずらない */
    s_filtered_current_ma = 0;
    s_torque_integral = 0.0f;
    s_torque_prev_error_ma = 0;
  }
  s_mode = BRUSHED_MODE_TORQUE;
  s_target_current_ma = target_current_ma;
}

void BrushedMotor_SetSpeed(int32_t target_speed_cps)
{
  s_mode = BRUSHED_MODE_SPEED;
  s_target_speed_cps = target_speed_cps;
}

int16_t BrushedMotor_GetEffectiveDuty(void)
{
  return s_effective_duty;
}

int32_t BrushedMotor_GetTargetSpeedCps(void)
{
  return s_target_speed_cps;
}

int16_t BrushedMotor_GetTargetCurrentMa(void)
{
  return s_target_current_ma;
}

BrushedMode_t BrushedMotor_GetMode(void)
{
  return s_mode;
}

static void UpdateTorqueMode(void)
{
  const CurrentSensorData_t *cur = CurrentSensor_GetData();
  if (cur->sample_seq == s_last_checked_sample_seq)
  {
    return; /* 新しいサンプルがまだ来ていない */
  }
  s_last_checked_sample_seq = cur->sample_seq;

  int8_t target_direction = (s_target_current_ma >= 0) ? 1 : -1;
  int32_t target_abs_ma = (target_direction > 0) ? s_target_current_ma : -s_target_current_ma;
  int32_t abs_duty = (s_effective_duty >= 0) ? s_effective_duty : -s_effective_duty;

  if (!cur->is_valid)
  {
    /* invalid(ADCレンジ端に張り付き)はDuty=100%付近(同期整流区間が消える)で
     * 発生しやすい。「測れないほど攻めている」ことの表れなので、前回Dutyを
     * 維持するのではなく安全側に下げる(でないとノイズで一時的にDutyが
     * 上がった直後にinvalidが続き、そのまま高Dutyに張り付いてしまう)。 */
    abs_duty -= TORQUE_DUTY_STEP;
  }
  else
  {
    /* 常時ローサイドONに固定している側の相(正転ならB相、逆転ならA相、=電流帰還路)の
     * 電流を実効トルク電流として使う。この相はPWMのON/OFFに関わらずローサイドFETが
     * 常にONなので、Dutyの値によらず常に正確な瞬時電流が読める。
     * 逆にPWM駆動している相は、ハイサイドONの間(≒ローサイドOFFの間)はシャントに
     * 電流が流れず、ローサイドがONになる短いOFF区間でしか正しく読めない。Dutyが
     * 100%に近づくほどこのOFF区間が短くなりサンプリングタイミングが安定しなくなる。
     * (実機ログでPWM駆動相の電流だけが数百mA〜数千mAで激しく暴れ、Dutyが
     * BRUSHED_DUTY_MAXに張り付いたまま目標電流に収束しなかったため、この相を
     * 使うように修正した) */
    float measured_a = (target_direction > 0) ? cur->current_b_a : cur->current_a_a;
    int32_t measured_abs_ma = (int32_t)((measured_a < 0.0f ? -measured_a : measured_a) * 1000.0f);

    int32_t diff = measured_abs_ma - s_filtered_current_ma;
    if ((diff > TORQUE_CURRENT_SPIKE_THRESHOLD_MA) || (diff < -TORQUE_CURRENT_SPIKE_THRESHOLD_MA))
    {
      /* ゴーストスパイクとみなし、このサンプルは無視して現在のDutyを維持する */
      return;
    }

    /* 単発サンプルのノイズで大きく振られないよう簡易移動平均(EMA)を掛ける */
    s_filtered_current_ma += (measured_abs_ma - s_filtered_current_ma) >> TORQUE_CURRENT_FILTER_SHIFT;

    int32_t error = target_abs_ma - s_filtered_current_ma;

    float p_term = TORQUE_PID_KP * (float)error;
    float d_term = TORQUE_PID_KD * (float)(error - s_torque_prev_error_ma);
    s_torque_prev_error_ma = error;

    /* アンチワインドアップ: 出力が上下限で飽和し、かつ誤差がさらにその方向へ
     * 積分を進めるものであれば、積分を止める(でないと出力が振り切れたまま
     * 積分項だけが際限なく蓄積し、誤差が反転しても出力が戻ってくるまでに
     * 大きく遅れる=オーバーシュートの原因になる) */
    float output_before_integral = p_term + d_term + (TORQUE_PID_KI * s_torque_integral);
    bool would_saturate_high = (output_before_integral >= (float)TORQUE_DUTY_CAP) && (error > 0);
    bool would_saturate_low = (output_before_integral <= 0.0f) && (error < 0);
    if (!would_saturate_high && !would_saturate_low)
    {
      s_torque_integral += (float)error;
      if (s_torque_integral > TORQUE_PID_INTEGRAL_MAX)
      {
        s_torque_integral = TORQUE_PID_INTEGRAL_MAX;
      }
      else if (s_torque_integral < -TORQUE_PID_INTEGRAL_MAX)
      {
        s_torque_integral = -TORQUE_PID_INTEGRAL_MAX;
      }
    }

    float output = p_term + d_term + (TORQUE_PID_KI * s_torque_integral);
    if (output < 0.0f)
    {
      output = 0.0f;
    }
    else if (output > (float)TORQUE_DUTY_CAP)
    {
      output = (float)TORQUE_DUTY_CAP;
    }
    abs_duty = (int32_t)output;
  }

  if (abs_duty < 0)
  {
    abs_duty = 0;
  }
  else if (abs_duty > TORQUE_DUTY_CAP)
  {
    abs_duty = TORQUE_DUTY_CAP;
  }

  if (abs_duty == 0)
  {
    AllFetsOff();
    s_last_direction = 0;
    s_effective_duty = 0;
  }
  else
  {
    ApplyDuty((int16_t)(target_direction * abs_duty));
  }
}

static void UpdateSpeedMode(void)
{
  uint32_t now = HAL_GetTick();
  if ((now - s_last_speed_update_tick) < SPEED_UPDATE_INTERVAL_MS)
  {
    return;
  }
  s_last_speed_update_tick = now;

  int32_t measured_cps = ENCODER_SIGN * Encoder_GetSpeedCps();
  int32_t error = s_target_speed_cps - measured_cps;

  int32_t duty = s_effective_duty;
  if (error > SPEED_DEADBAND_CPS)
  {
    duty += SPEED_DUTY_STEP;
  }
  else if (error < -SPEED_DEADBAND_CPS)
  {
    duty -= SPEED_DUTY_STEP;
  }

  if (duty > BRUSHED_DUTY_MAX)
  {
    duty = BRUSHED_DUTY_MAX;
  }
  else if (duty < -BRUSHED_DUTY_MAX)
  {
    duty = -BRUSHED_DUTY_MAX;
  }

  if (duty == 0)
  {
    AllFetsOff();
    s_last_direction = 0;
    s_effective_duty = 0;
  }
  else
  {
    ApplyDuty((int16_t)duty);
  }
}

void BrushedMotor_Update(void)
{
  if (s_mode == BRUSHED_MODE_TORQUE)
  {
    UpdateTorqueMode();
  }
  else if (s_mode == BRUSHED_MODE_SPEED)
  {
    UpdateSpeedMode();
  }
}
