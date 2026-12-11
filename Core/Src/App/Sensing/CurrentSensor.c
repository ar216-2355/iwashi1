/* Flashが64KBに収まらないため小さくする(-O0より速くもなる) */
#pragma GCC optimize ("Os")
#include "App/Sensing/CurrentSensor.h"
#include "App/MotorCtrl/GateDriver.h"
#include "main.h"
#include "adc.h"
#include <math.h>

/*
 * PWM(TIM1)の更新イベントに同期してSOA/SOB/SOCをスキャン変換する。
 *
 * 6ステップ駆動のPWM相は、ハイサイドON区間ではシャントに電流が流れず
 * (ハイサイドFET経由でVMから直接供給されるため)、ハイサイドOFF区間
 * (同期整流でローサイドがONになる区間)でだけ正確な相電流が読める。
 * ADCの外部トリガーはTIM1_TRGO(CubeMX側でADC1のExternalTrigConvを設定済み)。
 * 注意: CubeMXの設定ではTRGO=更新イベント(CNT=0)だが、PWMモード1では
 * CNT=0はハイサイドがONになる瞬間であり、OFF区間ではない。BLDC駆動時は
 * BldcMotor_Init()がTRGOをTIM1 CH4(OC4REF)に切り替え、ローサイドON区間の
 * 中央でサンプリングするようにしている。
 *
 * HAL_ADC_IRQHandler()の実装上、外部トリガー使用時はシーケンス完了(EOS)後も
 * 割り込みが無効化されないため、HAL_ADC_Start_IT()を一度呼んでおけば、
 * 以降はTIM1の周期ごとに自動的に3チャンネル分のスキャン変換とコールバックが
 * 繰り返される(DMA不要)。
 */

#define ADC_VDDA_DEFAULT_MV 3300.0f
#define ADC_FULL_SCALE      4095.0f

/* センサ出力に抵抗成分があっても、直前に読んだチャンネルの電圧に引きずられない
 * よう長めにする。CubeMXの再生成でデフォルト値に戻るため起動時に上書きする。
 * また、EOCごとの割り込み処理(HAL_ADC_IRQHandler×2+コールバック、-O0で数us)が
 * 次の変換完了までに終わらないとオーバーランで値を取りこぼす。92.5サイクル
 * (1変換約2.5us)では実機で毎回取りこぼしていたため、247.5サイクル(約6.1us、
 * 3ch計約18us)に延ばした。サンプリングはローサイドON区間の中央で行うので収まる。 */
#define ADC_SAMPLING_TIME ADC_SAMPLETIME_247CYCLES_5
/* VREFINTは4us以上のサンプリング時間が必要 */
#define ADC_SAMPLING_TIME_VREFINT ADC_SAMPLETIME_247CYCLES_5

/* I = (V - Voffset) / (Gain * Rshunt)。単位をmVで扱うためmV/Aに換算 */
#define CURRENT_SCALE_MV_PER_A (CURRENT_SENSE_GAIN_V_PER_V * CURRENT_SENSE_SHUNT_OHM * 1000.0f)

/* 相ごとのゲイン補正係数(換算後の電流に掛ける)。CSAのゲインは3相共通だが、実機では
 * A相だけ約1.7倍大きく読んでいた。相テスト(静止ロータで各通電パターンを保持)で
 * 「High相とLow相のローサイドには同じ電流が逆向きに流れる」ことを利用し、Hi-Z相の
 * 読みからオフセットを除いたうえで6パターンの|High|=|Low|が揃うよう最小二乗で推定した
 * (補正後の不一致は2%以内)。基準はB/C相の幾何平均。A相のシャント抵抗の値・実装
 * (ケルビン接続/はんだ)がB/C相と異なる疑いがあるので、基板を変えたら測り直すこと。 */
#define CURRENT_GAIN_CORR_A 0.581f
#define CURRENT_GAIN_CORR_B 0.989f
#define CURRENT_GAIN_CORR_C 1.011f

/* 起動時のワンショット測定(VDDA/オフセット)がTIM1のトリガーを待つ上限時間 */
#define CALIBRATION_TIMEOUT_MS 200u
/* 起動時のVDDA測定: この範囲に入り、続けて測った2回の差がVDDA_STABLE_MV以内になったら採用 */
#define VDDA_MIN_MV     3100.0f
#define VDDA_MAX_MV     3500.0f
#define VDDA_STABLE_MV  10.0f
#define VDDA_SETTLE_MS  500u

/* DRV8323がフォルト等でCSA出力を駆動できていないと、SOxピンは外部から
 * 駆動されなくなりADCレンジの端(0付近やフルスケール付近)に張り付く。
 * 正常な電流値ならこの範囲には収まらないはずなので、無効なサンプルとして弾く。 */
#define ADC_VALID_RAW_MIN (ADC_FULL_SCALE * 0.03f)
#define ADC_VALID_RAW_MAX (ADC_FULL_SCALE * 0.97f)

/* 電源電圧(VM)の監視。PB2(ADC2_IN12)に150kΩ/10kΩで1/16に分圧して入っている。
 * ADC2はソフトウェアトリガの単発変換にし、mainループのCurrentSensor_UpdateVbus()で
 * 変換完了を見て値を取り込み、次の変換を始める(ブロッキングしない)。
 * 分圧抵抗のインピーダンス(約9.4kΩ)が高いので、サンプリング時間は最長にする */
#define VBUS_DIVIDER_RATIO  16.0f   /* (150k+10k)/10k */
/* 実機補正: テスタで25.62Vのとき、公称の1/16で換算すると26.16Vと読んだ(約2%高い。
 * 抵抗の許容差とVDDA実測の誤差の範囲)。ノイズは上下対称で平均と中央値は一致していた。
 * 基板を変えたら測り直すこと */
#define VBUS_GAIN_CORR      0.9793f
#define VBUS_FILTER_ALPHA   0.005f  /* 変換1回ごとの平滑化。PWMのスイッチングノイズ(±数V)を均す */
static volatile float s_vbus_mv = 0.0f;
/* 基板番号の電圧(PA6 = ADC2_IN3)。電源電圧と交互に変換する。3.3Vからの分圧なのでVDDAに対する比で持つ */
#define BOARDID_FILTER_ALPHA 0.05f
static volatile float s_boardid_ratio = -1.0f; /* まだ測っていなければ負 */
static uint32_t s_adc2_channel = 12u;           /* 今変換しているチャンネル(12 = PB2、3 = PA6) */

typedef enum
{
  SCAN_MODE_IDLE = 0,
  SCAN_MODE_VREFINT_ONCE,
  SCAN_MODE_OFFSET_ONCE,
  SCAN_MODE_NORMAL,
} ScanMode_t;

static CurrentSensorData_t s_data = { 0 };
static float s_vdda_mv = ADC_VDDA_DEFAULT_MV;
static float s_offset_a_mv = ADC_VDDA_DEFAULT_MV / 2.0f;
static float s_offset_b_mv = ADC_VDDA_DEFAULT_MV / 2.0f;
static float s_offset_c_mv = ADC_VDDA_DEFAULT_MV / 2.0f;
static uint32_t s_cal_status = 0u;
static bool s_calibration_timeout = false;

static volatile ScanMode_t s_scan_mode = SCAN_MODE_IDLE;
static volatile uint8_t s_scan_index = 0u;
static volatile uint32_t s_raw[3] = { 0u, 0u, 0u };
static volatile bool s_one_shot_done = false;

static void SetChannelSamplingTime(uint32_t channel, uint32_t rank, uint32_t sampling_time)
{
  ADC_ChannelConfTypeDef cfg = { 0 };
  cfg.Channel = channel;
  cfg.Rank = rank;
  cfg.SamplingTime = sampling_time;
  cfg.SingleDiff = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  cfg.Offset = 0u;
  (void)HAL_ADC_ConfigChannel(&hadc1, &cfg);
}

/* TIM1のトリガーを1回分(3チャンネルのスキャンが1巡するまで)待つブロッキング処理。
 * 起動時のVDDA/オフセット測定でのみ使う */
static bool RunOneShotScan(ScanMode_t mode)
{
  s_scan_mode = mode;
  s_scan_index = 0u;
  s_one_shot_done = false;

  if (HAL_ADC_Start_IT(&hadc1) != HAL_OK)
  {
    s_scan_mode = SCAN_MODE_IDLE;
    return false;
  }

  uint32_t start = HAL_GetTick();
  while (!s_one_shot_done && ((HAL_GetTick() - start) < CALIBRATION_TIMEOUT_MS))
  {
    /* TIM1の次の更新イベント(周期は既に高速)を待つだけなので空ループでよい */
  }

  (void)HAL_ADC_Stop_IT(&hadc1);
  s_scan_mode = SCAN_MODE_IDLE;
  return s_one_shot_done;
}

void CurrentSensor_Init(void)
{
  s_calibration_timeout = false;
  s_cal_status = (uint32_t)HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

  /* CubeMXの再生成でサンプリング時間がデフォルトに戻るため明示的に設定し直す */
  SetChannelSamplingTime(ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLING_TIME);
  SetChannelSamplingTime(ADC_CHANNEL_2, ADC_REGULAR_RANK_2, ADC_SAMPLING_TIME);
  SetChannelSamplingTime(ADC_CHANNEL_3, ADC_REGULAR_RANK_3, ADC_SAMPLING_TIME);

  /* Rank1を一時的にVREFINTに差し替えてVDDAを実測する。
   * VREFINTの内部基準回路はADCで使い始めてから安定するまで時間がかかるため、
   * 最初の1回は捨てて(ウォームアップ)、2回目の値を採用する。 */
  SetChannelSamplingTime(ADC_CHANNEL_VREFINT, ADC_REGULAR_RANK_1, ADC_SAMPLING_TIME_VREFINT);
  (void)RunOneShotScan(SCAN_MODE_VREFINT_ONCE); /* ウォームアップ(結果は破棄) */
  /* 電源投入直後は3.3Vがまだ上がりきっていないことがある。そのときのVDDAを覚えると
   * 電源電圧と電流をずっと低く(例: 14.6Vを11.8V)読み続けるので、VDDAが範囲内に入り、
   * 続けて測った値がほぼ同じになるまで(最長VDDA_SETTLE_MS)測り直す */
  {
    float prev = 0.0f;
    bool ok = false;
    uint32_t t0 = HAL_GetTick();
    while (!ok && ((HAL_GetTick() - t0) < VDDA_SETTLE_MS))
    {
      if (!RunOneShotScan(SCAN_MODE_VREFINT_ONCE))
      {
        break;
      }
      float v = (float)__LL_ADC_CALC_VREFANALOG_VOLTAGE(s_raw[0], LL_ADC_RESOLUTION_12B);
      ok = (v >= VDDA_MIN_MV) && (v <= VDDA_MAX_MV) && (fabsf(v - prev) <= VDDA_STABLE_MV);
      prev = v;
      if (!ok)
      {
        HAL_Delay(2);
      }
    }
    if (ok)
    {
      s_vdda_mv = prev;
    }
    else
    {
      s_calibration_timeout = true; /* VDDAは既定値(3.3V)のまま */
    }
  }
  /* Rank1をSOAに戻す */
  SetChannelSamplingTime(ADC_CHANNEL_1, ADC_REGULAR_RANK_1, ADC_SAMPLING_TIME);

  /* CALをHighにして電流センスアンプの入力を内部短絡し、そのときの出力を
     ゼロ電流点(オフセット)として記録する。測定に失敗した場合は既定値のまま */
  GateDriver_SetCalibrationMode(true);
  HAL_Delay(10); /* アンプ出力が安定するまでの猶予 */

  if (RunOneShotScan(SCAN_MODE_OFFSET_ONCE))
  {
    s_offset_a_mv = ((float)s_raw[0] * s_vdda_mv) / ADC_FULL_SCALE;
    s_offset_b_mv = ((float)s_raw[1] * s_vdda_mv) / ADC_FULL_SCALE;
    s_offset_c_mv = ((float)s_raw[2] * s_vdda_mv) / ADC_FULL_SCALE;
  }
  else
  {
    s_calibration_timeout = true;
  }

  GateDriver_SetCalibrationMode(false);

  /* 以降はTIM1の周期ごとに自動でスキャン変換される連続サンプリングモードに入る */
  s_scan_mode = SCAN_MODE_NORMAL;
  s_scan_index = 0u;
  (void)HAL_ADC_Start_IT(&hadc1);

  /* 電源電圧: PB2をアナログ入力にする(CubeMXの設定はGPIO入力のままなのでここで上書き) */
  GPIOB->MODER |= (3u << (2u * 2u));
  ADC_ChannelConfTypeDef cfg = { 0 };
  cfg.Rank = ADC_REGULAR_RANK_1;
  cfg.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  cfg.SingleDiff = ADC_SINGLE_ENDED;
  cfg.OffsetNumber = ADC_OFFSET_NONE;
  /* 基板番号(PA6)のサンプリング時間を設定してから、電源電圧(PB2)を1番目にする。
   * 以降はCurrentSensor_UpdateVbus()が変換のたびにチャンネルを入れ替える */
  cfg.Channel = ADC_CHANNEL_3;
  (void)HAL_ADC_ConfigChannel(&hadc2, &cfg);
  cfg.Channel = ADC_CHANNEL_12;
  (void)HAL_ADC_ConfigChannel(&hadc2, &cfg);
  s_adc2_channel = 12u;
  (void)HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
  (void)HAL_ADC_Start(&hadc2); /* 有効化して最初の変換を開始 */
}

void CurrentSensor_UpdateVbus(void)
{
  if ((ADC2->CR & ADC_CR_ADSTART) != 0u)
  {
    return; /* 変換中(単発変換なので終わるとADSTARTは自動で0になる) */
  }
  /* EOCは見ない(デバッガがDRを読むと消えて、ここで止まってしまうため) */
  uint32_t raw = ADC2->DR;
  if (s_adc2_channel == 12u)
  {
    float mv = ((float)raw * s_vdda_mv * (VBUS_DIVIDER_RATIO * VBUS_GAIN_CORR)) / ADC_FULL_SCALE;
    float prev = s_vbus_mv;
    s_vbus_mv = (prev <= 0.0f) ? mv : (prev + (VBUS_FILTER_ALPHA * (mv - prev)));
    s_adc2_channel = 3u;
  }
  else
  {
    float ratio = (float)raw / ADC_FULL_SCALE;
    float prev = s_boardid_ratio;
    s_boardid_ratio = (prev < 0.0f) ? ratio : (prev + (BOARDID_FILTER_ALPHA * (ratio - prev)));
    s_adc2_channel = 12u;
  }
  /* 次に変換するチャンネル(変換していない間だけSQR1を書き換えられる) */
  MODIFY_REG(ADC2->SQR1, ADC_SQR1_SQ1, s_adc2_channel << ADC_SQR1_SQ1_Pos);
  ADC2->CR |= ADC_CR_ADSTART;
}

float CurrentSensor_GetVbusMv(void)
{
  return s_vbus_mv;
}

float CurrentSensor_GetBoardIdRatio(void)
{
  return s_boardid_ratio;
}

const CurrentSensorData_t *CurrentSensor_GetData(void)
{
  return &s_data;
}

uint32_t CurrentSensor_GetCalibrationStatus(void)
{
  return s_cal_status;
}

bool CurrentSensor_DidCalibrationTimeout(void)
{
  return s_calibration_timeout;
}

void CurrentSensor_ZeroCalibrate(void)
{
  if (!s_data.is_valid)
  {
    return; /* 無効サンプルではゼロ点を上書きしない */
  }
  s_offset_a_mv = s_data.voltage_a_mv;
  s_offset_b_mv = s_data.voltage_b_mv;
  s_offset_c_mv = s_data.voltage_c_mv;
}

/**
  * @brief  ADC変換完了コールバック(EOCのたびに呼ばれる、割り込みコンテキスト)
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1)
  {
    return;
  }
  if (s_scan_mode == SCAN_MODE_IDLE)
  {
    return;
  }

  /* EOCの回数だけで何チャンネル目かを数えると、割り込みの遅れで変換結果を1つでも
   * 取りこぼした(オーバーラン)瞬間からs_rawとSOA/SOB/SOCの対応が恒久的にずれる。
   * 実機ではこれで3相の値が入れ替わり、Duty2%で±14Aという異常値や、起動時の
   * VDDA(2.4V)・オフセットの誤測定が起きていた。そこでシーケンス最後の変換で
   * 立つEOSフラグ(HALはコールバック後にクリアする)を見て毎回先頭に揃え直し、
   * 途中で取りこぼしがあった巡は丸ごと捨てる。 */
  bool end_of_sequence = (__HAL_ADC_GET_FLAG(hadc, ADC_FLAG_EOS) != 0u);
  uint32_t value = HAL_ADC_GetValue(hadc);

  if (!end_of_sequence)
  {
    if (s_scan_index < 2u)
    {
      s_raw[s_scan_index] = value;
    }
    s_scan_index++;
    return; /* まだ1巡(3チャンネル)揃っていない */
  }

  bool complete = (s_scan_index == 2u);
  s_scan_index = 0u;
  if (!complete)
  {
    return; /* この巡で取りこぼしがあったため使わない */
  }
  s_raw[2] = value;

  if (s_scan_mode == SCAN_MODE_NORMAL)
  {
    /* DRV8323がフォルト等でCSA出力を駆動できていない場合、SOxはADCレンジの
     * 端に張り付く(浮いたピンが放電されて0V付近になるなど)。そのまま電流に
     * 換算すると意味のない大きな値になるため、範囲外のサンプルは無効として弾く。 */
    bool valid = true;
    for (uint8_t i = 0u; i < 3u; i++)
    {
      if ((s_raw[i] < (uint32_t)ADC_VALID_RAW_MIN) || (s_raw[i] > (uint32_t)ADC_VALID_RAW_MAX))
      {
        valid = false;
        break;
      }
    }

    s_data.is_valid = valid;

    if (valid)
    {
      float va = ((float)s_raw[0] * s_vdda_mv) / ADC_FULL_SCALE;
      float vb = ((float)s_raw[1] * s_vdda_mv) / ADC_FULL_SCALE;
      float vc = ((float)s_raw[2] * s_vdda_mv) / ADC_FULL_SCALE;

      s_data.voltage_a_mv = va;
      s_data.voltage_b_mv = vb;
      s_data.voltage_c_mv = vc;
      s_data.offset_a_mv = s_offset_a_mv;
      s_data.offset_b_mv = s_offset_b_mv;
      s_data.offset_c_mv = s_offset_c_mv;
      s_data.vdda_mv = s_vdda_mv;
      s_data.current_a_a = ((va - s_offset_a_mv) / CURRENT_SCALE_MV_PER_A) * CURRENT_GAIN_CORR_A;
      s_data.current_b_a = ((vb - s_offset_b_mv) / CURRENT_SCALE_MV_PER_A) * CURRENT_GAIN_CORR_B;
      s_data.current_c_a = ((vc - s_offset_c_mv) / CURRENT_SCALE_MV_PER_A) * CURRENT_GAIN_CORR_C;
    }
    /* 無効サンプルは電流・電圧を更新しない(直前の有効値を保持する)。
       is_validの変化とsample_seqの更新自体は毎回行い、呼び出し側が
       「新しいサンプルが来たが無効だった」ことを検知できるようにする */
    s_data.sample_seq++;
  }
  else
  {
    /* SCAN_MODE_VREFINT_ONCE / SCAN_MODE_OFFSET_ONCE: 生値はs_rawのまま、
       呼び出し元(RunOneShotScan)が読み取って使う */
    s_one_shot_done = true;
  }
}

/**
  * @brief  ADCエラー発生時のコールバック(オーバーラン等、割り込みコンテキスト)。
  *         TIM1の周期に対してADC変換が間に合わない等でオーバーランが起きると、
  *         s_scan_indexとSOA/SOB/SOCの対応がずれ、無関係なチャンネルの値を
  *         別チャンネルの電流として読んでしまう(実機でDuty=0(無通電)のはずなのに
  *         数A相当のスパイクが散発したのはこれが原因の可能性が高い)。
  *         エラーを検知したら次の巡目の先頭からスキャンし直す。
  */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1)
  {
    return;
  }
  s_scan_index = 0u;
}
