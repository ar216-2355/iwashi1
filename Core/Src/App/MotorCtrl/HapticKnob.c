/* このMCU(STM32G474CB)はデュアルバンク設定で、0x08000000から連続して使えるのは64KBまで。
 * Debugビルド(-O0)では全体が64KBを超えるため、時間に厳しくないこのファイルもサイズ最適化する */
#pragma GCC optimize ("Os")
#include "App/MotorCtrl/HapticKnob.h"
#include "App/MotorCtrl/BldcMotor.h"
#include <math.h>

#define COUNTS_PER_REV          200.0f /* モータ軸1回転のエンコーダカウント(BldcMotor.cと同じ) */

/* トルク制御のDuty上限(トルク指令+逆起電力補償の合計)。手で回す速さ(〜数百rpm)の
 * 逆起電力補償に足りる値にしておく。トルク自体はHAPTIC_TORQUE_MAXで別に制限する */
#define HAPTIC_DUTY_CAP         200u
#define HAPTIC_TORQUE_MAX       100.0f  /* 全モード合計のトルク指令の上限[Duty] */

#define DEFAULT_MODE            HAPTIC_MODE_DETENT
#define DEFAULT_DETENTS         20u    /* 1回転20クリック(18°ごと、10カウントごと) */
#define DEFAULT_STRENGTH        70u    /* Duty 7%(停止時 約4.2A→電流上限で約4A、約38mNm) */
#define DEFAULT_RANGE           11u    /* LIMITモードで0〜10の11段 */

/* クリックの谷から、トルクが最大(strength)に達するまでの距離[カウント]。
 * 小さいほど谷で硬く「カチッ」と止まるが、小さすぎると谷で細かく振動(ジー音)する。
 * 6カウント = 約11°。クリック間隔の1/4より大きい場合は1/4にする */
#define DETENT_RAMP_COUNTS      6.0f

/* 端ストップの硬さ[Duty/カウント]。1カウント(1.8°)押し込むごとにこれだけ押し返す */
#define WALL_STIFFNESS          8.0f
/* バネ: 中心からこの角度[カウント]離れた所で強さ(strength)に達し、それ以上は一定 */
#define SPRING_FULL_COUNTS      25.0f  /* 45° */
/* 粘性[Duty/rpm]。クリックの谷でつまみが振動(往復)し続けるのを抑える。
 * 回転数の推定が10ms周期と遅いので、大きくしすぎると逆に振動する */
#define DAMPING                 0.03f

static bool         s_active = false;
static HapticMode_t s_mode = DEFAULT_MODE;
static uint32_t     s_detents = DEFAULT_DETENTS;
static uint32_t     s_strength = DEFAULT_STRENGTH;
static uint32_t     s_range = DEFAULT_RANGE;
static int32_t      s_position = 0;
static float        s_torque = 0.0f;

static const char *const s_mode_names[HAPTIC_MODE_COUNT] = { "FREE", "DETENT", "LIMIT", "SPRING" };

static float DetentPitch(void)
{
  return COUNTS_PER_REV / (float)s_detents;
}

static float Clamp(float x, float limit)
{
  return (x > limit) ? limit : ((x < -limit) ? -limit : x);
}

/* クリック: 谷(クリック位置)に向かって引き込むトルク。
 *   谷から DETENT_RAMP_COUNTS までで急に最大(strength)まで立ち上がり、
 *   山(谷と谷の中間)の手前までは最大のまま回すのに抵抗し、
 *   山を越えた瞬間に向きが反転して次の谷へ引き込む。
 * サイン波だとトルクの変化がなだらかで(特にクリック間隔が広いと)ぼやけた感触になるため、
 * 谷での硬さと山での反転(この瞬間が「カチッ」)をはっきりさせている */
static float DetentTorque(float pos)
{
  float pitch = DetentPitch();
  float x = pos - (floorf((pos / pitch) + 0.5f) * pitch); /* 最寄りの谷からのずれ(-pitch/2〜+pitch/2) */
  float ramp = (DETENT_RAMP_COUNTS < (pitch / 4.0f)) ? DETENT_RAMP_COUNTS : (pitch / 4.0f);
  float level = fabsf(x) / ramp;
  if (level > 1.0f)
  {
    level = 1.0f;
  }
  return (x > 0.0f) ? (-(float)s_strength * level) : ((float)s_strength * level);
}

static float CalcTorque(float pos, float rpm)
{
  float torque = 0.0f;

  switch (s_mode)
  {
    case HAPTIC_MODE_DETENT:
      torque = DetentTorque(pos);
      break;

    case HAPTIC_MODE_LIMIT:
    {
      float hi = (float)(s_range - 1u) * DetentPitch();
      if (pos < 0.0f)
      {
        torque = WALL_STIFFNESS * (0.0f - pos);
      }
      else if (pos > hi)
      {
        torque = WALL_STIFFNESS * (hi - pos);
      }
      else
      {
        torque = DetentTorque(pos);
      }
      break;
    }

    case HAPTIC_MODE_SPRING:
      torque = Clamp(-(float)s_strength * (pos / SPRING_FULL_COUNTS), (float)s_strength);
      break;

    case HAPTIC_MODE_FREE:
    default:
      return 0.0f; /* 粘性も掛けず、完全に空転させる */
  }

  torque -= DAMPING * rpm;
  return Clamp(torque, HAPTIC_TORQUE_MAX);
}

void HapticKnob_Start(void)
{
  s_position = 0;
  s_torque = 0.0f;
  BldcMotor_StartTorqueControl(HAPTIC_DUTY_CAP);
  s_active = true;
}

void HapticKnob_Stop(void)
{
  s_active = false;
  s_torque = 0.0f;
  BldcMotor_Stop();
}

void HapticKnob_Update(void)
{
  if (!s_active)
  {
    return;
  }
  if (!BldcMotor_IsRunning())
  {
    /* 保護(過電流・nFAULT)で止まった、またはUARTのSTOP等で止められた */
    s_active = false;
    s_torque = 0.0f;
    return;
  }
  if (!BldcMotor_IsTorqueReady())
  {
    return; /* アライメント中 */
  }

  s_position = BldcMotor_GetTorquePosition();
  s_torque = CalcTorque((float)s_position, BldcMotor_GetMeasuredRpm());
  BldcMotor_SetTorqueCommand(s_torque);
}

bool HapticKnob_IsActive(void)
{
  return s_active;
}

void HapticKnob_SetMode(HapticMode_t mode)
{
  if ((uint32_t)mode < (uint32_t)HAPTIC_MODE_COUNT)
  {
    s_mode = mode;
  }
}

HapticMode_t HapticKnob_GetMode(void)
{
  return s_mode;
}

const char *HapticKnob_GetModeName(HapticMode_t mode)
{
  return ((uint32_t)mode < (uint32_t)HAPTIC_MODE_COUNT) ? s_mode_names[mode] : "?";
}

bool HapticKnob_SetDetents(uint32_t detents)
{
  if ((detents < HAPTIC_DETENTS_MIN) || (detents > HAPTIC_DETENTS_MAX))
  {
    return false;
  }
  s_detents = detents;
  return true;
}

uint32_t HapticKnob_GetDetents(void)
{
  return s_detents;
}

bool HapticKnob_SetStrength(uint32_t strength)
{
  if (strength > HAPTIC_STRENGTH_MAX)
  {
    return false;
  }
  s_strength = strength;
  return true;
}

uint32_t HapticKnob_GetStrength(void)
{
  return s_strength;
}

bool HapticKnob_SetRange(uint32_t range)
{
  if ((range < HAPTIC_RANGE_MIN) || (range > HAPTIC_RANGE_MAX))
  {
    return false;
  }
  s_range = range;
  return true;
}

uint32_t HapticKnob_GetRange(void)
{
  return s_range;
}

int32_t HapticKnob_GetPosition(void)
{
  return s_position;
}

int32_t HapticKnob_GetDetentIndex(void)
{
  int32_t index = (int32_t)floorf(((float)s_position / DetentPitch()) + 0.5f);
  if (s_mode == HAPTIC_MODE_LIMIT)
  {
    if (index < 0)
    {
      index = 0;
    }
    else if (index > (int32_t)(s_range - 1u))
    {
      index = (int32_t)(s_range - 1u);
    }
  }
  return index;
}

int32_t HapticKnob_GetTorqueX10(void)
{
  return (int32_t)(s_torque * 10.0f);
}
