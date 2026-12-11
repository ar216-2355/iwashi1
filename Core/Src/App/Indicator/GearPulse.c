/* Flashが64KBに収まらないため小さくする */
#pragma GCC optimize ("Os")
#include "App/Indicator/GearPulse.h"
#include "App/Sensing/Encoder.h"
#include "main.h"

/*
 * モータ8回転で1回転する歯車の角度を、エンコーダの累積カウントから求めてPB0に出す。
 *   歯車の角度   0°〜180°: HIGH
 *              180°〜360°: LOW
 * 正転では「1回転(360°=0°)を越えた瞬間にHIGH、半回転(180°)を越えた瞬間にLOW」になる。
 * 起動直後は0°にいるが、まだ1回転していないので最初の1回転を終えるまではLOWのままにする。
 *
 * エンコーダ1回転 = 400カウント(100PPR×4逓倍)、エンコーダ1回転でモータ2回転なので
 * モータ1回転 = 200カウント(BldcMotor.cで実測済み)、歯車1回転 = 200×8 = 1600カウント。
 * 整数でちょうど割り切れるので、何回転してもずれは溜まらない。
 *
 * 判定はmainループでのポーリングなので、境界を越えてからPB0が変わるまでに最大で
 * mainループ1周分の遅れがある(2400rpmでも1カウント=歯車0.225°の進みに125usかかる)。
 */
#define ENCODER_COUNTS_PER_MOTOR_REV 200
#define MOTOR_REVS_PER_GEAR_REV      8
#define COUNTS_PER_GEAR_REV          (ENCODER_COUNTS_PER_MOTOR_REV * MOTOR_REVS_PER_GEAR_REV)
#define COUNTS_PER_HALF_GEAR_REV     (COUNTS_PER_GEAR_REV / 2)
/* モータ正転(BldcMotor.cのs_stepsを進める向き)でカウントが増えるなら1。
 * BldcMotor.cのENCODER_SIGNと合わせること */
#define ENCODER_SIGN                 1

static int32_t s_origin_count = 0;   /* 歯車0°のエンコーダカウント */
static int32_t s_position = 0;       /* 歯車0°からの位置[カウント](符号付き) */
static bool    s_completed_rev = false; /* 1回転以上回ったか */
static bool    s_output_high = false;

/* 負の数でも切り捨て方向(-∞側)に丸める整数除算 */
static int32_t FloorDiv(int32_t a, int32_t b)
{
  int32_t q = a / b;
  if (((a % b) != 0) && ((a < 0) != (b < 0)))
  {
    q--;
  }
  return q;
}

static void WriteOutput(bool high)
{
  s_output_high = high;
  HAL_GPIO_WritePin(GEAR_PULSE_GPIO_Port, GEAR_PULSE_Pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void GearPulse_Init(void)
{
  Encoder_Update();
  s_origin_count = Encoder_GetTotalCount();
  s_position = 0;
  s_completed_rev = false;
  WriteOutput(false);
}

void GearPulse_Update(void)
{
  Encoder_Update(); /* 境界を越えた瞬間を逃さないよう最新のカウントで判定する */
  s_position = ENCODER_SIGN * (Encoder_GetTotalCount() - s_origin_count);

  if (!s_completed_rev && ((s_position >= COUNTS_PER_GEAR_REV) || (s_position <= -COUNTS_PER_GEAR_REV)))
  {
    s_completed_rev = true;
  }

  /* 半回転ごとの区間番号が偶数なら0°〜180°(HIGH)、奇数なら180°〜360°(LOW) */
  bool high = s_completed_rev && ((FloorDiv(s_position, COUNTS_PER_HALF_GEAR_REV) % 2) == 0);
  if (high != s_output_high)
  {
    WriteOutput(high);
  }
}

uint32_t GearPulse_GetAngleX10(void)
{
  int32_t in_rev = s_position - (FloorDiv(s_position, COUNTS_PER_GEAR_REV) * COUNTS_PER_GEAR_REV);
  return (uint32_t)((in_rev * 3600) / COUNTS_PER_GEAR_REV);
}

int32_t GearPulse_GetRevolutions(void)
{
  return FloorDiv(s_position, COUNTS_PER_GEAR_REV);
}
