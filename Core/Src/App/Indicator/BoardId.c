/* 時間に厳しくないのでサイズ最適化する */
#pragma GCC optimize ("Os")
#include "App/Indicator/BoardId.h"
#include "App/Sensing/CurrentSensor.h"
#include "main.h"
#include <math.h>
#include <stdbool.h>

#define R_TOP_KOHM      10.0f  /* R31 */
/* ジャンパのbitごとの抵抗[kΩ]。bit0 = JP5(R30) … bit3 = JP2(R27) */
static const float s_r_kohm[4] = { 10.0f, 20.0f, 39.0f, 82.0f };

/* 一番近い番号との差が、二番目に近い番号との差のこれ倍より小さければ、その番号とみなす。
 * 抵抗の誤差で電圧は理論値から数%ずれる(実測: JP5だけで0.5125、理論0.500)ので、
 * 差の絶対値ではなく「どちらに近いか」で決める。ちょうど中間などはっきりしないときだけ読めない扱い */
#define MATCH_MARGIN    0.85f
#define BOOT_SETTLE_MS  50u    /* C37(0.1µF)の充電(τ≦1ms)と平滑化を待つ時間 */

#define BLINK_ON_MS     133u
#define BLINK_OFF_MS    167u
#define BLINK_PAUSE_MS  800u   /* 点滅の組と組の間 */
#define ERROR_BLINK_MS  40u    /* 読めないとき */

enum { PH_ON = 0, PH_GAP, PH_PAUSE, PH_ERROR };

static uint8_t  s_boot_id = 0u;
static uint8_t  s_phase = PH_PAUSE;
static uint8_t  s_count = 0u;   /* 今の組で点滅させる回数 */
static uint8_t  s_done = 0u;    /* 今の組で点滅し終えた回数 */
static bool     s_led = false;
static uint32_t s_tick = 0u;

uint8_t BoardId_ReadNow(void)
{
  float ratio = CurrentSensor_GetBoardIdRatio();
  if (ratio < 0.0f)
  {
    return 0u;
  }
  float best_err = 2.0f;
  float second_err = 2.0f;
  uint8_t best = 0u;
  for (uint8_t code = 0u; code < 16u; code++)
  {
    float g = 0.0f; /* 盛ったジャンパの抵抗の並列のコンダクタンス[1/kΩ] */
    for (uint8_t b = 0u; b < 4u; b++)
    {
      if ((code & (1u << b)) != 0u)
      {
        g += 1.0f / s_r_kohm[b];
      }
    }
    float expected = 1.0f / (1.0f + (R_TOP_KOHM * g)); /* 3V3 に対する比 */
    float err = fabsf(ratio - expected);
    if (err < best_err)
    {
      second_err = best_err;
      best_err = err;
      best = (uint8_t)(code + 1u);
    }
    else if (err < second_err)
    {
      second_err = err;
    }
  }
  return (best_err < (MATCH_MARGIN * second_err)) ? best : 0u;
}

void BoardId_Init(void)
{
  uint32_t t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < BOOT_SETTLE_MS)
  {
    CurrentSensor_UpdateVbus(); /* 電源電圧とPA6を交互に変換する */
  }
  s_boot_id = BoardId_ReadNow();
}

uint8_t BoardId_GetBoot(void)
{
  return s_boot_id;
}

void BoardId_UpdateLed(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - s_tick;
  switch (s_phase)
  {
    case PH_ON:
      if (elapsed >= BLINK_ON_MS)
      {
        s_tick = now;
        s_led = false;
        s_done++;
        s_phase = (s_done >= s_count) ? PH_PAUSE : PH_GAP;
      }
      break;
    case PH_GAP:
      if (elapsed >= BLINK_OFF_MS)
      {
        s_tick = now;
        s_led = true;
        s_phase = PH_ON;
      }
      break;
    default: /* PH_PAUSE / PH_ERROR: 待ってから次の組の回数を決める(組の途中では変えない) */
      if (elapsed >= ((s_phase == PH_PAUSE) ? BLINK_PAUSE_MS : ERROR_BLINK_MS))
      {
        s_tick = now;
#if BOARDID_LED_LIVE
        s_count = BoardId_ReadNow();
#else
        s_count = s_boot_id;
#endif
        s_done = 0u;
        if (s_count == 0u)
        {
          s_led = (s_phase == PH_ERROR) ? !s_led : true; /* 読めない: 速い点滅 */
          s_phase = PH_ERROR;
        }
        else
        {
          s_led = true;
          s_phase = PH_ON;
        }
      }
      break;
  }
  HAL_GPIO_WritePin(Yellow_GPIO_Port, Yellow_Pin, s_led ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
