#include "App/Indicator/Buzzer.h"
#include "main.h"
#include "tim.h"

/* TIM8のタイマークロック[Hz]。
 * SystemClock_Config(): HSE(16MHz)/4*85/2 = 170MHz(SYSCLK), APB2CLKDivider=DIV1
 * のためAPB2プリスケーラ=1となり、TIM8(APB2上)のクロックはPCLK2=170MHzと等しい。
 * クロック設定を変更した場合はこの値も要修正。
 */
#define TIM8_CLOCK_HZ 170000000UL

#define BUZZER_MIN_FREQ_HZ 20UL    /* 可聴下限の目安 */
#define BUZZER_MAX_FREQ_HZ 20000UL /* 可聴上限の目安 */

static uint32_t s_beep_end_tick = 0u;
static uint8_t  s_beep_active = 0u;

void Buzzer_Init(void)
{
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, 0);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
}

void Buzzer_SetTone(uint32_t freq_hz)
{
  if ((freq_hz < BUZZER_MIN_FREQ_HZ) || (freq_hz > BUZZER_MAX_FREQ_HZ))
  {
    /* 範囲外(0を含む)は無音にする。周期は変更しない */
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, 0);
    return;
  }

  /* total_ticks = (PSC+1)*(ARR+1)。ARRは16bitに収める必要があるのでPSCで調整する */
  uint32_t total_ticks = TIM8_CLOCK_HZ / freq_hz;
  uint32_t prescaler = (total_ticks / 65536u) + 1u;
  uint32_t period = total_ticks / prescaler;
  if (period == 0u)
  {
    period = 1u;
  }

  __HAL_TIM_SET_PRESCALER(&htim8, prescaler - 1u);
  __HAL_TIM_SET_AUTORELOAD(&htim8, period - 1u);
  /* プリスケーラ/周期の変更を即座に反映させる(次のUpdateEventまで待たない) */
  HAL_TIM_GenerateEvent(&htim8, TIM_EVENTSOURCE_UPDATE);
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, period / 2u); /* Duty50%の方形波 */
}

void Buzzer_Beep(uint32_t freq_hz, uint32_t duration_ms)
{
  Buzzer_SetTone(freq_hz);
  s_beep_end_tick = HAL_GetTick() + duration_ms;
  s_beep_active = 1u;
}

void Buzzer_Update(void)
{
  if ((s_beep_active != 0u) && (HAL_GetTick() >= s_beep_end_tick))
  {
    Buzzer_SetTone(0u);
    s_beep_active = 0u;
  }
}
