/* Flashが64KBに収まらないため小さくする */
#pragma GCC optimize ("Os")
#include "App/Sensing/Encoder.h"
#include "main.h"
#include "tim.h"

#define ENCODER_SPEED_CALC_INTERVAL_MS 20u /* 速度を再計算する間隔 */

static uint16_t s_last_raw_count = 0u;
static int32_t s_total_count = 0;

static uint32_t s_last_speed_calc_tick = 0u;
static int32_t s_last_speed_calc_count = 0;
static int32_t s_speed_cps = 0;

void Encoder_Init(void)
{
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  s_last_raw_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  s_total_count = 0;
  s_last_speed_calc_tick = HAL_GetTick();
  s_last_speed_calc_count = 0;
  s_speed_cps = 0;
}

void Encoder_Update(void)
{
  uint16_t raw = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  /* 16bitカウンタのラップアラウンドを跨いだ差分も正しく計算できる */
  int16_t delta = (int16_t)(raw - s_last_raw_count);
  s_total_count += delta;
  s_last_raw_count = raw;

  uint32_t now = HAL_GetTick();
  uint32_t elapsed = now - s_last_speed_calc_tick;
  if (elapsed >= ENCODER_SPEED_CALC_INTERVAL_MS)
  {
    int32_t count_delta = s_total_count - s_last_speed_calc_count;
    /* counts/sec = count_delta * 1000 / elapsed[ms] */
    s_speed_cps = (int32_t)(((int64_t)count_delta * 1000) / (int64_t)elapsed);
    s_last_speed_calc_count = s_total_count;
    s_last_speed_calc_tick = now;
  }
}

int32_t Encoder_GetTotalCount(void)
{
  return s_total_count;
}

bool Encoder_IsCountingUp(void)
{
  return (__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim3) == 0);
}

int32_t Encoder_GetSpeedCps(void)
{
  return s_speed_cps;
}
