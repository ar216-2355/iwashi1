/* このMCU(STM32G474CB)はデュアルバンク設定で、0x08000000から連続して使えるのは64KBまで。
 * Debugビルド(-O0)では全体が64KBを超えるため、時間に厳しくないこのファイルもサイズ最適化する */
#pragma GCC optimize ("Os")
#include "App/Comm/UartComm.h"
#include "App/Indicator/GearPulse.h"
#include "App/MotorCtrl/BldcMotor.h"
#include "App/MotorCtrl/HapticKnob.h"
#include "App/MotorCtrl/PositionCtrl.h"
#include "App/Sensing/CurrentSensor.h"
#include "main.h"
#include "usart.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define UART_COMM_DUTY_CAP     600u /* START時の速度PIのDuty上限(main.cのBLDC_SPEED_DUTY_CAPと同じ) */
#define UART_COMM_RPM_MIN      10L
#define UART_COMM_RPM_MAX      5000L
#define UART_COMM_STREAM_MIN_MS 20u
#define UART_COMM_LINE_MAX     64u   /* 受信1行の最大文字数(改行を除く) */
#define UART_COMM_RX_BUF_SIZE  128u  /* 2のべき乗 */
#define UART_COMM_TX_BUF_SIZE  1024u /* 2のべき乗 */

/* 受信: 割り込みで1バイトずつリングバッファへ入れ、mainループで行に組み立てる */
static uint8_t s_rx_byte;
static volatile uint8_t s_rx_buf[UART_COMM_RX_BUF_SIZE];
static volatile uint16_t s_rx_head = 0u; /* 割り込みだけが進める */
static uint16_t s_rx_tail = 0u;          /* mainループだけが進める */
static char s_line[UART_COMM_LINE_MAX + 1u];
static uint16_t s_line_len = 0u;
static bool s_line_overflow = false;
static bool s_line_garbage = false;    /* ノイズ(印字できない文字や受信エラー)が混ざった行 */
static volatile bool s_rx_error = false;

/* 送信: mainループだけが書き込み/読み出しするリングバッファ。
 * 割り込み送信中の部分(s_tx_inflight)は完了するまでtailを進めない */
static char s_tx_buf[UART_COMM_TX_BUF_SIZE];
static uint16_t s_tx_head = 0u;
static uint16_t s_tx_tail = 0u;
static uint16_t s_tx_inflight = 0u;

static uint32_t s_stream_ms = 0u;
static uint32_t s_last_stream_tick = 0u;
static int32_t s_last_gear_rev = 0;
static uint32_t s_last_speed_faults = 0u;
static uint32_t s_last_nfaults = 0u;
static uint32_t s_last_ocp = 0u;
static uint32_t s_last_desync = 0u;
static int32_t s_last_knob_index = 0;
static bool s_knob_index_valid = false;

static void StartReceive(void)
{
  (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }
  uint16_t next = (uint16_t)((s_rx_head + 1u) & (UART_COMM_RX_BUF_SIZE - 1u));
  if (next != s_rx_tail) /* 満杯なら捨てる */
  {
    s_rx_buf[s_rx_head] = s_rx_byte;
    s_rx_head = next;
  }
  StartReceive();
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  /* オーバーラン等で受信が中断されるので再開する(相手のリセット時のノイズなど) */
  if (huart->Instance == USART1)
  {
    s_rx_error = true;
    StartReceive();
  }
}

/* 送信バッファに入れる。入りきらない行は丸ごと捨てる(途中で切れた行を送らない) */
static void SendRaw(const char *s, uint16_t len)
{
  uint16_t used = (uint16_t)((s_tx_head - s_tx_tail) & (UART_COMM_TX_BUF_SIZE - 1u));
  if ((uint16_t)(UART_COMM_TX_BUF_SIZE - 1u - used) < len)
  {
    return;
  }
  for (uint16_t i = 0u; i < len; i++)
  {
    s_tx_buf[s_tx_head] = s[i];
    s_tx_head = (uint16_t)((s_tx_head + 1u) & (UART_COMM_TX_BUF_SIZE - 1u));
  }
}

static void SendLine(const char *fmt, ...)
{
  char line[160];
  va_list args;
  va_start(args, fmt);
  int len = vsnprintf(line, sizeof(line) - 2u, fmt, args);
  va_end(args);
  if (len < 0)
  {
    return;
  }
  if (len > (int)(sizeof(line) - 3u))
  {
    len = (int)(sizeof(line) - 3u);
  }
  line[len++] = '\r';
  line[len++] = '\n';
  SendRaw(line, (uint16_t)len);
}

static void PumpTx(void)
{
  if (huart1.gState != HAL_UART_STATE_READY) /* 送信中 */
  {
    return;
  }
  /* 前回の割り込み送信が終わったので、その分を解放する */
  s_tx_tail = (uint16_t)((s_tx_tail + s_tx_inflight) & (UART_COMM_TX_BUF_SIZE - 1u));
  s_tx_inflight = 0u;
  if (s_tx_tail == s_tx_head)
  {
    return;
  }
  /* リングの末尾で折り返す場合は、まず末尾までを送る */
  uint16_t len = (s_tx_head > s_tx_tail) ? (uint16_t)(s_tx_head - s_tx_tail)
                                         : (uint16_t)(UART_COMM_TX_BUF_SIZE - s_tx_tail);
  if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)&s_tx_buf[s_tx_tail], len) == HAL_OK)
  {
    s_tx_inflight = len;
  }
}

/* newlib-nanoでは%fが使えないため、0.1単位の整数を「123.4」の形にする */
static void FormatX10(char *buf, size_t size, int32_t x10)
{
  const char *sign = (x10 < 0) ? "-" : "";
  int32_t a = (x10 < 0) ? -x10 : x10;
  (void)snprintf(buf, size, "%s%ld.%ld", sign, (long)(a / 10), (long)(a % 10));
}

static void SendStatus(void)
{
  char rpm[16];
  char deg[16];
  FormatX10(rpm, sizeof(rpm), BldcMotor_GetMeasuredRpmX10());
  FormatX10(deg, sizeof(deg), (int32_t)GearPulse_GetAngleX10());
  uint32_t faults = BldcMotor_GetSpeedFaultCount() + BldcMotor_GetFaultCount() + BldcMotor_GetOvercurrentCount()
                  + BldcMotor_GetOpenLoopFaultCount();
  SendLine("STAT t=%lu run=%d st=%lu tgt=%lu rpm=%s rev=%ld deg=%s pb0=%d duty=%u ipk=%ld flt=%lu vbus=%ld",
           (unsigned long)HAL_GetTick(), (int)BldcMotor_IsRunning(), (unsigned long)BldcMotor_GetState(),
           (unsigned long)BldcMotor_GetCommandRpm(), rpm, (long)GearPulse_GetRevolutions(), deg,
           (int)(HAL_GPIO_ReadPin(GEAR_PULSE_GPIO_Port, GEAR_PULSE_Pin) == GPIO_PIN_SET),
           (unsigned)BldcMotor_GetEffectiveDuty(), (long)BldcMotor_GetPeakCurrentMa(), (unsigned long)faults,
           (long)CurrentSensor_GetVbusMv());
}

static void SendKnobStatus(void)
{
  char trq[16];
  FormatX10(trq, sizeof(trq), HapticKnob_GetTorqueX10());
  SendLine("OK KNOB act=%d ready=%d mode=%s det=%lu str=%lu range=%lu pos=%ld idx=%ld trq=%s",
           (int)HapticKnob_IsActive(), (int)BldcMotor_IsTorqueReady(),
           HapticKnob_GetModeName(HapticKnob_GetMode()),
           (unsigned long)HapticKnob_GetDetents(), (unsigned long)HapticKnob_GetStrength(),
           (unsigned long)HapticKnob_GetRange(), (long)HapticKnob_GetPosition(),
           (long)HapticKnob_GetDetentIndex(), trq);
}

/* KNOB [OFF|FREE|DETENT|LIMIT|SPRING] */
static void HandleKnob(const char *arg)
{
  if ((arg == NULL) || (*arg == '\0'))
  {
    SendKnobStatus();
    return;
  }
  if (strcmp(arg, "OFF") == 0)
  {
    HapticKnob_Stop();
    SendLine("OK KNOB OFF");
    return;
  }
  for (uint32_t m = 0u; m < (uint32_t)HAPTIC_MODE_COUNT; m++)
  {
    if (strcmp(arg, HapticKnob_GetModeName((HapticMode_t)m)) == 0)
    {
      HapticKnob_SetMode((HapticMode_t)m);
      if (!HapticKnob_IsActive())
      {
        HapticKnob_Start(); /* 速度制御で回転中なら、アライメントからやり直してトルク制御に切り替える */
        s_knob_index_valid = false;
      }
      SendLine("OK KNOB %s", HapticKnob_GetModeName((HapticMode_t)m));
      return;
    }
  }
  SendLine("ERR ARG");
}

/* "RPM 1440" の引数部分を整数として読む。数字以外が混ざっていればfalse */
static bool ParseArg(const char *arg, long *value)
{
  if ((arg == NULL) || (*arg == '\0'))
  {
    return false;
  }
  char *end;
  *value = strtol(arg, &end, 10);
  while (*end == ' ')
  {
    end++;
  }
  return (*end == '\0');
}

static void HandleLine(char *line)
{
  /* 前後の空白を除いて大文字にそろえる */
  while (*line == ' ')
  {
    line++;
  }
  size_t len = strlen(line);
  while ((len > 0u) && (line[len - 1u] == ' '))
  {
    line[--len] = '\0';
  }
  if (len == 0u)
  {
    return;
  }
  for (size_t i = 0u; i < len; i++)
  {
    line[i] = (char)toupper((unsigned char)line[i]);
  }

  char *arg = strchr(line, ' ');
  if (arg != NULL)
  {
    *arg++ = '\0';
    while (*arg == ' ')
    {
      arg++;
    }
  }
  long value = 0;

  if (strcmp(line, "PING") == 0)
  {
    SendLine("OK PONG");
  }
  else if (strcmp(line, "START") == 0)
  {
    if (BldcMotor_IsRunning())
    {
      SendLine("OK RUNNING");
    }
    else
    {
      BldcMotor_StartSpeedControl(UART_COMM_DUTY_CAP);
      SendLine("OK START");
    }
  }
  else if (strcmp(line, "STOP") == 0)
  {
    BldcMotor_Stop();
    SendLine("OK STOP");
  }
  else if (strcmp(line, "RPM") == 0)
  {
    if (!ParseArg(arg, &value))
    {
      SendLine("ERR ARG");
    }
    else if ((value < UART_COMM_RPM_MIN) || (value > UART_COMM_RPM_MAX))
    {
      SendLine("ERR RANGE %ld-%ld", UART_COMM_RPM_MIN, UART_COMM_RPM_MAX);
    }
    else
    {
      BldcMotor_SetTargetRpm((uint32_t)value);
      SendLine("OK RPM %ld", value);
    }
  }
  else if ((strcmp(line, "STATUS") == 0) || (strcmp(line, "?") == 0))
  {
    SendStatus();
  }
  else if (strcmp(line, "STREAM") == 0)
  {
    if (!ParseArg(arg, &value) || (value < 0))
    {
      SendLine("ERR ARG");
    }
    else
    {
      s_stream_ms = ((value > 0) && (value < (long)UART_COMM_STREAM_MIN_MS)) ? UART_COMM_STREAM_MIN_MS : (uint32_t)value;
      s_last_stream_tick = HAL_GetTick();
      SendLine("OK STREAM %lu", (unsigned long)s_stream_ms);
    }
  }
  else if (strcmp(line, "KNOB") == 0)
  {
    if (PositionCtrl_IsActive() && (arg != NULL) && (*arg != '\0'))
    {
      PositionCtrl_Stop(); /* 位置制御中なら止めてからノブを始める */
    }
    HandleKnob(arg);
  }
  else if (strcmp(line, "POS") == 0)
  {
    /* POS: 状態表示 / POS <角度[°、エンコーダ軸]>: その位置へ動かす(デモの自動移動は止める) */
    if ((arg != NULL) && (*arg != '\0'))
    {
      if (!ParseArg(arg, &value) || (value < -36000L) || (value > 36000L))
      {
        SendLine("ERR RANGE -36000-36000");
        return;
      }
      g_pos_demo_enabled = false;
      if (!PositionCtrl_IsActive())
      {
        if (HapticKnob_IsActive())
        {
          HapticKnob_Stop();
        }
        PositionCtrl_Start(); /* アライメントからやり直す(目標は0°にリセットされる) */
      }
      PositionCtrl_SetTargetX10((int32_t)(value * 10L));
    }
    char tgt[16];
    char pos[16];
    FormatX10(tgt, sizeof(tgt), PositionCtrl_GetTargetX10());
    FormatX10(pos, sizeof(pos), PositionCtrl_GetPositionX10());
    SendLine("OK POS act=%d ready=%d settled=%d tgt=%s pos=%s", (int)PositionCtrl_IsActive(),
             (int)PositionCtrl_IsReady(), (int)PositionCtrl_IsSettled(), tgt, pos);
  }
  else if ((strcmp(line, "DET") == 0) || (strcmp(line, "STR") == 0) || (strcmp(line, "RANGE") == 0))
  {
    bool ok = false;
    if (ParseArg(arg, &value) && (value >= 0))
    {
      ok = (line[0] == 'D') ? HapticKnob_SetDetents((uint32_t)value)
         : (line[0] == 'S') ? HapticKnob_SetStrength((uint32_t)value)
                            : HapticKnob_SetRange((uint32_t)value);
    }
    if (ok)
    {
      s_knob_index_valid = false; /* クリック間隔が変わると番号も変わる */
      SendLine("OK %s %ld", line, value);
    }
    else if (line[0] == 'D')
    {
      SendLine("ERR RANGE %u-%u", (unsigned)HAPTIC_DETENTS_MIN, (unsigned)HAPTIC_DETENTS_MAX);
    }
    else if (line[0] == 'S')
    {
      SendLine("ERR RANGE 0-%u", (unsigned)HAPTIC_STRENGTH_MAX);
    }
    else
    {
      SendLine("ERR RANGE %u-%u", (unsigned)HAPTIC_RANGE_MIN, (unsigned)HAPTIC_RANGE_MAX);
    }
  }
  else if (strcmp(line, "HELP") == 0)
  {
    SendLine("OK HELP PING START STOP RPM<10-5000> STATUS STREAM<ms> KNOB[OFF|FREE|DETENT|LIMIT|SPRING] DET<n> STR<n> RANGE<n> HELP");
  }
  else
  {
    SendLine("ERR UNKNOWN %s", line);
  }
}

static void ProcessRx(void)
{
  if (s_rx_error)
  {
    s_rx_error = false;
    s_line_garbage = true;
  }
  while (s_rx_tail != s_rx_head)
  {
    char c = (char)s_rx_buf[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1u) & (UART_COMM_RX_BUF_SIZE - 1u));

    if (c == '\n')
    {
      if (s_line_garbage)
      {
        /* 配線の抜き差しや相手のリセット時のノイズ。応答すると相手が混乱するので黙って捨てる */
      }
      else if (s_line_overflow)
      {
        SendLine("ERR TOOLONG");
      }
      else
      {
        s_line[s_line_len] = '\0';
        HandleLine(s_line);
      }
      s_line_len = 0u;
      s_line_overflow = false;
      s_line_garbage = false;
    }
    else if ((c == '\r') || (c == '\0'))
    {
      /* CR+LFのCRや、相手の起動時に出る0x00は無視する */
    }
    else if ((c < 0x20) || (c > 0x7E))
    {
      s_line_garbage = true;
    }
    else if (s_line_len < UART_COMM_LINE_MAX)
    {
      s_line[s_line_len++] = c;
    }
    else
    {
      s_line_overflow = true;
    }
  }
}

/* 要求されていなくても知らせるべき出来事(歯車1回転、保護停止)を送る */
static void SendEvents(void)
{
  int32_t rev = GearPulse_GetRevolutions();
  if (rev > s_last_gear_rev)
  {
    SendLine("EVT GEAR %ld", (long)rev);
  }
  s_last_gear_rev = rev;

  uint32_t speed_faults = BldcMotor_GetSpeedFaultCount();
  uint32_t nfaults = BldcMotor_GetFaultCount();
  uint32_t ocp = BldcMotor_GetOvercurrentCount();
  if (speed_faults != s_last_speed_faults)
  {
    SendLine("EVT FAULT SPEED");
  }
  if (nfaults != s_last_nfaults)
  {
    SendLine("EVT FAULT NFAULT");
  }
  if (ocp != s_last_ocp)
  {
    SendLine("EVT FAULT OCP");
  }
  /* ハプティックノブのクリック番号が変わった(つまみが1クリック回された) */
  if (HapticKnob_IsActive() && BldcMotor_IsTorqueReady())
  {
    int32_t index = HapticKnob_GetDetentIndex();
    if (s_knob_index_valid && (index != s_last_knob_index))
    {
      SendLine("EVT KNOB %ld", (long)index);
    }
    s_last_knob_index = index;
    s_knob_index_valid = true;
  }
  else
  {
    s_knob_index_valid = false;
  }

  uint32_t desync = BldcMotor_GetOpenLoopFaultCount();
  if (desync != s_last_desync)
  {
    SendLine("EVT FAULT DESYNC");
  }
  s_last_desync = desync;

  s_last_speed_faults = speed_faults;
  s_last_nfaults = nfaults;
  s_last_ocp = ocp;
}

void UartComm_Init(void)
{
  s_last_gear_rev = GearPulse_GetRevolutions();
  s_last_speed_faults = BldcMotor_GetSpeedFaultCount();
  s_last_nfaults = BldcMotor_GetFaultCount();
  s_last_ocp = BldcMotor_GetOvercurrentCount();
  StartReceive();
  SendLine("EVT BOOT");
}

void UartComm_Update(void)
{
  /* エラー等で受信が止まっていたら再開する(コールバックでの再開に失敗した場合の保険) */
  if (huart1.RxState == HAL_UART_STATE_READY)
  {
    StartReceive();
  }

  ProcessRx();
  SendEvents();

  uint32_t now = HAL_GetTick();
  if ((s_stream_ms > 0u) && ((now - s_last_stream_tick) >= s_stream_ms))
  {
    s_last_stream_tick = now;
    SendStatus();
  }

  PumpTx();
}
