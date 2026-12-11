/* Flashが64KBに収まらないため小さくする */
#pragma GCC optimize ("Os")
#include "App/Comm/CanBus.h"
#include "App/MotorCtrl/BrushedMotor.h"
#include "App/Comm/ServoCanProtocol.h"
#include "App/MotorCtrl/Servo.h"
#include "App/MotorCtrl/ServoParams.h"
#include "App/Indicator/BoardId.h"
#include "main.h"
#include "fdcan.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* 基板ごとのID。CAN_BOARD_ID(CanBus.h)を変えると0x30n/0x40nが連動して変わる */
/* ---- 以下、CAN_SERVO_MODE=0(ブラシ付きモータの旧テストモード、BRUSHED_TEST_MODE)のプロトコル ---- */
#define CAN_ID_DUTY    (0x300u + CAN_BOARD_ID) /* 受信: 電圧(Duty)・方向指定 */
#define CAN_ID_ENCODER (0x400u + CAN_BOARD_ID) /* 送信: エンコーダ累積カウント */

#define CAN_VOLTAGE_CMD_MAX 255 /* 0x30n byte[0]の最大値(=入力電圧の100%) */

/*
 * 受信するのはCAN_ID_DUTYのみ、送信するのはCAN_ID_ENCODERのみ。
 * 他のIDのフレームはFDCANのハードウェアフィルタで破棄される(割り込みも発生しない)。
 *
 * 0x30n(受信)のデータレイアウト(DLC>=2):
 *   byte[0]  : モータにかける電圧の絶対値(0〜255 = 入力電圧の0〜100%)。0でコースト。
 *              電源電圧を測定していないため、入力電圧に対する比(Duty)として扱う。
 *   byte[1]  : 回転方向(0x00=正転, 0x01=逆転)
 *   byte[2-7]: 予備(未使用)
 *
 * 0x40n(送信)のデータレイアウト(DLC=8, リトルエンディアン):
 *   byte[0-3]: エンコーダの累積カウント(符号付き32bit)
 *   byte[4-7]: 0固定(予備)
 */

static volatile bool s_has_error = false;
static volatile uint32_t s_error_tick = 0u; /* 最後にエラー状態を見た時刻 */
#define CAN_ERROR_CLEAR_MS 1000u /* エラー状態がこの時間続けて無ければ表示を消す */
#if !CAN_SERVO_MODE
static char s_uart_msg[64]; /* 割り込み送信中も参照され続けるためstaticにする */
#endif

/*
 * BrushedMotor_SetDuty()は方向反転時にHAL_Delay(1)を内部で呼ぶ。CAN受信割り込み
 * (優先度がSysTickより高い)の中で直接呼ぶと、割り込みハンドラの実行中はSysTickが
 * 進まずHAL_Delay()が完了できずデッドロックする(正転/逆転を切り替えると
 * 動かなくなっていたのはこれが原因)。そのため割り込みでは受信データを保存するだけに
 * とどめ、実際のモータ制御はCanBus_Update()からメインループのコンテキストで行う。
 */
#if !CAN_SERVO_MODE
static volatile int16_t s_pending_duty = 0;
static volatile bool s_duty_command_pending = false;
#endif

#if !CAN_SERVO_MODE
void CanBus_Init(void)
{
  /* 標準IDフィルタ0番(StdFiltersNbr=1、CubeMXで設定済み)でCAN_ID_DUTYだけをRxFIFO0に通す */
  FDCAN_FilterTypeDef filter = {0};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0u;
  filter.FilterType = FDCAN_FILTER_DUAL; /* FilterID1かFilterID2に一致したら通す(両方同じIDにする) */
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = CAN_ID_DUTY;
  filter.FilterID2 = CAN_ID_DUTY;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);

  /* フィルタに一致しない標準/拡張IDのフレームとリモートフレームはすべて破棄する */
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0u);
  HAL_FDCAN_ActivateNotification(&hfdcan1,
                                  FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING,
                                  0u);

  HAL_FDCAN_Start(&hfdcan1);
}
#endif /* !CAN_SERVO_MODE */

bool CanBus_HasError(void)
{
  return s_has_error;
}

#if !CAN_SERVO_MODE
/**
  * @brief  RxFIFO0に新規メッセージが届いたときのコールバック(割り込みコンテキスト)
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u)
  {
    return;
  }

  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
  {
    return;
  }

  /* 自基板宛て(フィルタを通過した)フレームを受信したらPB3をトグル */
  HAL_GPIO_TogglePin(CAN_LED_GPIO_Port, CAN_LED_Pin);

  /* ID=0x30n: 電圧(Duty)と回転方向の指定 */
  if ((rx_header.IdType == FDCAN_STANDARD_ID) && (rx_header.Identifier == CAN_ID_DUTY)
      && (rx_header.DataLength >= FDCAN_DLC_BYTES_2))
  {
    HAL_GPIO_TogglePin(Yellow_GPIO_Port, Yellow_Pin);

    /* 前回の送信が完了していない場合は今回はスキップする(非ブロッキング送信) */
    if (HAL_UART_GetState(&huart1) == HAL_UART_STATE_READY)
    {
      int len = snprintf(s_uart_msg, sizeof(s_uart_msg),
                          "CAN 0x%03lX: volt=%u dir=%u\r\n",
                          (unsigned long)CAN_ID_DUTY, (unsigned)rx_data[0], (unsigned)rx_data[1]);
      HAL_UART_Transmit_IT(&huart1, (uint8_t *)s_uart_msg, (uint16_t)len);
    }

    /* モータ制御自体はここでは行わず、値の保存だけ行う(理由は上記コメント参照) */
    int16_t duty = (int16_t)(((int32_t)rx_data[0] * BRUSHED_DUTY_MAX) / CAN_VOLTAGE_CMD_MAX);
    s_pending_duty = (rx_data[1] == 0x01u) ? (int16_t)(-duty) : duty;
    s_duty_command_pending = true;
  }
}
#endif /* !CAN_SERVO_MODE */

/**
  * @brief  Bus-Off/エラーパッシブ/エラーワーニング発生時のコールバック(割り込みコンテキスト)
  */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
  if ((ErrorStatusITs & (FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING)) != 0u)
  {
    s_has_error = true;
    s_error_tick = HAL_GetTick();
  }
}

#if !CAN_SERVO_MODE
void CanBus_Update(void)
{
  /* CAN受信割り込みで保存された最新のコマンドを、メインループのコンテキストで
   * 適用する(HAL_Delay()を含むBrushedMotor_*()を割り込みから直接呼ばないため)。
   * 意図的にタイムアウトでの自動停止は行っていない: CANフレームが来なくなっても
   * 最後に受け取ったコマンドを保持し続ける。 */
  if (s_duty_command_pending)
  {
    s_duty_command_pending = false;
    BrushedMotor_SetDuty(s_pending_duty);
  }
}
#endif /* !CAN_SERVO_MODE */

/* 標準ID・DLC=8のデータフレームを送信する。送信FIFOが埋まっている(相手がいない等で
 * 送信が詰まっている)ときは今回分を捨てる */
static void Send8(uint32_t id, const void *data)
{
  if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0u)
  {
    return;
  }

  FDCAN_TxHeaderTypeDef tx_header = {0};
  tx_header.Identifier = id;
  tx_header.IdType = FDCAN_STANDARD_ID;
  tx_header.TxFrameType = FDCAN_DATA_FRAME;
  tx_header.DataLength = FDCAN_DLC_BYTES_8;
  tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  tx_header.MessageMarker = 0u;

  (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_header, (const uint8_t *)data);
}

void CanBus_SendEncoderCount(int32_t count)
{
  uint8_t tx_data[8] = {0};
  memcpy(&tx_data[0], &count, sizeof(count)); /* リトルエンディアンでbyte[0-3]に格納 */
  Send8(CAN_ID_ENCODER, tx_data);
}



#if CAN_SERVO_MODE
/* ======================================================================
 * サーボのプロトコル(App/Comm/ServoCanProtocol.h、docs/can_protocol.md)
 *   受信: 0x30n 指令、0x31n 設定値、0x000/0x001 非常停止の通知(n = 基板番号-1)
 *   送信: 0x38n 状態1、0x39n 状態2(STATE_PERIOD_MSごと)、0x3An 設定値の応答
 * 受信は割り込みでキューに積むだけにし、処理はmainループ(CanBus_Update)で行う。
 * ====================================================================== */

#define RX_QUEUE_LEN 16u /* 2のべき乗 */

typedef struct
{
  uint16_t id;
  uint8_t  len;
  uint8_t  data[8];
} RxFrame_t;

/* SWDでのテスト用(CANフレームを送れない環境向け)。data[]とidを書いてから、lenにDLC(1〜8)を書くと
 * そのフレームを受信したのと同じ処理をして、lenを0に戻す */
typedef struct
{
  uint8_t  data[8];
  uint32_t id;
  uint32_t len;
} CanInject_t;
volatile CanInject_t g_can_inject;

uint32_t g_can_rx_count = 0u;   /* 処理したフレーム数(SWD注入を含む) */
uint8_t  g_can_last_reply[8];   /* 最後に作った設定値の応答(SWDで読める) */

static RxFrame_t        s_rxq[RX_QUEUE_LEN];
static volatile uint8_t s_rx_head = 0u; /* 割り込みが書く */
static volatile uint8_t s_rx_tail = 0u; /* mainループが読む */
static uint8_t          s_board = 1u;
static uint32_t         s_state_tick = 0u;

void CanBus_Init(void)
{
  /* 基板番号は基板のジャンパ(PA6の電圧、起動時に読んだ値)で決める。
   * 読めなかったときはmain()がエラーで止めるので、ここには来ない */
  s_board = BoardId_GetBoot();

  /* フィルタ0: この基板の指令(0x30n)・設定値(0x31n)・経路(0x32n)(と未使用の0x33n)。
   * マスク0x7CFで種類の下位2bitだけ無視する */
  FDCAN_FilterTypeDef filter = {0};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0u;
  filter.FilterType = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = SCP_ID(SCP_FUNC_CMD, s_board);
  filter.FilterID2 = 0x7CFu;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);
  /* フィルタ1: 非常停止の通知 0x000〜0x001 */
  filter.FilterIndex = 1u;
  filter.FilterType = FDCAN_FILTER_RANGE;
  filter.FilterID1 = SCP_ESTOP_STOPPED_ID;
  filter.FilterID2 = SCP_ESTOP_RELEASED_ID;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0u);
  HAL_FDCAN_ActivateNotification(&hfdcan1,
                                  FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING,
                                  0u);
  HAL_FDCAN_Start(&hfdcan1);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  FDCAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u)
  {
    return;
  }
  /* 割り込み1回で複数届いていることがあるので、FIFOが空になるまで読む */
  while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
  {
    HAL_GPIO_TogglePin(CAN_LED_GPIO_Port, CAN_LED_Pin);
    uint8_t next = (uint8_t)((s_rx_head + 1u) & (RX_QUEUE_LEN - 1u));
    if ((rx_header.IdType != FDCAN_STANDARD_ID) || (rx_header.DataLength > FDCAN_DLC_BYTES_8)
        || (next == s_rx_tail))
    {
      continue; /* キューが満杯なら捨てる */
    }
    RxFrame_t *f = &s_rxq[s_rx_head];
    f->id = (uint16_t)rx_header.Identifier;
    f->len = (uint8_t)rx_header.DataLength;
    memcpy(f->data, rx_data, 8u);
    s_rx_head = next;
  }
}

static void HandleParam(const scp_param_t *req)
{
  scp_param_t rep;
  rep.op = req->op;
  rep.id = req->id;
  rep.result = SCP_RES_OK;
  bool reboot = false;
  switch (req->op)
  {
    case SCP_OP_READ:
      rep.result = ServoParams_IsValid(req->id) ? SCP_RES_OK : SCP_RES_BAD_ID;
      break;
    case SCP_OP_WRITE:
      if (req->id == SCP_P_MOTOR_TYPE) /* 読むだけ(スイッチで決まる) */
      {
        rep.result = (req->value == (Servo_IsBdc() ? 1.0f : 0.0f)) ? SCP_RES_OK : SCP_RES_BAD_VALUE;
      }
      else
      {
        rep.result = ServoParams_Set(req->id, req->value);
      }
      break;
    case SCP_OP_SAVE:
      rep.result = Servo_IsOutputOff() ? ServoParams_Save() : SCP_RES_BUSY;
      break;
    case SCP_OP_DEFAULTS:
      ServoParams_SetDefaults();
      break;
    case SCP_OP_REBOOT:
      rep.result = Servo_IsOutputOff() ? SCP_RES_OK : SCP_RES_BUSY;
      reboot = (rep.result == SCP_RES_OK);
      break;
    case SCP_OP_SOLO:
      if (req->id <= 1u)
      {
        Servo_SetSolo(req->id == 1u);
      }
      else if (req->id != 2u)
      {
        rep.result = SCP_RES_BAD_VALUE;
      }
      break;
    case SCP_OP_SET_POSITION:
      if (isfinite(req->value))
      {
        Servo_SetPosition(req->value);
      }
      else
      {
        rep.result = SCP_RES_BAD_VALUE;
      }
      break;
    default:
      rep.result = SCP_RES_BAD_OP;
      break;
  }
  rep.flags = ServoParams_GetFlags();
  rep.value = (req->op == SCP_OP_SET_POSITION) ? Servo_GetPositionDeg()
              : (req->op == SCP_OP_SOLO)       ? (Servo_IsSolo() ? 1.0f : 0.0f)
              : (req->id == SCP_P_MOTOR_TYPE)  ? (Servo_IsBdc() ? 1.0f : 0.0f)
                                               : ServoParams_GetWritten(req->id);
  memcpy(g_can_last_reply, &rep, sizeof(rep));
  Send8(SCP_ID(SCP_FUNC_PARAM_REPLY, s_board), &rep);
  if (reboot)
  {
    /* 応答を送り終えてから再起動する(相手がいなくても最大10msで諦める) */
    uint32_t t0 = HAL_GetTick();
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < 3u) && ((HAL_GetTick() - t0) < 10u))
    {
    }
    NVIC_SystemReset();
  }
}

static void HandleFrame(uint32_t id, uint32_t len, const uint8_t *data)
{
  g_can_rx_count++;
  if (id == SCP_ESTOP_STOPPED_ID)
  {
    Servo_OnEstopFrame(false, false);
    return;
  }
  if (id == SCP_ESTOP_RELEASED_ID)
  {
    Servo_OnEstopFrame(true, (len >= 1u) && ((data[0] & SCP_ESTOP_DRIVE) != 0u));
    return;
  }
  if (!SCP_IS_SCP_ID(id) || (SCP_BOARD_OF(id) != s_board))
  {
    return;
  }
  if (SCP_FUNC_OF(id) == SCP_FUNC_CMD)
  {
    scp_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    memcpy(&cmd, data, len);
    if ((len == 8u) || ((len >= 1u) && (cmd.mode == SCP_MODE_OFF)))
    {
      (void)Servo_SetCommand(cmd.mode, cmd.value);
    }
  }
  else if ((SCP_FUNC_OF(id) == SCP_FUNC_TRAJ) && (len == 8u))
  {
    scp_traj_point_t pt;
    memcpy(&pt, data, sizeof(pt));
    (void)Servo_TrajPoint(pt.position_deg, (float)pt.speed_rpm, pt.dt_ms);
  }
  else if ((SCP_FUNC_OF(id) == SCP_FUNC_PARAM) && (len >= 2u))
  {
    scp_param_t req;
    memset(&req, 0, sizeof(req));
    memcpy(&req, data, len);
    HandleParam(&req);
  }
}

static void SendState(void)
{
  scp_state_t st;
  st.position_deg = Servo_GetPositionDeg();
  st.speed_rpm = Servo_GetSpeedRpm();
  Send8(SCP_ID(SCP_FUNC_STATE, s_board), &st);

  scp_state2_t st2;
  st2.current_a = Servo_GetCurrentA();
  float v = Servo_GetVbusV() * 100.0f;
  st2.vbus_10mv = (uint16_t)((v < 0.0f) ? 0.0f : ((v > 65535.0f) ? 65535.0f : v));
  st2.mode_flags = Servo_GetModeFlags();
  st2.fault = Servo_GetFault();
  Send8(SCP_ID(SCP_FUNC_STATE2, s_board), &st2);

  scp_state3_t st3;
  memset(&st3, 0, sizeof(st3));
  Servo_GetTrajState(&st3.traj_state, &st3.queued, &st3.dropped, &st3.time_ms);
  if (st3.traj_state != SCP_TRAJ_IDLE)
  {
    Send8(SCP_ID(SCP_FUNC_STATE3, s_board), &st3);
  }
}

/* CANエラーの表示を、直ったら自動で消す。Bus-Offのときは通信を再開させる
 * (FDCANはBus-OffでINITが立って止まったままになる。INITを下ろすと
 *  ハードウェアが規定の待ち(11ビット×128回)をしてから復帰する) */
static void UpdateErrorState(void)
{
  uint32_t psr = hfdcan1.Instance->PSR;
  uint32_t now = HAL_GetTick();
  if ((psr & (FDCAN_PSR_BO | FDCAN_PSR_EP | FDCAN_PSR_EW)) != 0u)
  {
    s_has_error = true;
    s_error_tick = now;
    if (((psr & FDCAN_PSR_BO) != 0u) && ((hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT) != 0u))
    {
      CLEAR_BIT(hfdcan1.Instance->CCCR, FDCAN_CCCR_INIT);
    }
  }
  else if (s_has_error && ((now - s_error_tick) >= CAN_ERROR_CLEAR_MS))
  {
    s_has_error = false;
  }
}

void CanBus_Update(void)
{
  while (s_rx_tail != s_rx_head)
  {
    const RxFrame_t *f = &s_rxq[s_rx_tail];
    if ((SCP_FUNC_OF(f->id) == SCP_FUNC_PARAM) && (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0u))
    {
      break; /* 応答を送る空きができるまで待つ */
    }
    HandleFrame(f->id, f->len, f->data);
    s_rx_tail = (uint8_t)((s_rx_tail + 1u) & (RX_QUEUE_LEN - 1u));
  }
  if (g_can_inject.len != 0u)
  {
    uint8_t data[8];
    memcpy(data, (const void *)g_can_inject.data, 8u);
    HandleFrame(g_can_inject.id, (g_can_inject.len > 8u) ? 8u : g_can_inject.len, data);
    g_can_inject.len = 0u;
  }
  UpdateErrorState();

  uint32_t period = (uint32_t)ServoParams_Get(SCP_P_STATE_PERIOD_MS);
  uint32_t now = HAL_GetTick();
  if ((period > 0u) && ((now - s_state_tick) >= period))
  {
    s_state_tick = now;
    SendState();
  }
}
#endif /* CAN_SERVO_MODE */
