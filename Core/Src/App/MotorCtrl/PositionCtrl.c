/* Flashが64KBに迫っているため、時間に厳しくないこのファイルはサイズ最適化する(HapticKnob.cと同じ) */
#pragma GCC optimize ("Os")
#include "App/MotorCtrl/PositionCtrl.h"
#include "App/MotorCtrl/BldcMotor.h"
#include "main.h"
#include <math.h>
#include <stdlib.h>

/* エンコーダ1回転(=エンコーダ軸360°)のカウント。BldcMotor_GetTorquePosition()の単位 */
#define COUNTS_PER_ENC_REV   400.0f
#define DEG_X10_PER_COUNT    (3600.0f / COUNTS_PER_ENC_REV) /* 9 = 0.9° */

/* トルク制御のDuty上限(トルク指令 + 逆起電力補償)。PROFILE_VMAX(モータ約1000rpm)の
 * 逆起電力補償(約60)にトルク分を足しても足りる値 */
#define POS_DUTY_CAP         250u
#define POS_TORQUE_MAX       100.0f  /* トルク指令の上限[Duty](停止時 約6A → 電流上限で絞られる) */
#define POS_I_MAX            30.0f   /* 積分項の上限[Duty] */

/* 速度の推定: 1msごとの位置を記録し、VEL_WINDOW_MS前との差から求める
 * (1カウント差 = 100カウント/秒 = モータ30rpm の分解能) */
#define VEL_WINDOW_MS        10u

/* 停止判定: 軌道が目標に着いた後、誤差がこの範囲に入っていれば「到着」 */
#define SETTLE_COUNTS        2.0f

/* 保護: トルク指令が上限に張り付いたままこの時間続いたら(拘束)停止する */
#define SATURATE_STOP_MS     2000u

/* 応答の記録(SWDで読み出して調整に使う)。目標を変えるたびに先頭から LOG_INTERVAL_MS ごとに記録する */
#define LOG_SAMPLES          600u
#define LOG_INTERVAL_MS      2u

/*
 * ゲイン(SWDから書き換えて調整できるようconstにしない)。単位はカウント(0.9°)とDuty。
 * 実測: 40000カウント/s²の加速に約50Duty必要だった(摩擦・減速機構込みで 約800カウント/s² per Duty)。
 * Kp=2.5でωn≒45rad/s(7Hz)。Kd=0.045ではζ≒0.4で約10°行き過ぎたため、0.08(ζ≒0.7)にしている
 */
float g_pos_kp   = 2.5f;     /* [Duty/カウント] */
float g_pos_kd   = 0.08f;    /* [Duty/(カウント/秒)] */
/* 加速に約50Duty要ったが、減速では摩擦が助けるので同じ値では減速中に遅れた(最大17°)。
 * 慣性分(約30)と摩擦分(約16)に分けてフィードフォワードする */
float g_pos_kaff = 0.0008f;  /* 加速度フィードフォワード[Duty/(カウント/秒²)] */
float g_pos_fric = 16.0f;    /* 摩擦フィードフォワード[Duty](軌道の速度の向きに足す) */
float g_pos_ki   = 20.0f;    /* [Duty/(カウント・秒)] */
float g_pos_vmax = 3000.0f;  /* 軌道の最高速度[カウント/秒](モータ900rpm、エンコーダ軸 2.7回転/秒) */
float g_pos_amax = 40000.0f; /* 軌道の加速度[カウント/秒²] */

/* 記録: [i][0]=軌道位置, [i][1]=実位置(どちらもカウント、記録開始時の目標変更前の軌道位置基準), [i][2]=トルク×10 */
int16_t g_pos_log[LOG_SAMPLES][3];
uint16_t g_pos_log_count = 0u;

bool g_pos_demo_enabled = true;

static bool     s_active = false;
static bool     s_ready = false;
static float    s_target = 0.0f;   /* [カウント] */
static float    s_ref_pos = 0.0f;  /* 軌道の位置[カウント] */
static float    s_ref_vel = 0.0f;  /* 軌道の速度[カウント/秒] */
static float    s_integral = 0.0f;
static float    s_torque = 0.0f;
static int32_t  s_position = 0;
static int32_t  s_hist[VEL_WINDOW_MS];
static uint8_t  s_hist_idx = 0u;
static uint32_t s_last_tick = 0u;
static uint32_t s_saturate_ms = 0u;
static uint32_t s_log_tick = 0u;
static float    s_log_base = 0.0f;

/* 軌道の与え方 */
#define MODE_PROFILE 0u /* 目標(s_target)へ台形速度プロファイルで動く */
#define MODE_FREE    1u /* 力を抜く(手で回せる) */
#define MODE_DIRECT  2u /* 軌道をTeachTick()が直接与える(再生) */
#define MODE_FLY     3u /* 仮想フライホイール */
static uint8_t  s_mode = MODE_PROFILE;

/*
 * 仮想フライホイール(PositionCtrl_StartFlywheel())。アドミッタンス制御で、
 * 制御器の中に慣性g_fly_j・減衰g_fly_bの仮想のはずみ車を持ち、軸をその回転に追従させる。
 *   - 追従のためのトルクの反作用(= 手が加えているトルク)で仮想はずみ車を加速/減速させる
 *     J・dω/dt = τ手 − b・ω
 *   - 手を離すと仮想はずみ車が惰性で回り続け(時定数 J/b)、軸も一緒に回る
 *   - 実際の摩擦は摩擦フィードフォワード(g_pos_fric)で打ち消す
 * 単位: 速度はカウント/秒(200カウント/秒 = モータ60rpm)、トルクはDuty。
 * 実機の慣性(摩擦・減速機構込み)は 約1/800 = 0.00125 Duty/(カウント/秒²) なので、
 * g_fly_j = 0.01 で 約8倍重いはずみ車になる
 */
float g_fly_j     = 0.01f;    /* 仮想慣性[Duty/(カウント/秒²)] */
/* 減衰が弱すぎると(0.0005=時定数20秒)、損失補償のずれ・ノイズの漏れ(〜0.3Duty)と釣り合って
 * 600カウント/秒あたりで止まらなくなった。少し強めにし、さらに軸受けのような一定の摩擦を足して
 * 低速でも確実に止まるようにしている */
float g_fly_b     = 0.0008f;  /* 仮想減衰[Duty/(カウント/秒)]。時定数 J/b = 12.5秒 */
float g_fly_coul  = 0.5f;     /* 仮想の一定摩擦[Duty](J=0.01なら50カウント/秒²で減速) */
/* 回転中の損失の補償。ここがずれると、手を触れていないのに「手のトルク」が出ているように見えて
 * 勝手に減速/加速する。摩擦補償16Duty一定では、5000カウント/秒から4秒で急減速した後、
 * 930カウント/秒で釣り合って止まらなくなった。その減速の仕方から 損失 ≒ 10 + 0.0062×速度 と求めた */
float g_fly_fric  = 10.0f;    /* 一定の摩擦[Duty] */
float g_fly_visc  = 0.0062f;  /* 速度に比例する損失[Duty/(カウント/秒)] */
float g_fly_vmax  = 8000.0f;  /* 速度の上限[カウント/秒](モータ2400rpm。Duty上限250で逆起電力を補償できる範囲) */
#define FLY_DEADBAND_DUTY  5.0f  /* 手のトルクの推定がこれ未満なら0とみなす(ノイズで勝手に回らないように) */
#define FLY_HAND_FILTER    0.02f  /* 手のトルクの推定のローパス(1ms周期で時定数 約50ms) */
static float s_fly_hand = 0.0f;
#define FLY_SLIP_COUNTS    30.0f  /* 追従のずれの上限(押さえて止めた時に軌道が先へ逃げないように) */
#define FLY_STOP_CPS       20.0f  /* 手を触れずにこれより遅くなったら止める */

/*
 * ティーチング&プレイバック(PositionCtrl_StartTeach())。
 *   WAIT  : 力を抜いて待つ(黄LED消灯)。手でTEACH_START_COUNTS以上回すと記録を始める
 *   REC   : TEACH_PERIOD_MSごとに位置を記録する(黄LED点灯)。TEACH_STILL_MSだけ止めるか、
 *           TEACH_SAMPLES個記録したら終わり
 *   RETURN: 記録の最初の位置へプロファイルで戻り、TEACH_PAUSE_MS待つ
 *   PLAY  : 記録した位置を同じ速さで再生する(黄LED点滅)。TEACH_REPEATS回繰り返したらWAITへ
 */
#define TEACH_SAMPLES        800u   /* 10ms × 800 = 8秒 */
#define TEACH_PERIOD_MS      10u
#define TEACH_START_COUNTS   3      /* 2.7° */
#define TEACH_STILL_COUNTS   2      /* これ以下の動きは「止まっている」とみなす */
#define TEACH_STILL_MS       1000u
#define TEACH_PAUSE_MS       600u
#define TEACH_REPEATS        3u
#define TEACH_BLINK_MS       100u

enum { TEACH_OFF = 0, TEACH_INIT, TEACH_WAIT, TEACH_REC, TEACH_RETURN, TEACH_PLAY };

int16_t  g_teach_rec[TEACH_SAMPLES]; /* 記録した位置(記録開始位置からのカウント)。SWDで読める */
uint16_t g_teach_len = 0u;
uint8_t  g_teach_state = TEACH_OFF;
static int32_t  s_teach_base = 0;     /* 記録開始位置[カウント] */
static int32_t  s_teach_still_pos = 0;
static uint32_t s_teach_tick = 0u;
static uint32_t s_teach_still_tick = 0u;
static uint8_t  s_teach_plays = 0u;

static float Clamp(float x, float limit)
{
  return (x > limit) ? limit : ((x < -limit) ? -limit : x);
}

static void TeachEnterReturn(uint32_t now)
{
  s_mode = MODE_PROFILE;
  s_target = (float)(s_teach_base + g_teach_rec[0]);
  s_teach_tick = now;
  g_teach_state = TEACH_RETURN;
}

/* 1ms周期でControl()の前に呼ぶ */
static void TeachTick(uint32_t now)
{
  int32_t pos = s_position;
  GPIO_PinState led = GPIO_PIN_RESET;

  switch (g_teach_state)
  {
    case TEACH_INIT:
      s_teach_base = pos;
      s_mode = MODE_FREE;
      g_teach_state = TEACH_WAIT;
      break;

    case TEACH_WAIT:
      if (abs(pos - s_teach_base) >= TEACH_START_COUNTS)
      {
        g_teach_len = 0u;
        s_teach_tick = now - TEACH_PERIOD_MS; /* すぐに1点目(=待機位置)を記録する */
        s_teach_still_pos = pos;
        s_teach_still_tick = now;
        g_teach_state = TEACH_REC;
      }
      break;

    case TEACH_REC:
      led = GPIO_PIN_SET;
      if ((now - s_teach_tick) >= TEACH_PERIOD_MS)
      {
        s_teach_tick += TEACH_PERIOD_MS;
        /* 1点目は動き出す前の待機位置にして、再生が静止状態から始まるようにする */
        g_teach_rec[g_teach_len] = (int16_t)((g_teach_len == 0u) ? 0 : (pos - s_teach_base));
        g_teach_len++;
      }
      if (abs(pos - s_teach_still_pos) > TEACH_STILL_COUNTS)
      {
        s_teach_still_pos = pos;
        s_teach_still_tick = now;
      }
      if ((g_teach_len >= TEACH_SAMPLES) || ((now - s_teach_still_tick) >= TEACH_STILL_MS))
      {
        s_teach_plays = 0u;
        TeachEnterReturn(now);
      }
      break;

    case TEACH_RETURN:
      if (s_ref_pos != s_target)
      {
        s_teach_tick = now; /* 軌道が着いてから待つ */
      }
      else if ((now - s_teach_tick) >= TEACH_PAUSE_MS)
      {
        s_mode = MODE_DIRECT;
        s_teach_tick = now;
        g_teach_state = TEACH_PLAY;
      }
      break;

    case TEACH_PLAY:
    {
      uint32_t t = now - s_teach_tick;
      uint32_t i = t / TEACH_PERIOD_MS;
      led = (((t / TEACH_BLINK_MS) & 1u) != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET;
      if ((i + 1u) >= g_teach_len)
      {
        /* 最後の位置で止めておく */
        s_mode = MODE_PROFILE;
        s_target = (float)(s_teach_base + g_teach_rec[g_teach_len - 1u]);
        s_ref_pos = s_target;
        s_ref_vel = 0.0f;
        if (++s_teach_plays < TEACH_REPEATS)
        {
          TeachEnterReturn(now);
        }
        else
        {
          g_teach_state = TEACH_INIT; /* 次の教示を待つ(力を抜く) */
        }
        break;
      }
      /* 10ms間隔の記録を直線で補間する */
      float a = (float)g_teach_rec[i];
      float b = (float)g_teach_rec[i + 1u];
      float frac = (float)(t % TEACH_PERIOD_MS) / (float)TEACH_PERIOD_MS;
      s_ref_pos = (float)s_teach_base + a + ((b - a) * frac);
      s_ref_vel = (b - a) * (1000.0f / (float)TEACH_PERIOD_MS);
      break;
    }

    default:
      return;
  }
  HAL_GPIO_WritePin(Yellow_GPIO_Port, Yellow_Pin, led);
}

/* 台形速度プロファイル: 目標までの残り距離で止まれる速度(√(2a·d))と最高速度の小さい方へ、
 * 加速度の制限つきで軌道の速度を近づける */
static float UpdateProfile(float dt) /* 戻り値: 軌道の加速度[カウント/秒²] */
{
  float dist = s_target - s_ref_pos;
  float a_step = g_pos_amax * dt;
  if ((fabsf(dist) <= 0.5f) && (fabsf(s_ref_vel) <= a_step))
  {
    s_ref_pos = s_target;
    s_ref_vel = 0.0f;
    return 0.0f;
  }
  float v_want = sqrtf(2.0f * g_pos_amax * fabsf(dist));
  if (v_want > g_pos_vmax)
  {
    v_want = g_pos_vmax;
  }
  if (dist < 0.0f)
  {
    v_want = -v_want;
  }
  float dv = Clamp(v_want - s_ref_vel, a_step);
  s_ref_vel += dv;
  s_ref_pos += s_ref_vel * dt;
  return dv / dt;
}

static void Control(float dt)
{
  /* 速度の推定(VEL_WINDOW_MS前の位置との差) */
  int32_t old = s_hist[s_hist_idx];
  s_hist[s_hist_idx] = s_position;
  s_hist_idx = (uint8_t)((s_hist_idx + 1u) % VEL_WINDOW_MS);
  float vel = (float)(s_position - old) * (1000.0f / (float)VEL_WINDOW_MS);

  if (s_mode == MODE_FREE)
  {
    /* 力を抜いて手で回せるようにする(|指令|<1でBldcMotorが全相Hi-Zにする)。軌道は実位置に合わせておく */
    s_ref_pos = (float)s_position;
    s_ref_vel = 0.0f;
    s_integral = 0.0f;
    s_torque = 0.0f;
    s_saturate_ms = 0u;
    BldcMotor_SetTorqueCommand(0.0f);
    return;
  }
  /* MODE_DIRECTでは軌道(s_ref_pos/s_ref_vel)をTeachTick()が毎周期与える */
  float acc = (s_mode == MODE_PROFILE) ? UpdateProfile(dt) : 0.0f;
  if (s_mode == MODE_FLY)
  {
    s_ref_pos += s_ref_vel * dt;
    s_ref_pos = (float)s_position + Clamp(s_ref_pos - (float)s_position, FLY_SLIP_COUNTS);
    s_integral = 0.0f; /* 積分はトルクの推定を狂わせるので使わない */
  }

  float err = s_ref_pos - (float)s_position;
  /* 摩擦: 低速では軌道の速度に比例させて0へ(100カウント/秒で最大)、静止時に向きが振れないようにする */
  float fric = Clamp(s_ref_vel * 0.01f, 1.0f) * ((s_mode == MODE_FLY) ? g_fly_fric : g_pos_fric);
  if (s_mode == MODE_FLY)
  {
    fric += g_fly_visc * s_ref_vel; /* 速度に比例する損失(逆起電力補償の残り30%など) */
  }
  float u = fric + (g_pos_kaff * acc) + (g_pos_kp * err) + (g_pos_kd * (s_ref_vel - vel)) + s_integral;
  if (s_mode == MODE_FLY)
  {
    /* 軸を軌道に引き戻すトルク(摩擦の補償分を除く)の反作用 = 手が加えているトルク */
    /* 速度の量子化ノイズ(Kd×100カウント/秒 ≒ 8Duty)がデッドバンドを越えると、損失補償のわずかなずれが
     * 素通りして減速が止まる(830カウント/秒で釣り合った)。ローパスで均してからデッドバンドを掛ける */
    s_fly_hand += FLY_HAND_FILTER * ((fric - u) - s_fly_hand);
    float hand = (fabsf(s_fly_hand) < FLY_DEADBAND_DUTY) ? 0.0f : s_fly_hand;
    float drag = (g_fly_b * s_ref_vel) + (Clamp(s_ref_vel * 0.01f, 1.0f) * g_fly_coul);
    float w = s_ref_vel + (((hand - drag) / g_fly_j) * dt);
    s_ref_vel = ((hand == 0.0f) && (fabsf(w) < FLY_STOP_CPS)) ? 0.0f : Clamp(w, g_fly_vmax);
    HAL_GPIO_WritePin(Yellow_GPIO_Port, Yellow_Pin, (s_ref_vel != 0.0f) ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  /* アンチワインドアップ: 出力が上限に張り付き、さらに同じ向きへ押している間は積分しない */
  if (!((fabsf(u) >= POS_TORQUE_MAX) && ((u * err) > 0.0f)))
  {
    s_integral = Clamp(s_integral + (g_pos_ki * err * dt), POS_I_MAX);
  }
  s_torque = Clamp(u, POS_TORQUE_MAX);
  BldcMotor_SetTorqueCommand(s_torque);

  s_saturate_ms = (fabsf(u) >= POS_TORQUE_MAX) ? (s_saturate_ms + (uint32_t)(dt * 1000.0f + 0.5f)) : 0u;
  if (s_saturate_ms >= SATURATE_STOP_MS)
  {
    PositionCtrl_Stop(); /* 拘束されている(または暴走) */
  }
}

static void Log(uint32_t now)
{
  if ((g_pos_log_count >= LOG_SAMPLES) || ((now - s_log_tick) < LOG_INTERVAL_MS))
  {
    return;
  }
  s_log_tick = now;
  int16_t *row = g_pos_log[g_pos_log_count++];
  row[0] = (int16_t)(s_ref_pos - s_log_base);
  row[1] = (int16_t)((float)s_position - s_log_base);
  row[2] = (int16_t)(s_torque * 10.0f);
}

void PositionCtrl_Start(void)
{
  s_ready = false;
  s_target = 0.0f;
  s_torque = 0.0f;
  if (!BldcMotor_IsTorqueReady())
  {
    BldcMotor_StartTorqueControl(POS_DUTY_CAP);
  }
  /* トルク制御が既に動いていれば(CANで電流/速度制御から切り替えた等)アライメントは省き、
   * 次のUpdate()で今の位置から軌道を始める */
  s_active = true;
}

void PositionCtrl_Release(void)
{
  s_active = false;
  s_ready = false;
  s_torque = 0.0f;
}

void PositionCtrl_Stop(void)
{
  PositionCtrl_Release();
  BldcMotor_Stop();
}

void PositionCtrl_Update(void)
{
  if (!s_active)
  {
    return;
  }
  if (!BldcMotor_IsRunning())
  {
    /* 保護(過電流・nFAULT)で止まった、またはUARTのSTOP等で止められた */
    s_active = false;
    s_ready = false;
    s_torque = 0.0f;
    return;
  }
  if (!BldcMotor_IsTorqueReady())
  {
    return; /* アライメント中 */
  }

  uint32_t now = HAL_GetTick();
  s_position = BldcMotor_GetTorquePosition();
  if (!s_ready)
  {
    /* トルク制御に入った直後: 今の位置から軌道を始める */
    s_ready = true;
    s_ref_pos = (float)s_position;
    s_ref_vel = 0.0f;
    s_integral = 0.0f;
    s_saturate_ms = 0u;
    for (uint8_t i = 0u; i < VEL_WINDOW_MS; i++)
    {
      s_hist[i] = s_position;
    }
    s_last_tick = now;
    return;
  }

  uint32_t elapsed = now - s_last_tick;
  if (elapsed == 0u)
  {
    return; /* 1ms周期 */
  }
  s_last_tick = now;
  if (elapsed > 5u)
  {
    elapsed = 5u;
  }
  TeachTick(now);
  Control((float)elapsed / 1000.0f);
  Log(now);
}

bool PositionCtrl_IsActive(void)
{
  return s_active;
}

bool PositionCtrl_IsReady(void)
{
  return s_active && s_ready;
}

void PositionCtrl_StartTeach(void)
{
  g_teach_state = TEACH_INIT;
}

void PositionCtrl_StartFlywheel(void)
{
  s_mode = MODE_FLY; /* s_ref_velは停止中なので0のまま。トルク制御に入ると今の位置から始まる */
}

void PositionCtrl_SetTargetX10(int32_t deg_x10)
{
  if (g_teach_state != TEACH_OFF)
  {
    /* ティーチング中に目標を指定されたら、ティーチングをやめて位置制御に戻る */
    g_teach_state = TEACH_OFF;
    s_ref_pos = (float)s_position;
    s_ref_vel = 0.0f;
  }
  s_mode = MODE_PROFILE;
  s_target = (float)deg_x10 / DEG_X10_PER_COUNT;
  s_log_base = s_ref_pos;
  g_pos_log_count = 0u; /* 応答の記録をやり直す */
}

int32_t PositionCtrl_GetTargetX10(void)
{
  return (int32_t)floorf((s_target * DEG_X10_PER_COUNT) + 0.5f);
}

int32_t PositionCtrl_GetPositionX10(void)
{
  return (int32_t)((float)s_position * DEG_X10_PER_COUNT);
}

bool PositionCtrl_IsSettled(void)
{
  return s_ready && (s_ref_pos == s_target) && (fabsf(s_target - (float)s_position) <= SETTLE_COUNTS);
}
