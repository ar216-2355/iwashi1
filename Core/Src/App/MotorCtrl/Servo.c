/* Flashが64KBに迫っているのでサイズ最適化する(1kHzの制御なので速度は足りる) */
#pragma GCC optimize ("Os")
#include "App/MotorCtrl/Servo.h"
#include "App/MotorCtrl/ServoParams.h"
#include "App/MotorCtrl/BldcMotor.h"
#include "App/MotorCtrl/BrushedMotor.h"
#include "App/MotorCtrl/GateDriver.h"
#include "App/Indicator/Buzzer.h"
#include "App/Sensing/CurrentSensor.h"
#include "App/Sensing/Encoder.h"
#include "main.h"
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>

#define MOTOR_BLDC 0u
#define MOTOR_BDC  1u

#define BLDC_TORQUE_DUTY_CAP   950u   /* トルク制御のDuty上限(100%にすると電流サンプリング位置が壊れる) */
#define DEG_PER_S_PER_RPM      6.0f
#define BDC_CUR_FILTER_SHIFT   2      /* BDCの電流のEMA */
#define BDC_OVERCURRENT_MS     20u    /* BDC: 電流が上限×1.5+1Aを超えてこの時間続いたら異常 */
#define SPEED_WINDOW_MAX_MS    60u    /* BDC: 速度の推定に使う最長の区間 */
#define SPEED_MIN_COUNTS       4      /* BDC: 区間の中でこれだけ動くまで区間を延ばす */
#define HOME_WINDOW_MS         200u   /* 原点出し: この時間ごとに進んだ角度を見る(低速では瞬間の速度が揺れるため) */
#define TRANSP_DEADBAND_RPM    5.0f   /* 透明化: この速度までは摩擦の打ち消しを比例で弱める */
#define DEG_TO_RAD             0.017453293f

/* ---- 設定(起動時に決まるもの) */
static uint8_t s_type = MOTOR_BLDC;
static float   s_cpm = 200.0f;     /* カウント / モータ1回転 */
static float   s_enc_dir = 1.0f;
static float   s_gear = 1.0f;
static float   s_out_dir = 1.0f;

/* ---- 状態 */
static uint8_t  s_mode = SCP_MODE_OFF;
static float    s_target = 0.0f;
static uint8_t  s_fault = SCP_FAULT_NONE; /* 保持する異常(OVERCURRENT)。OFF指令で解除 */
static bool     s_align_started = false;
static bool     s_aligned_once = false;
static bool     s_estop = false;
static bool     s_estop_released_once = false; /* 一度は非常停止が解除された(起動時の停止は押されたのと区別する) */
static bool     s_origin_valid = false;   /* 原点が決まっている(起動時・ホーミング・SET_POSITIONで決まり、非常停止で無効) */
static bool     s_estop_stop_frame = false;
static uint32_t s_estop_tick = 0u;        /* 最後に0x001を受けた時刻(0 = まだ) */
static bool     s_drive_frame = false;    /* 最後の0x001がDRIVE(値のbit0) */
static bool     s_no_drive = false;       /* 制御基板がREADY(DRIVEでない): 出力しない。原点はそのまま */
static bool     s_watch = false;          /* 制御基板の通知に従っている(ESTOP_WATCH かつ 単独モードでない) */
static bool     s_solo = false;           /* 単独モード: 非常停止・READY/DRIVEに関係なく指令に従う(再起動で戻る) */
static uint32_t s_cmd_tick = 0u;
static uint32_t s_last_tick = 0u;
static bool     s_output_on = false;
static bool     s_settled = false;

/* ---- 測定値(出力軸) */
static double   s_pos_offset = 0.0;       /* [deg] */
static float    s_pos = 0.0f;             /* [deg] */
static float    s_vel = 0.0f;             /* [rpm] */
static float    s_hvel = 0.0f;            /* 感触用の遅れの小さい速度[rpm](区間2ms〜、粗い) */
static float    s_cur = 0.0f;             /* [A] */
static float    s_vbus = 12.0f;           /* [V] */

/* ---- 制御 */
static float    s_ref_pos = 0.0f;         /* 位置の参照[deg] */
static float    s_ref_vel = 0.0f;         /* 位置の参照の速度[deg/s] */
static float    s_pos_int = 0.0f;         /* [rpm] */
static float    s_spd_cmd = 0.0f;         /* 加減速を制限した速度指令[rpm] */
static float    s_spd_int = 0.0f;         /* [A] */
static float    s_cur_int = 0.0f;         /* [V] */
static float    s_i_cmd = 0.0f;           /* 直前の電流指令[A](モード切替時の初期値) */
static float    s_v_out = 0.0f;           /* 直前の電圧[V](出力軸の向き) */
/* ---- 経路追従 */
typedef struct
{
  uint32_t t_ms;  /* 開始からの時刻 */
  float    p;     /* [deg] */
  float    v;     /* [deg/s] */
} TrajPoint_t;
static TrajPoint_t s_tq[SCP_TRAJ_QUEUE];
static uint8_t  s_tq_head = 0u;           /* 書き込む位置(数は head - tail) */
static uint8_t  s_tq_tail = 0u;
static uint8_t  s_traj_state = SCP_TRAJ_IDLE;
static uint8_t  s_traj_dropped = 0u;
static bool     s_traj_last_rx = false;   /* 最後の点を受け取った */
static uint32_t s_traj_delay = 0u;        /* 開始までの残り[ms] */
static uint32_t s_traj_t = 0u;            /* 開始からの時間[ms] */
static uint32_t s_traj_end_t = 0u;        /* 最後に受け取った点の時刻 */
static TrajPoint_t s_tprev;               /* 今の区間の始めの点 */
static float    s_traj_max_err = 0.0f;    /* 診断用: 実行中の参照位置と位置の差の最大[deg] */

static float    s_center = 0.0f;          /* 感触: バネの中心[deg](感触モードに入った位置) */
static float    s_fly_vel = 0.0f;         /* 感触: 仮想のフライホイールの速度[rpm] */
static uint32_t s_home_ms = 0u;           /* 原点出し: 今の区間の経過時間 */
static float    s_home_pos = 0.0f;        /* 原点出し: 今の区間の始めの位置 */
static uint8_t  s_home_windows = 0u;      /* 原点出し: 区間の数 */
static uint8_t  s_home_still = 0u;        /* 原点出し: 進めなかった区間が続いた数 */

/* ---- BDCの測定 */
static int32_t  s_bdc_cur_ma = 0;         /* モータ電流[mA](正の電圧の向きで正) */
static uint32_t s_bdc_last_seq = 0u;
static uint32_t s_bdc_oc_ms = 0u;
static int32_t  s_cnt_hist[SPEED_WINDOW_MAX_MS + 1u];
static uint8_t  s_cnt_idx = 0u;
static uint8_t  s_cnt_filled = 0u;

static float Clamp(float x, float limit)
{
  return (x > limit) ? limit : ((x < -limit) ? -limit : x);
}

static float P(uint8_t id)
{
  return ServoParams_Get(id);
}

/* モータ軸のカウント(正 = モータの正の向き) */
static int32_t MotorCounts(void)
{
  return (s_enc_dir > 0.0f) ? Encoder_GetTotalCount() : -Encoder_GetTotalCount();
}

static double RawPositionDeg(void)
{
  return ((double)s_out_dir * (double)MotorCounts() * 360.0) / ((double)s_cpm * (double)s_gear);
}

static bool IsAligning(void)
{
  return (s_type == MOTOR_BLDC) && !BldcMotor_IsTorqueReady() && (s_fault == SCP_FAULT_NONE);
}

static bool IsReady(void)
{
  return (s_fault == SCP_FAULT_NONE) && !s_estop && !s_no_drive
         && ((s_type == MOTOR_BDC) || BldcMotor_IsTorqueReady());
}

/* モータに電圧を出す(出力軸の向き[V])。0なら出力を止める(BLDC: Hi-Z、BDC: 惰性) */
static void Output(float v_out)
{
  s_v_out = v_out;
  s_output_on = (v_out != 0.0f);
  float duty = ((s_out_dir * v_out) / s_vbus) * 1000.0f; /* モータの向き、千分率 */
  if (s_type == MOTOR_BLDC)
  {
    if (BldcMotor_IsTorqueReady())
    {
      BldcMotor_SetTorqueCommand(duty); /* |duty|<1でHi-Z */
    }
  }
  else
  {
    int16_t d = (int16_t)Clamp(duty + ((duty >= 0.0f) ? 0.5f : -0.5f), (float)BRUSHED_DUTY_MAX);
    if (d != BrushedMotor_GetEffectiveDuty())
    {
      BrushedMotor_SetDuty(d); /* 0で惰性 */
    }
  }
}

static void ResetLoops(void)
{
  s_ref_pos = s_pos;
  s_ref_vel = s_vel * DEG_PER_S_PER_RPM;
  s_pos_int = 0.0f;
  s_spd_cmd = s_vel;
  s_spd_int = 0.0f;
  s_cur_int = 0.0f;
  s_i_cmd = 0.0f;
}

static void EnterOff(void)
{
  s_mode = SCP_MODE_OFF;
  Output(0.0f);
  ResetLoops();
}

/* 台形速度プロファイルを1周期進める(位置[deg]、速度[deg/s]) */
static void Profile(float target, float vmax, float amax, float dt)
{
  float d = target - s_ref_pos;
  float v = s_ref_vel;
  float dv_max = amax * dt;
  if ((fabsf(d) <= (fabsf(v) * dt)) && (fabsf(v) <= (2.0f * dv_max)))
  {
    s_ref_pos = target; /* 着いた */
    s_ref_vel = 0.0f;
    return;
  }
  /* 今から最大減速度で止まれる速度(目標の向き)を上限に、加速度を制限して近づける */
  float v_des = sqrtf(2.0f * amax * fabsf(d));
  v_des = (v_des > vmax) ? vmax : v_des;
  v_des = (d >= 0.0f) ? v_des : -v_des;
  v += Clamp(v_des - v, dv_max);
  s_ref_vel = v;
  s_ref_pos += v * dt;
}

/* 位置のソフトリミットの外へ押す向きならtrue */
static bool PushingOut(float dir)
{
  if (P(SCP_P_POS_LIMIT_EN) < 0.5f)
  {
    return false;
  }
  return ((dir > 0.0f) && (s_pos >= P(SCP_P_POS_MAX))) || ((dir < 0.0f) && (s_pos <= P(SCP_P_POS_MIN)));
}

static float LimitTarget(float pos)
{
  if (P(SCP_P_POS_LIMIT_EN) >= 0.5f)
  {
    float lo = P(SCP_P_POS_MIN);
    float hi = P(SCP_P_POS_MAX);
    pos = (pos < lo) ? lo : ((pos > hi) ? hi : pos);
  }
  return pos;
}

/* sin(x)の近似(誤差0.1%程度)。標準のsinfは約5KBあり、Flashに入らないため */
static float Sin(float x)
{
  x -= 6.2831853f * floorf((x + 3.14159265f) * 0.15915494f); /* -π〜π */
  float y = (1.27323954f * x) - (0.40528473f * x * fabsf(x));
  return (0.225f * ((y * fabsf(y)) - y)) + y;
}

/* 感触モードの電流[A] */
static float Haptic(float dt)
{
  uint32_t fx = (uint32_t)s_target;
  float i = 0.0f;
  float fric = P(SCP_P_TRANSP_FRIC) * Clamp(s_hvel / TRANSP_DEADBAND_RPM, 1.0f); /* 軸の摩擦の推定[A] */
  if ((fx & SCP_HAPTIC_FLYWHEEL) != 0u)
  {
    /* 軸と仮想の円盤を速度のP(FLY_K)でつなぎ、軸の摩擦の分(fric)は前もって足す。
     * つなぐ電流の反作用(=手で加えた力)で円盤の速度が変わり、FLY_TAUで止まっていく */
    float ic = P(SCP_P_FLY_K) * (s_fly_vel - s_hvel);
    s_fly_vel += ((-ic / P(SCP_P_FLY_INERTIA)) - (s_fly_vel / P(SCP_P_FLY_TAU))) * dt;
    i += ic + fric;
  }
  else
  {
    s_fly_vel = s_hvel;
  }
  if ((fx & SCP_HAPTIC_SPRING) != 0u)
  {
    i -= P(SCP_P_SPRING_K) * (s_pos - s_center);
  }
  if ((fx & SCP_HAPTIC_DAMPER) != 0u)
  {
    i -= P(SCP_P_DAMPER_C) * s_hvel;
  }
  if ((fx & SCP_HAPTIC_CLICK) != 0u)
  {
    i -= P(SCP_P_CLICK_A) * Sin(P(SCP_P_CLICK_N) * s_pos * DEG_TO_RAD); /* 360/N度ごとに止まる */
  }
  if ((fx & SCP_HAPTIC_MAGNET) != 0u)
  {
    float e = s_pos - P(SCP_P_MAGNET_POS);
    e -= 360.0f * floorf((e + 180.0f) * (1.0f / 360.0f)); /* 1回転ごと: -180〜180 */
    float w = P(SCP_P_MAGNET_W);
    if (fabsf(e) < w)
    {
      i -= P(SCP_P_MAGNET_A) * Sin((3.14159265f * e) / w); /* 中心へ引く。範囲の端で0 */
    }
  }
  if (((fx & SCP_HAPTIC_TRANSPARENT) != 0u) && ((fx & SCP_HAPTIC_FLYWHEEL) == 0u)) /* フライホイールは打ち消し込み */
  {
    i += fric;
  }
  return i;
}

static bool TrajLive(void)
{
  return (s_traj_state == SCP_TRAJ_WAITING) || (s_traj_state == SCP_TRAJ_RUNNING);
}

static uint8_t TrajCount(void)
{
  return (uint8_t)(s_tq_head - s_tq_tail);
}

/* 経路を1周期進め、参照位置・速度(s_ref_pos, s_ref_vel)を決める */
static void TrajTick(uint32_t ms)
{
  if (s_traj_state == SCP_TRAJ_WAITING)
  {
    s_ref_vel = 0.0f; /* 待っている間はその場で保持 */
    if (s_traj_delay > ms)
    {
      s_traj_delay -= ms;
      return;
    }
    s_traj_state = SCP_TRAJ_RUNNING;
    s_traj_t = 0u;
    s_tprev.t_ms = 0u;
    s_tprev.p = s_ref_pos;
    s_tprev.v = 0.0f;
    ms = 0u;
  }
  s_traj_t += ms;
  float e = fabsf(s_ref_pos - s_pos);
  s_traj_max_err = (e > s_traj_max_err) ? e : s_traj_max_err;
  while ((TrajCount() != 0u) && (s_traj_t >= s_tq[s_tq_tail % SCP_TRAJ_QUEUE].t_ms))
  {
    s_tprev = s_tq[s_tq_tail % SCP_TRAJ_QUEUE]; /* 次の区間へ */
    s_tq_tail++;
  }
  if (TrajCount() == 0u)
  {
    /* 最後の点に着いた(DONE)か、通過点が間に合わなかった(UNDERFLOW)。そこで保持する */
    s_traj_state = s_traj_last_rx ? SCP_TRAJ_DONE : SCP_TRAJ_UNDERFLOW;
    s_ref_pos = s_tprev.p; /* 最後に通った点 */
    s_ref_vel = 0.0f;
    s_mode = SCP_MODE_POSITION;
    s_target = s_ref_pos;
    return;
  }
  /* 3次エルミート補間(区間の両端の位置と速度を通る) */
  const TrajPoint_t *n = &s_tq[s_tq_tail % SCP_TRAJ_QUEUE];
  float h = (float)(n->t_ms - s_tprev.t_ms) * 0.001f;
  float x = (float)(s_traj_t - s_tprev.t_ms) * 0.001f / h;
  float x2 = x * x;
  float x3 = x2 * x;
  float dp = n->p - s_tprev.p;
  s_ref_pos = s_tprev.p + (((3.0f * x2) - (2.0f * x3)) * dp)
              + (h * (((x3 - (2.0f * x2)) + x) * s_tprev.v)) + (h * ((x3 - x2) * n->v));
  s_ref_vel = ((((6.0f * x) - (6.0f * x2)) * dp) / h) + ((((3.0f * x2) - (4.0f * x)) + 1.0f) * s_tprev.v)
              + (((3.0f * x2) - (2.0f * x)) * n->v);
}

bool Servo_TrajPoint(float pos_deg, float speed_rpm, uint16_t dt_ms)
{
  uint32_t dt = dt_ms & ~SCP_TRAJ_LAST;
  if (!TrajLive() || s_traj_last_rx || (dt == 0u) || !isfinite(pos_deg) || !isfinite(speed_rpm))
  {
    return false;
  }
  if (TrajCount() >= SCP_TRAJ_QUEUE)
  {
    s_traj_dropped = (s_traj_dropped < 255u) ? (uint8_t)(s_traj_dropped + 1u) : 255u;
    return false;
  }
  TrajPoint_t *p = &s_tq[s_tq_head % SCP_TRAJ_QUEUE];
  s_traj_end_t += dt;
  p->t_ms = s_traj_end_t;
  p->p = LimitTarget(pos_deg);
  p->v = speed_rpm * DEG_PER_S_PER_RPM;
  s_tq_head++;
  s_traj_last_rx = ((dt_ms & SCP_TRAJ_LAST) != 0u);
  return true;
}

void Servo_GetTrajState(uint8_t *state, uint8_t *queued, uint8_t *dropped, uint32_t *time_ms)
{
  *state = s_traj_state;
  *queued = TrajCount();
  *dropped = s_traj_dropped;
  *time_ms = s_traj_t;
}

/* 1周期分の制御 */
static void Control(float dt)
{
  float vlim = P(SCP_P_VOLT_MAX);
  vlim = (vlim > s_vbus) ? s_vbus : vlim;
  float climit = P(SCP_P_CUR_LIMIT);
  float vmax = P(SCP_P_VEL_MAX);
  float amax = P(SCP_P_ACC_MAX);
  s_settled = false;
  if (TrajLive() && (s_mode != SCP_MODE_TRAJ))
  {
    s_traj_state = SCP_TRAJ_STOPPED; /* 別の指令・異常・非常停止 */
  }

  if ((s_mode == SCP_MODE_OFF) || !IsReady())
  {
    Output(0.0f);
    ResetLoops();
    return;
  }
  if (s_mode == SCP_MODE_VOLTAGE)
  {
    float v = Clamp(s_target, vlim);
    Output(PushingOut(v) ? 0.0f : v);
    ResetLoops();
    s_cur_int = s_v_out; /* 電流モードへ移っても電圧が跳ねないように */
    return;
  }

  bool homing = (s_mode == SCP_MODE_HOMING);
  if (homing)
  {
    float hc = P(SCP_P_HOME_CURRENT);
    climit = (hc < climit) ? hc : climit;
  }
  float i_cmd;
  if ((s_mode == SCP_MODE_CURRENT) || (s_mode == SCP_MODE_HAPTIC))
  {
    i_cmd = Clamp((s_mode == SCP_MODE_CURRENT) ? s_target : Haptic(dt), climit);
    s_ref_pos = s_pos;
    s_ref_vel = s_vel * DEG_PER_S_PER_RPM;
    s_spd_cmd = s_vel;
    s_spd_int = i_cmd;
  }
  else
  {
    float v_cmd;
    if ((s_mode == SCP_MODE_POSITION) || (s_mode == SCP_MODE_TRAJ))
    {
      if (s_mode == SCP_MODE_TRAJ)
      {
        TrajTick((uint32_t)((dt * 1000.0f) + 0.5f)); /* 終わると位置モードに変わる */
      }
      float target = LimitTarget(s_target);
      if (s_mode == SCP_MODE_POSITION)
      {
        Profile(target, vmax * DEG_PER_S_PER_RPM, amax * DEG_PER_S_PER_RPM, dt);
      }
      float err = s_ref_pos - s_pos;
      float v_p = (s_ref_vel / DEG_PER_S_PER_RPM) + (P(SCP_P_POS_KP) * err); /* 速度フィードフォワード + P */
      float integral = Clamp(s_pos_int + (P(SCP_P_POS_KI) * err * dt), vmax);
      /* アンチワインドアップ: 上限に張り付いてさらに同じ向きへ押している間は積分しない */
      if (!((fabsf(v_p + integral) >= vmax) && ((err * (v_p + integral)) > 0.0f)))
      {
        s_pos_int = integral;
      }
      v_cmd = Clamp(v_p + s_pos_int, vmax);
      s_spd_cmd = v_cmd;
      float tol = (2.5f * 360.0f) / (s_cpm * s_gear); /* エンコーダ2.5カウント分 */
      s_settled = (s_mode == SCP_MODE_POSITION) && (s_ref_pos == target) && (fabsf(target - s_pos) <= tol);
    }
    else /* SPEED / HOMING */
    {
      float target = Clamp(s_target, vmax);
      s_spd_cmd += Clamp(target - s_spd_cmd, amax * dt);
      if (!homing && PushingOut(s_spd_cmd))
      {
        s_spd_cmd = 0.0f;
      }
      v_cmd = s_spd_cmd;
      s_ref_pos = s_pos;
      s_ref_vel = s_vel * DEG_PER_S_PER_RPM;
    }
    /* 速度ループ */
    float err = v_cmd - s_vel;
    float integral = Clamp(s_spd_int + (P(SCP_P_SPD_KI) * err * dt), climit);
    float u = (P(SCP_P_SPD_KP) * err) + integral;
    if (!((fabsf(u) >= climit) && ((u * err) > 0.0f)))
    {
      s_spd_int = integral;
    }
    i_cmd = Clamp((P(SCP_P_SPD_KP) * err) + s_spd_int, climit);
    if (homing)
    {
      /* HOME_WINDOW_MSごとに進んだ角度を見て、HOME_CURRENT近くまで押しているのに指令の速度の3割に
       * 届かない区間が2回続いたら壁(電流が上がりきる前の摩擦・コギングでの停止は数えない)。
       * 動き出しの区間は数えない */
      s_home_ms += (uint32_t)((dt * 1000.0f) + 0.5f);
      bool hit = false;
      if (s_home_ms >= HOME_WINDOW_MS)
      {
        float expect = fabsf(Clamp(s_target, vmax)) * DEG_PER_S_PER_RPM * ((float)s_home_ms * 0.001f);
        bool moving = (fabsf(s_pos - s_home_pos) >= (0.3f * expect)) || (fabsf(i_cmd) < (0.9f * climit));
        s_home_still = (moving || (s_home_windows == 0u)) ? 0u : (uint8_t)(s_home_still + 1u);
        s_home_windows = (s_home_windows < 255u) ? (uint8_t)(s_home_windows + 1u) : 255u;
        hit = (s_home_still >= 2u);
        s_home_ms = 0u;
        s_home_pos = s_pos;
      }
      if (hit)
      {
        float home = P(SCP_P_HOME_OFFSET);
        s_mode = SCP_MODE_POSITION;
        Servo_SetPosition(home);
        s_target = home; /* その場(壁)で保持 */
        ResetLoops();
        s_spd_int = i_cmd;
      }
    }
  }
  if (!homing && PushingOut(i_cmd))
  {
    i_cmd = 0.0f;
  }
  s_i_cmd = i_cmd;

  /* 電流ループ */
  if ((s_mode == SCP_MODE_CURRENT) && (i_cmd == 0.0f))
  {
    s_cur_int = 0.0f;
    Output(0.0f); /* 0Aの指令は出力を止める(BLDCでチャタリングしないように) */
    return;
  }
  float err = i_cmd - s_cur;
  float integral = Clamp(s_cur_int + (P(SCP_P_CUR_KI) * err * dt), vlim);
  float v = (P(SCP_P_CUR_KP) * err) + integral;
  if (!((fabsf(v) >= vlim) && ((v * err) > 0.0f)))
  {
    s_cur_int = integral;
  }
  Output(Clamp((P(SCP_P_CUR_KP) * err) + s_cur_int, vlim));
}

/* BDC: 新しいサンプルが来ていれば電流を更新する(常時ローサイドONの相のシャントで測る) */
static void UpdateBdcCurrent(void)
{
  const CurrentSensorData_t *cur = CurrentSensor_GetData();
  if (cur->sample_seq == s_bdc_last_seq)
  {
    return;
  }
  s_bdc_last_seq = cur->sample_seq;
  if (!cur->is_valid)
  {
    return;
  }
  /* 正の電圧: A相PWM・B相ローサイドON。電流はA→モータ→Bで、Bのシャントの読みは負になる */
  int16_t duty = BrushedMotor_GetEffectiveDuty();
  float ma = (duty > 0) ? (-cur->current_b_a * 1000.0f) : ((duty < 0) ? (cur->current_a_a * 1000.0f) : 0.0f);
  s_bdc_cur_ma += ((int32_t)ma - s_bdc_cur_ma) >> BDC_CUR_FILTER_SHIFT;
}

/* 1msごとのカウントの履歴を記録する */
static void PushCounts(void)
{
  s_cnt_idx = (uint8_t)((s_cnt_idx + 1u) % (SPEED_WINDOW_MAX_MS + 1u));
  s_cnt_hist[s_cnt_idx] = MotorCounts();
  if (s_cnt_filled < SPEED_WINDOW_MAX_MS)
  {
    s_cnt_filled++;
  }
}

/* カウントの履歴から速度[モータrpm]を求める。区間はw0[ms]から始め、遅いときは延ばす */
static float CountSpeedRpm(uint32_t w)
{
  int32_t now = s_cnt_hist[s_cnt_idx];
  int32_t diff = 0;
  for (;;)
  {
    uint32_t n = (w > s_cnt_filled) ? s_cnt_filled : w;
    uint32_t back = (s_cnt_idx + (SPEED_WINDOW_MAX_MS + 1u) - n) % (SPEED_WINDOW_MAX_MS + 1u);
    diff = now - s_cnt_hist[back];
    w = n;
    if ((abs(diff) >= SPEED_MIN_COUNTS) || (w >= s_cnt_filled) || (w >= SPEED_WINDOW_MAX_MS))
    {
      break;
    }
    w *= 2u;
  }
  return (w == 0u) ? 0.0f : (((float)diff * 60000.0f) / ((float)w * s_cpm));
}

/* 起動音: BDC = スピーカーで ド↗ソ↗ド↗ソ。
 * BLDC = モータで ド↗ソ↗ド↗ソ↗ド、同時にスピーカーで長3度上(ミ・シ・ミ・シ・ミ)を重ねて和音にする */
#define STARTUP_NOTE_MS   120u
#define STARTUP_LAST_MS   250u
#define STARTUP_GAP_MS    15u
#define MOTOR_BEEP_VOLT   0.25f /* モータで鳴らすときの電圧[V](巻線0.1Ωで約2.5A以下) */
static const uint16_t s_startup_notes[5] = { 523u, 784u, 1047u, 1568u, 2093u };  /* C5 G5 C6 G6 C7 */
static const uint16_t s_startup_harmony[5] = { 659u, 988u, 1319u, 1976u, 2637u }; /* E5 B5 E6 B6 E7 */

void Servo_PlayStartupSound(void)
{
  bool bldc = (s_type == MOTOR_BLDC);
  uint8_t count = bldc ? 5u : 4u;
  float vbus = CurrentSensor_GetVbusMv() * 0.001f;
  uint16_t duty = (vbus > 5.0f) ? (uint16_t)(((MOTOR_BEEP_VOLT / vbus) * 1000.0f) + 0.5f) : 0u;
  Buzzer_Init();
  for (uint8_t i = 0u; i < count; i++)
  {
    uint32_t ms = (i == (count - 1u)) ? STARTUP_LAST_MS : STARTUP_NOTE_MS;
    Buzzer_SetTone(bldc ? s_startup_harmony[i] : s_startup_notes[i]);
    if (bldc && (duty > 0u))
    {
      BldcMotor_Beep(s_startup_notes[i], ms, duty); /* 鳴らし終わるまで戻らない */
    }
    else
    {
      HAL_Delay(ms);
    }
    Buzzer_SetTone(0u);
    HAL_Delay(STARTUP_GAP_MS);
  }
}

void Servo_Init(void)
{
  /* モータの種類は基板のスイッチ(PA5)で決める: HIGH = BLDC、LOW = BDC */
  s_type = (HAL_GPIO_ReadPin(Mode_GPIO_Port, Mode_Pin) == GPIO_PIN_SET) ? MOTOR_BLDC : MOTOR_BDC;
  s_cpm = P(SCP_P_ENC_CPR);
  s_enc_dir = P(SCP_P_ENC_DIR);
  s_gear = P(SCP_P_GEAR);
  s_out_dir = P(SCP_P_OUT_DIR);

  if (s_type == MOTOR_BLDC)
  {
    BldcMotor_Configure((uint32_t)P(SCP_P_POLE_PAIRS), s_cpm, (s_enc_dir > 0.0f) ? 1 : -1);
    BldcMotor_Init(); /* 全相Hi-Z */
  }
  else
  {
    BrushedMotor_Init(); /* 全FET OFF */
    s_origin_valid = true; /* BDCは起動時の位置が0 */
  }
  CurrentSensor_Init(); /* モータ非通電の状態で呼ぶ */
  HAL_Delay(20);
  CurrentSensor_ZeroCalibrate();
  s_last_tick = HAL_GetTick();
}

/* BLDC: アライメントの開始・完了と、保護による停止の検出 */
static void UpdateBldc(void)
{
  if (s_align_started && !BldcMotor_IsRunning())
  {
    /* 保護(過電流・nFAULT・電流センサ異常)で止まった */
    s_align_started = false;
    if (!s_estop)
    {
      s_fault = SCP_FAULT_OVERCURRENT;
    }
    EnterOff();
  }
  if (!s_align_started && (s_fault == SCP_FAULT_NONE) && !s_estop)
  {
    /* 起動時(と異常の解除後)に自動でアライメントする。非常停止中は待つ */
    float kv = P(SCP_P_MOTOR_KV);
    uint16_t per_krpm = (kv > 0.0f) ? (uint16_t)((1.0e6f / kv) / s_vbus) : 0u; /* 1000rpmの逆起電力[千分率] */
    BldcMotor_SetVoltagePerSpeed(0u, per_krpm);
    BldcMotor_StartTorqueControl(BLDC_TORQUE_DUTY_CAP);
    s_align_started = true;
  }
  if (s_align_started && BldcMotor_IsTorqueReady() && !s_aligned_once)
  {
    s_aligned_once = true;
    s_origin_valid = true;
    s_pos_offset = RawPositionDeg(); /* アライメントが終わった位置を0にする */
  }
  /* 電流の保護(Dutyを絞る)は電流ループの上限より少し上に置く */
  BldcMotor_SetTorqueLimit((uint32_t)(((P(SCP_P_CUR_LIMIT) * 1.3f) + 0.5f) * 1000.0f));
}

static void UpdateEstop(uint32_t now)
{
  bool watch = (P(SCP_P_ESTOP_WATCH) >= 0.5f) && !s_solo;
  bool estop = watch
               && (s_estop_stop_frame || (s_estop_tick == 0u) || ((now - s_estop_tick) > SCP_ESTOP_TIMEOUT_MS));
  /* READY: 止めるが、原点は覚えたまま・アライメントもする(非常停止とは違う) */
  bool no_drive = watch && !estop && !s_drive_frame;
  if (no_drive && !s_no_drive)
  {
    EnterOff();
  }
  s_no_drive = no_drive;
  if (estop && !s_estop)
  {
    EnterOff();
    if ((s_type == MOTOR_BLDC) && s_align_started && !BldcMotor_IsTorqueReady())
    {
      BldcMotor_Stop(); /* アライメントの途中なら止めて、解除後にやり直す */
      s_align_started = false;
    }
  }
  if (estop && !s_estop && s_estop_released_once && s_watch)
  {
    s_origin_valid = false; /* 非常停止が押された: 止まっている間に動かされても分からないので原点を無効にする */
  }
  s_estop_released_once = s_estop_released_once || !estop;
  s_estop = estop;
  s_watch = watch; /* 単独モードから戻ったときの「停止」は、押されたのとは数えない */
}

void Servo_Update(void)
{
  Encoder_Update();
  uint32_t now = HAL_GetTick();
  {
    float v = CurrentSensor_GetVbusMv() * 0.001f;
    s_vbus = (v < 1.0f) ? 12.0f : v; /* まだ測れていなければ12V */
  }
  UpdateEstop(now);

  if (s_type == MOTOR_BLDC)
  {
    UpdateBldc();
    s_cur = s_out_dir * ((float)BldcMotor_GetTorqueCurrentMa() * 0.001f);
  }
  else
  {
    UpdateBdcCurrent();
    s_cur = s_out_dir * ((float)s_bdc_cur_ma * 0.001f);
    if (GateDriver_IsFaulted())
    {
      s_fault = SCP_FAULT_OVERCURRENT;
    }
  }
  if (s_fault != SCP_FAULT_NONE)
  {
    s_mode = SCP_MODE_OFF;
  }

  uint32_t elapsed = now - s_last_tick;
  if (elapsed != 0u)
  {
    s_last_tick = now;
    s_pos = (float)(RawPositionDeg() - s_pos_offset);
    PushCounts();
    float motor_rpm = (s_type == MOTOR_BLDC) ? BldcMotor_GetMeasuredRpm() : CountSpeedRpm(10u);
    s_vel = (s_out_dir * motor_rpm) / s_gear;
    s_hvel += (((s_out_dir * CountSpeedRpm(2u)) / s_gear) - s_hvel) * 0.2f; /* 約5msでならす */

    float timeout = P(SCP_P_CMD_TIMEOUT_MS);
    if ((timeout > 0.0f) && (s_mode >= SCP_MODE_VOLTAGE) && (s_mode <= SCP_MODE_SPEED)
        && ((float)(now - s_cmd_tick) > timeout))
    {
      EnterOff(); /* 電圧・電流・速度の指令が途絶えた */
    }
    if (s_type == MOTOR_BDC)
    {
      /* BDCの過電流: 電流ループの上限を大きく超え続けたら止める */
      float oc = (P(SCP_P_CUR_LIMIT) * 1.5f) + 1.0f;
      s_bdc_oc_ms = (fabsf(s_cur) > oc) ? (s_bdc_oc_ms + elapsed) : 0u;
      if (s_bdc_oc_ms >= BDC_OVERCURRENT_MS)
      {
        s_fault = SCP_FAULT_OVERCURRENT;
        EnterOff();
      }
    }
    Control((float)((elapsed > 5u) ? 5u : elapsed) * 0.001f);
  }

  if (s_type == MOTOR_BLDC)
  {
    BldcMotor_Update(); /* 転流・電流の保護 */
  }
}

bool Servo_SetCommand(uint8_t mode, float value)
{
  s_cmd_tick = HAL_GetTick();
  if ((mode >= SCP_MODE_COUNT) || !isfinite(value))
  {
    return false;
  }
  if (mode == SCP_MODE_OFF)
  {
    if ((s_type == MOTOR_BDC) && GateDriver_IsFaulted())
    {
      /* DRV8323のフォルトはENABLEを入れ直すまで解除されない */
      /* (Lowが4〜40µsのパルスでフォルトを解除。1ms以上だとスリープに入る) */
      GateDriver_Disable();
      for (volatile uint32_t i = 0u; i < 500u; i++) { } /* 約20µs */
      GateDriver_Enable();
    }
    s_fault = SCP_FAULT_NONE; /* 異常の解除(BLDCは次のUpdateでアライメントし直す) */
    EnterOff();
    return true;
  }
  if ((s_fault != SCP_FAULT_NONE) || s_estop || s_no_drive
      || ((mode == SCP_MODE_VOLTAGE) && (s_type == MOTOR_BLDC))
      || ((mode == SCP_MODE_HAPTIC) && ((value < 0.0f) || (value > (float)SCP_HAPTIC_ALL)))
      || ((mode == SCP_MODE_HOMING) && (value == 0.0f))
      || ((mode == SCP_MODE_TRAJ) && ((value < 0.0f) || (value > 60000.0f))))
  {
    return false;
  }
  if (((mode == SCP_MODE_POSITION) || (mode == SCP_MODE_TRAJ)) && !s_origin_valid)
  {
    return false; /* 原点が決まっていない */
  }
  if (mode == SCP_MODE_TRAJ)
  {
    /* 新しい経路: 空にして開始を待つ。位置モードからなら参照位置から続ける */
    float ref = (s_mode == SCP_MODE_POSITION) ? s_ref_pos : s_pos;
    s_tq_head = 0u;
    s_tq_tail = 0u;
    s_traj_end_t = 0u;
    s_traj_t = 0u;
    s_traj_last_rx = false;
    s_traj_dropped = 0u;
    s_traj_max_err = 0.0f;
    s_traj_delay = (uint32_t)value;
    s_traj_state = SCP_TRAJ_WAITING;
    if (mode != s_mode)
    {
      float i_prev = s_i_cmd;
      float v_prev = s_v_out;
      ResetLoops();
      s_spd_int = i_prev;
      s_cur_int = v_prev;
    }
    s_ref_pos = ref;
    s_ref_vel = 0.0f;
    s_mode = mode;
    return true;
  }
  if (!TrajLive())
  {
    s_traj_state = SCP_TRAJ_IDLE;
  }
  if ((mode == SCP_MODE_HAPTIC) && (s_mode != SCP_MODE_HAPTIC))
  {
    s_center = s_pos;
    s_fly_vel = s_hvel;
  }
  if (mode != s_mode)
  {
    /* 出力が跳ねないよう、今の状態から始める */
    float i_prev = s_i_cmd;
    float v_prev = s_v_out;
    ResetLoops();
    s_spd_int = i_prev;
    s_cur_int = v_prev;
    s_home_ms = 0u;
    s_home_pos = s_pos;
    s_home_windows = 0u;
    s_home_still = 0u;
  }
  s_mode = mode;
  s_target = value;
  return true;
}

void Servo_OnEstopFrame(bool released, bool drive)
{
  s_estop_stop_frame = !released;
  s_drive_frame = released && drive;
  if (released)
  {
    uint32_t now = HAL_GetTick();
    s_estop_tick = (now == 0u) ? 1u : now;
  }
}

void Servo_SetSolo(bool on)
{
  if (on != s_solo)
  {
    EnterOff(); /* モードが変わるときは止めてから(前の指令で動き続けないように) */
  }
  s_solo = on;
}

bool Servo_IsBdc(void)
{
  return s_type == MOTOR_BDC;
}

bool Servo_IsSolo(void)
{
  return s_solo;
}

/* 制御基板の指示で止まって待っているか(非常停止・READY)。単独モードやESTOP_WATCH=0ではfalse */
bool Servo_IsWaiting(void)
{
  return s_estop || s_no_drive;
}

void Servo_SetPosition(float deg)
{
  s_center += deg - s_pos; /* 感触のバネの中心も同じだけずらす(同じ場所のまま) */
  s_pos_offset = RawPositionDeg() - (double)deg;
  s_origin_valid = true;
  s_pos = deg;
  s_ref_pos = deg; /* 位置モード中なら、その場を保持する */
  s_ref_vel = 0.0f;
  s_target = (s_mode == SCP_MODE_POSITION) ? deg : s_target;
}

bool Servo_IsOutputOff(void)
{
  return !s_output_on && !IsAligning();
}

float Servo_GetPositionDeg(void) { return s_pos; }
float Servo_GetSpeedRpm(void)    { return s_vel; }
float Servo_GetCurrentA(void)    { return s_cur; }
float Servo_GetVbusV(void)       { return s_vbus; }

uint8_t Servo_GetModeFlags(void)
{
  uint8_t f = s_mode;
  f |= s_origin_valid ? 0u : SCP_SF_NO_ORIGIN;
  f |= IsReady() ? SCP_SF_READY : 0u;
  f |= ((s_mode == SCP_MODE_POSITION) && s_settled) ? SCP_SF_SETTLED : 0u;
  f |= ((ServoParams_GetFlags() & SCP_PF_NEED_REBOOT) != 0u) ? SCP_SF_NEED_REBOOT : 0u;
  f |= (s_fault != SCP_FAULT_NONE) ? SCP_SF_FAULT : 0u;
  return f;
}

uint8_t Servo_GetFault(void)
{
  if (s_fault != SCP_FAULT_NONE)
  {
    return s_fault;
  }
  if (s_estop)
  {
    return SCP_FAULT_ESTOP;
  }
  if (IsAligning())
  {
    return SCP_FAULT_ALIGNING;
  }
  return s_no_drive ? SCP_FAULT_NOT_DRIVE : SCP_FAULT_NONE;
}
