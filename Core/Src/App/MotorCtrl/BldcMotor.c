/* このMCU(STM32G474CB)はデュアルバンク設定で、0x08000000から連続して使えるのは64KBまで。
 * Debugビルド(-O0)では全体が64KBを超えるため、このファイルだけサイズ最適化する
 * (正弦波駆動の16kHz割り込みも速くなる)。デバッガでのステップ実行は追いにくくなる */
#pragma GCC optimize ("Os")
#include "App/MotorCtrl/BldcMotor.h"
#include "App/MotorCtrl/GateDriver.h"
#include "App/Sensing/CurrentSensor.h"
#include "App/Sensing/Encoder.h"
#include "main.h"
#include "tim.h"
#include <math.h>
#include <stdlib.h>

/*
 * センサレス・エンコーダ未使用のオープンループ6ステップ矩形波駆動。
 * ロータ位置を実測しないため、
 *   1) アライメント: 1つの通電パターンを一定時間保持し、ロータを既知位置に引き込む
 *   2) 加速(ランプ): 転流間隔を徐々に短くしながらステートを進め、ロータを追従させる
 *   3) 定常回転: 目標の転流間隔を維持する
 * という順で回す。位置フィードバックが無いため、急加速や大きな負荷変動には
 * 弱い(脱調しうる)。まずは無負荷〜軽負荷での動作確認を想定している。
 *
 * 3x PWM ModeでのHブリッジ制御はBrushedMotor.cのコメントを参照。
 * 各ステートでは、1相をPWM(INHx=Duty, INLx=1)、1相をLow固定(INHx=0, INLx=1)、
 * 残り1相をHi-Z(INLx=0)にする。
 */

/*
 * ロータが止まった状態で一定Dutyを流し続けると、電流は(Duty×VM/巻線抵抗)に
 * 収束するまで増え続ける。巻線抵抗が低いモータでは、この値が非常に大きくなり
 * 得るため、ALIGN_DUTY/ALIGN_TIME_MSは安全側から少しずつ上げて調整すること。
 */
#define ALIGN_DUTY    20u    /* アライメント時のDuty比(2%、安全のため低め) */
#define ALIGN_TIME_MS 300u   /* アライメント保持時間(短めにして発熱・過電流の時間を抑える) */

/* 回転数指定。A2212(12N14P)のロータは14極(7極対)。回転数はモータ軸の値。
 * 1ステート当たりの時間[us] = 60e6 / (rpm * 極対数 * 6) = 10e6 / (rpm * 極対数)
 *   例: 500rpm → 2857us(旧END_STEP_MS=30msは約48rpm相当) */
/* 極対数・エンコーダのカウント数・向きはBldcMotor_Configure()で変えられる(初期値はA2212) */
static uint32_t s_pole_pairs = 7u;
#define MOTOR_POLE_PAIRS      s_pole_pairs
#define START_RPM             10u   /* 起動直後の回転数(旧START_STEP_MS=150ms ≒ 9.5rpm) */
#define TARGET_RPM_DEFAULT    500u  /* SetTargetRpm()を呼ばない場合の目標回転数 */
/* 旧実装はステート間隔を線形に縮めていたため、速度(=1/間隔)がランプ終盤で
 * 急激に跳ね上がり脱調の原因になっていた(END_STEP_MS=1msで完全脱調)。
 * 回転数そのものを線形に上げることで、加速度を一定に保つ。 */
#define RAMP_TIME_MS          4000u /* START_RPM→目標回転数までの加速にかける時間(デフォルト) */

/* オープンループ(Start())の転流はTIM7の更新割り込みで行う。mainループのポーリングでは
 * UART送信等で数十usのジッタが乗り、1ステップが約140us(10000rpm)になる高回転では脱調するため。
 * TIM7は16bitなので、1ステップが長い低速では分周を10us単位に切り替える。
 * 1ステップの時間[us] = 10e6 / (rpm × 極対数) */
#define COMM_TIMER_CLOCK_HZ    170000000u /* TIM7のクロック(APB1タイマクロック) */
#define COMM_TIMER_FINE_MAX_US 60000u     /* これ以下は1us単位、超えたら10us単位 */

/* オープンループでは、電流制限がDutyを逆起電力より下げると巻線にブレーキ(回生)電流が流れ、
 * 電流(絶対値)がさらに増えて電流制限がさらにDutyを下げる、という悪循環で脱調する
 * (実機: 1800rpm以降で電流が上限4Aに張り付き、10000rpm指令でDuty約21%まで崩れた)。
 * そこでRAMP/RUN中は、電流制限で下げられる下限を逆起電力分のこの割合[%]にする */
#define OPENLOOP_EMF_FLOOR_PCT     90u
/* それでも電流が上限を超え続ける場合は脱調(ロータが追従していない)とみなして停止する。
 * ハンチング中は電流が大きく揺れて瞬時値では「超え続ける」にならないため、
 * 時定数約20msで平滑化した電流で判定する */
#define OPENLOOP_OVERLIMIT_STOP_MS 300u
#define OPENLOOP_GUARD_FILTER_ALPHA 0.005f /* 10kHzサンプルで時定数 約20ms */

/*
 * オープンループの安定化(ハンチング抑制)。
 * 位置を見ないV/f駆動では、ロータが回転磁界に対して進んだり遅れたりを繰り返す振動
 * (ハンチング)が減衰せずに育ち、脱調する(実機: 1800rpmで無負荷なのに5A、4757rpmで15A)。
 * ロータが遅れて負荷角が増えると入力電力が増えるので、電力の変動分に比例して
 * 転流周波数を一時的に下げる(進んだら上げる)ことで、振動にダンピングを与える:
 *     回転数指令 = 加速カーブの回転数 - STAB_GAIN × (電力の変動分)
 * 電力 ≒ 電源電圧 × Duty × モータ電流 なので、電源電圧一定とみなし
 * 「Duty × モータ電流」(=電源側の電流[mA]相当)を使う。モータ電流はLow相の電流の符号反転
 * (相テストで、力行時にHigh相=+、Low相=-を確認済み)。
 * 変動分は2つのローパスの差で取り出す: 速い方(約2ms)で転流ごとのリプルを落とし、
 * 遅い方(約50ms)を引いて加速に必要な分などのゆっくりした変化を除く(残るのは約3〜80Hz)。
 */
#define STAB_FAST_ALPHA     0.05f   /* 10kHzで時定数 約2ms */
#define STAB_SLOW_ALPHA     0.002f  /* 10kHzで時定数 約50ms */
#define STAB_GAIN           0.3f    /* [rpm/mA]。0で安定化なし */
#define STAB_MAX_PCT        8.0f    /* 補正の上限[回転数指令の%] */
#define STAB_MAX_MIN_RPM    50.0f   /* 補正の上限の最小値[rpm](低速用) */

/*
 * V/fの電圧の自動合わせ込み(電流最小化の山登り)。
 * 巻線抵抗が約0.2Ωしかないため、印加電圧が逆起電力と0.3Vずれるだけで約1.5A余分に流れる
 * (実機: 無負荷1155rpmで平均2.8A)。KV・電源電圧の誤差を手で合わせ込むのは難しいので、
 * VSCALE_INTERVAL_MSごとにV/fの電圧倍率をVSCALE_STEPずつ動かし、平滑化した電流が
 * 増えたら向きを反転する。無負荷では電流が最小になる点 ≒ 印加電圧が逆起電力に合った点。
 * 始動用のブースト電圧(巻線抵抗に電流を流す分)は、回転が上がれば不要で、むしろ過電流の
 * 原因になるため、BOOST_FADE_RPMまでに0へ減らす。
 */
#define VSCALE_START_RPM    500u    /* これより上で合わせ込みを行う */
#define VSCALE_INTERVAL_MS  50u
#define VSCALE_STEP         0.01f
#define VSCALE_MIN          0.70f
#define VSCALE_MAX          1.30f
#define BOOST_FADE_RPM      1000u

/*
 * エンコーダ不使用の正弦波駆動(BldcMotor_StartSine())。
 * V/f(電圧と周波数を決め打ち)では、6ステップでも正弦波でも500〜600rpmで脱調した
 * (実機、12V。加速を1/5にしても同じ回転数)。巻線抵抗が0.1Ωと小さいモータのV/fは
 * 原理的に不安定になりやすく、電圧の見積りが少しずれるだけで数Aの誤差電流が流れる。そこで:
 *   1) 電流制御(I/f): 指令角度θcの座標(dq)で相電流をPI制御し、一定の大きさの電流ベクトルを
 *      回す。必要な電圧(逆起電力分)は電流ループが自動で出すので、KV・電源電圧の誤差によらない
 *   2) 角度推定: 逆起電力 e = v - R·i - jωL·i を指令座標で求めると、ロータ磁束の向き
 *      (=eの向き-90°)が分かる。電流ベクトルがロータ磁束より進んでいる角度λを使い、
 *         指令回転数 = 加速カーブの回転数 - LAMBDA_GAIN × λ
 *      として指令をロータに追従させる(ハンチング・脱調の抑制。無負荷ではλ≒0で釣り合う)
 *   3) 最高速度の自動探索: 電圧が飽和した/λが大きい/回転数のわりに逆起電力が小さい
 *      (=実際には回っていない)場合は加速を止めて少し戻す。結果として「制御できている
 *      最高回転数」に落ち着く
 * PWMは16kHz。TIM1の更新割り込みで電流を読み、次の周期のCCRを決める(CCRはプリロードで
 * 次の周期から効くため、1.5周期分先の角度で出力する)。電流はサンプリング時点でローサイドが
 * ONの相だけ読め、2相なら残り1相を3相の和=0から求める。
 */
#define SINE_PWM_ARR          10624u   /* 170MHz/(10624+1) = 16kHz */
#define SINE_TABLE_BITS       10u
#define SINE_TABLE_SIZE       (1u << SINE_TABLE_BITS)
#define SINE_SAMPLE_MARGIN_US 5u       /* 次の更新割り込みまでにADCのスキャンを終わらせる余裕 */
#define SINE_VALID_MARGIN_US  1u       /* ローサイドON後の安定待ち */
#define SINE_SUPPLY_V         12.0f    /* 電源電圧[V]の初期値。実際はPB2の実測値(s_supply_v)を使う */
#define SUPPLY_V_MIN          6.0f     /* 実測値の下限(電源断などで0近くを読んでもDutyが暴れないように) */
#define SUPPLY_V_MAX          60.0f
#define SINE_V_MAX            0.577f   /* 相電圧振幅の上限[電源電圧比](SVPWMの線形範囲) */
#define SINE_V_SAT            0.95f    /* 上限のこの割合を超えたら「電圧飽和」として加速を止める */
/* モータ定数(A2212 1000KV)。巻線抵抗は相当たり、インダクタンスは推定値(電流ループの
 * ゲインと逆起電力推定のωLの項にだけ使い、2倍ずれても大きな問題にならない) */
#define MOTOR_R_OHM           0.1f
#define MOTOR_L_H             25e-6f
/* 逆起電力の相電圧振幅[V/rpm] = 1/(KV×0.955×√3)(6ステップのKVの定義から換算) */
#define MOTOR_KE_V_PER_RPM    (1.0f / (1000.0f * 1.654f))
#define CUR_LOOP_BW_HZ        800.0f   /* 電流ループの帯域 */
#define SINE_I_REF_A          1.5f     /* 回す電流ベクトルの大きさ[A](相電流ピーク) */
#define SINE_ALIGN_MS         400u     /* 0rpmで電流を流してロータを引き込む時間 */
#define SINE_RAMP_RPM_S       300.0f   /* 加速の速さ[rpm/秒] */
/* λによる指令補正: [rpm/rad]。ロータへの追従の帯域 約20Hz(電気角125rad/s/rad)に相当 */
#define LAMBDA_GAIN_RPM       170.0f
#define LAMBDA_FILTER_ALPHA   0.1f     /* 16kHzで時定数 約0.6ms */
#define LAMBDA_MIN_RPM        600.0f   /* これ以下では逆起電力が小さく推定が当てにならない(補正しない) */
#define LAMBDA_FULL_RPM       1500.0f  /* ここで補正を最大にする(間は直線で増やす) */
/* λはトルクを出すための角度で、トルク ∝ 電流×sinλ。90°で最大、90°を超えると脱調する。
 * (実機: 無負荷1350rpmでも歯車等の負荷でλ≒50〜75°。最初は50°で加速を止めていて頭打ちになった) */
#define LAMBDA_HOLD_RAD       1.22f    /* 70°: これを超えたら加速を止める */
#define LAMBDA_BACK_RAD       1.48f    /* 85°: これを超えたら加速カーブを戻す */
#define LAMBDA_LOST_RAD       1.92f    /* 110°: これを超え続けたら脱調とみなして停止 */
/* 電流の自動調整: λがLAMBDA_TARGET_RADになるよう電流ベクトルの大きさを変える
 * (負荷が重ければ電流を増やしてトルクの余裕を保ち、軽ければ減らして発熱を抑える) */
#define LAMBDA_TARGET_RAD     0.70f    /* 40° */
#define SINE_I_ADAPT_A_S      2.0f     /* [A/秒/rad] */
#define SINE_I_MIN_A          1.0f
#define SINE_I_MAX_A          3.0f
#define EMF_LOST_RATIO        0.3f     /* 逆起電力が期待値のこの割合未満が続いたら「回っていない」 */
#define SINE_LOST_MS          200u
#define SINE_BACKOFF_RPM_S    100.0f   /* 電圧飽和・λ過大のときに加速カーブを戻す速さ */

/*
 * シャント電流によるセンサレスFOC(閉ループ)。
 * 上のI/f+λ補正は「指令の回転数で磁界を回し、ロータが付いて来るのを見張る」方式で、
 * 負荷で回転が落ちると指令だけが先に行って脱調する。市販のESCは逆起電力でロータ位置を見て
 * 転流するので負荷をかけても脱調しない。同じことを、シャント電流と印加電圧から推定した
 * ロータ角度(λ)で行う:
 *   1) PLL: 電流の向きがロータ磁束より常にFOC_LAMBDA_REF(90°=トルク最大)進むよう、
 *      指令の回転数をλの誤差のPIで決める。磁界の回転がロータに追従するので、
 *      負荷で回転が落ちても指令とロータがずれていかない。PLLの積分値=推定回転数
 *   2) 速度PI: 推定回転数と目標回転数の差から電流(=トルク)の大きさを決める。
 *      負荷で回転が落ちれば電流が増えて踏ん張る(FOC_I_MAX_Aまで)
 * 低速は逆起電力が小さく推定できないので、FOC_HANDOVER_RPMまではI/fで回し、そこで切り替える。
 * 回転が保てない(推定回転数がFOC_EXIT_RPM未満、逆起電力が小さい、λが大きく外れる)状態が
 * 続いたら停止し、自動再起動が有効ならSINE_RESTART_MS後にI/fから起動し直す(ESCと同じ)。
 */
/* 切り替え回転数。I/fは1900〜2000rpm付近で付いて来られなくなることがある(実機: 2000rpmで
 * 切り替えると3回とも直前に逆起電力が期待値の1/3まで落ちていて失敗した)ので、その手前で切り替える */
#define FOC_HANDOVER_RPM      1500.0f
/* 目標カーブが推定回転数よりこれ以上先に進まないようにする(加速が追いつかない時は待つ) */
#define FOC_RAMP_LEAD_RPM     300.0f
#define FOC_LAMBDA_REF        1.5708f  /* 90° */
#define FOC_LAMBDA_REF_RATE   1.0f     /* 切り替え時、λの目標をI/fの値から90°へ動かす速さ[rad/s] */
#define PLL_KI_RPM_S          5000.0f  /* PLLの積分ゲイン[rpm/s/rad](比例はLAMBDA_GAIN_RPM) */
#define FOC_SPEED_KP          0.002f   /* 速度PI [A/rpm] */
#define FOC_SPEED_KI          0.02f    /* [A/(rpm・s)] */
#define FOC_SPEED_FILTER      0.05f    /* 推定回転数の平滑化(1ms周期で時定数 約20ms) */
#define FOC_I_MIN_A           0.3f
#define FOC_I_MAX_A           5.0f
#define FOC_EXIT_RPM          900.0f   /* これを下回り続けたら回転を保てていないとみなす */
#define FOC_LOST_RAD          1.05f    /* λが目標から60°以上外れ続けたら脱調とみなす */
#define SINE_RESTART_MS       1000u

/* 電流フィードバック(トルク制御)。CurrentSensorはTIM1の周期(PWM同期)ごとに
 * 割り込みで値を更新するため、ここでの1サンプルは実際のPWM1周期分の電流を
 * 反映している。電流が上限を超えていたらDutyを少しずつ下げ、余裕があれば
 * 目標Dutyまで少しずつ戻す、という単純なフィードバックでトルク(電流)を制限する。 */
#define TORQUE_LIMIT_DEFAULT_MA 3000u /* デフォルトの電流上限[mA] */
/* 以下の「1サンプルごと」の値はPWM 10kHz(=10000サンプル/秒)前提。
 * 2.6kHz時代の 下げ8/上げ2 と時間当たりでほぼ同じ速さになるようにしている */
#define DUTY_FEEDBACK_STEP_DOWN 2u    /* 超過時、1サンプルごとに下げるDuty幅 */
#define DUTY_FEEDBACK_STEP_UP   1u    /* 余裕がある時、1サンプルごとに戻すDuty幅 */
/* 判定に使う電流のEMA(指数移動平均)。shift=3で直近サンプルを1/8の重みで反映
 * (時定数 約8サンプル=0.8ms)。単発のスパイクで判定がぶれないようにする */
#define CURRENT_FILTER_SHIFT    3
#define DUTY_FEEDBACK_MIN       20u   /* Dutyの下限(0まで下げず最低限のトルクを残す) */

/* 電流フィードバックが追いつかないレベルの異常(センサ異常やハード的な短絡等)に
 * 備えた最終防衛ライン。DRV8323のハードウェア過電流保護だけに頼らない
 * 二重の安全網として機能する。 */
#define EMERGENCY_CURRENT_LIMIT_MA 15000u
/* 転流(ステップ切り替え)直後やPWMのピークでADC読み取り値が瞬間的に
 * 跳ねることがある。単発の超過では止めず、これだけ連続して超過し
 * 続けた場合のみ本物の異常とみなして停止する(10kHzで20サンプル=2ms) */
#define OVERCURRENT_STRIKE_THRESHOLD 20u

/* ADC1の3ch分のスキャン時間[us](CurrentSensor.cのサンプリング247.5+変換12.5サイクル、
 * ADCクロック42.5MHzで1ch約6.1us×3)。サンプリング位置をローサイドON区間の
 * 中央に合わせるのに使う */
#define CURRENT_SCAN_TIME_US 19u

/*
 * エンコーダ(TIM3)を使った速度制御(BldcMotor_StartSpeedControl())。
 *   1) アライメント: ステップ5→ステップ0の順に保持してロータを既知の電気角に引き込み
 *      (1段だけだと、ロータがちょうど180°反対側にいた場合に動かない)、
 *      さらに電気角1周分を順方向・逆方向にゆっくり送って各ステップの停止位置を記録し、
 *      その平均を電気角の基準にする(下記SPEED_SWEEP_*参照)
 *   2) エンコーダ転流: エンコーダから求めた電気角に対し、60〜120°進んだ通電パターンを
 *      常に出力する。ロータ位置に追従して転流するので、負荷が変わっても脱調しない
 *   3) 速度PI: 実測回転数と目標回転数の差からDutyを決める
 * エンコーダ1回転 = 400カウント(100PPR×4逓倍)。モータを60rpmのオープンループで回し
 * 200cps(=モータ1回転200カウント)になることを実測で確認済み。
 * 電気角60°(1ステップ)当たりのカウント = 400 / (2 × 7極対 × 6) ≈ 4.8カウント */
static float s_counts_per_motor_rev = 200.0f; /* モータ1回転当たりのカウント数(4逓倍後) */
#define COUNTS_PER_MOTOR_REV       s_counts_per_motor_rev
/* s_stepsを0→1→2...と進めた向き(正転)でカウントが増えるなら1、減るなら-1。
 * オープンループ60rpmでカウントが増えることを実測済み。逆になっているとロータが
 * 逆向きに引かれて回らない/逆転するので、その場合は-1にすること。 */
/* 2026-12-09: A2212を付け直した後、スイープの順・逆の停止位置の差が1ステップ分(5.1カウント)になり、
 * 2A流しても回らなかった(正しければ摩擦分の1カウント未満)。相の配線順が変わって逆になっていたため-1 */
static int32_t s_enc_sign = -1;
#define ENCODER_SIGN               s_enc_sign
/* ロータ位置(1ステップ単位)に対して何ステップ進んだ通電パターンを出すか。
 * 2で電気角60〜120°先行(平均90°で最大トルク)になる */
#define COMMUTATION_LEAD_STEPS     2
#define SPEED_ALIGN_DUTY           40u  /* 速度制御用アライメントのDuty(相テストの30で約0.5〜1.2A) */
/* 1カウントは電気角12.6°に当たるため、1点保持のアライメントでは摩擦でロータが手前に
 * 止まったり、相ごとの抵抗差(実機ではB相経路の抵抗がA相の約5倍)で引き込み力が違ったり
 * するだけで、起動ごとに基準が数十°ずれていた(同じ条件で2400rpmに届く回と1200rpmで
 * 頭打ちになる回があった)。そこで電気角1周分を順方向に1ステップずつ送り、続けて逆方向に
 * 戻しながら、各ステップの停止位置と理論位置の差を平均する。摩擦による遅れは順・逆で
 * 向きが反対なので打ち消され、相ごとの差も平均され、小数カウントの精度で基準が求まる */
#define SPEED_SWEEP_HOLD_MS        80u  /* スイープ時の1ステップの保持時間 */
#define SPEED_SWEEP_POINTS         12u
#define COUNTS_PER_STEP            (s_counts_per_motor_rev / (float)(s_pole_pairs * 6u))
/* スイープで保持する位置(ステップ0からのステップ数)。最後はステップ0に戻る */
static const uint8_t s_sweep_pos[SPEED_SWEEP_POINTS] = { 1u, 2u, 3u, 4u, 5u, 6u, 5u, 4u, 3u, 2u, 1u, 0u };

/* 進角: エンコーダ位置の検出遅れ(mainループ周期)と巻線電流の立ち上がり遅れを補うため、
 * 「今の回転数でこの時間だけ先に進んだ位置」で通電パターンを決める。回転数に比例した
 * 角度になるので低速ではほぼ0、2400rpm(電気角1周期 約3.6ms)で効いてくる。
 * s_advance_usに初期値として入るので、実機ではSWDから書き換えて調整できる。
 * 2400rpm・無負荷で、同じ回転数を出すのに必要なDutyの実測:
 *   0us: 24.6%, 100us: 24.2%, 200us: 22.9%, 300us: 22.1%, 450us: 21.3%,
 *   600us: 上限35%でも2200rpmまでしか出ない(進みすぎてトルクが急に抜ける), 800us: 1960rpm
 * 450〜600usの間に急に回らなくなる崖があるため、余裕を取って300us(2400rpmで電気角30°)にしている */
#define SPEED_ADVANCE_US           300.0f
/* 時間で決めた進角は回転数に比例して大きくなり、5000rpmでは300usでも電気角約63°と崖を越える。
 * そこで角度の上限を電気角30°(=1ステップ60°の半分)とし、2400rpmより上では角度一定にする
 * (2400rpm以下は従来どおり時間で決まる) */
#define SPEED_ADVANCE_MAX_STEPS    0.5f

#define SPEED_CTRL_INTERVAL_MS     10u  /* 速度PIの評価周期 */
/* 回転数は「最後にエンコーダのカウントが変化した時刻」の差から求める。60rpmではモータ1回転
 * 200カウント→10msで約2カウントしか進まず、一定時間内のカウント差では量子化が粗すぎるため。
 * SPEED_CTRL_INTERVAL_MSごとに(最終エッジのカウント, 時刻)を記録しておき、
 * 最新から遡ってSPEED_MIN_SPAN_COUNTS以上カウントが進んだ記録までの差を使う。
 * 窓は「10ms以上、かつ8カウント以上」になり、60rpmで約40ms、2400rpmで10ms
 * (80カウント)。高速でもmainループの時間ジッタ(数十us)に対して窓が十分長い。
 * 8カウント=4逓倍の2周期分なので、低速でもA/B相のデューティ・位相のずれ
 * (エッジ間隔の不均一)が打ち消される */
#define SPEED_MIN_SPAN_COUNTS      8
#define SPEED_SNAPSHOTS            11u  /* 記録数(10周期=100msまで遡る) */
/* 最後のエッジからこれ以上経ったら、回転数を0とみなす */
#define SPEED_EDGE_TIMEOUT_US      200000u
/* BldcMotor_SetTargetRpm()で受け付ける目標回転数の上限 */
#define TARGET_RPM_MAX             12000u /* A2212 1000KV×12Vの無負荷理論値 */
/* PIゲイン。誤差[rpm]を入力、Duty[0〜BLDC_DUTY_MAX]を出力とする単位系。
 * A2212(1000KV)を12Vで回すとDuty 1(=0.1%=12mV)が無負荷で約12rpmに相当し
 * 非常に感度が高い。速度制御中はPIの出力(小数)をそのままCCRに換算して出力するので、
 * Dutyの整数刻みに縛られない。応答が遅ければKP/KIを上げ、回転数が振動するなら下げること。
 * s_speed_kp/s_speed_kiに初期値として入るので、実機ではSWDから書き換えて調整できる。
 * 60rpm・無負荷での実測(100ms区間の回転数の標準偏差):
 *   Kp=0.05/Ki=0.3: 9.3rpm, Kp=0.2/Ki=1: 4.2rpm, Kp=0.6〜1.0/Ki=2〜4: 2.0〜2.4rpm,
 *   Kp=1.6/Ki=8: 4.7rpm(Dutyが0まで振れ始める), Kp=2.4/Ki=12: 8.0rpm
 * 安定限界(Kp≒1.6)に対して2倍の余裕を取った値にしている */
#define SPEED_PI_KP                0.8f  /* [Duty/rpm] */
#define SPEED_PI_KI                4.0f  /* [Duty/(rpm・s)] */
/* 保護: 上限Dutyでもほとんど回らない(拘束)状態、または目標と逆向きに回る状態
 * (ENCODER_SIGNの設定ミス等)が続いたら停止する */
#define STALL_RPM                  5
#define STALL_DETECT_MS            2000u
#define REVERSE_RPM                30
#define REVERSE_DETECT_MS          500u

/*
 * トルク制御(BldcMotor_StartTorqueControl()、ハプティックノブ用)。
 * アライメントは速度制御と同じ。その後はBldcMotor_SetTorqueCommand()で与えた
 * 符号付きの電圧指令[Duty]を出力する。正なら電気角60〜120°先行(COMMUTATION_LEAD_STEPS)、
 * 負なら60〜120°遅れ(=先行+3ステップ、同じ2相を逆向きに通電)の通電パターンにするので、
 * ロータが止まっていても動いていても、どちら向きのトルクも出せる。
 * 3x PWMモードではPWMのOFF区間にローサイドがONになる(同期整流)ため、指令が0でも
 * 通電したままだと巻線が短絡され、手で回すと逆起電力で強いブレーキがかかる。そこで
 *   - |指令|がTORQUE_DEADBAND_DUTY未満の間は全相Hi-Zにして空転させる
 *   - 通電中は 指令 + 逆起電力分(回転数×V/fの傾き) の電圧を出し、逆起電力による
 *     ブレーキ電流を打ち消す(電流 ≒ 指令/巻線抵抗 になる)
 * 回転数の推定は最大100ms遅れるため、補償を強くしすぎると減速時に押し出す向き
 * (負の粘性)になって発振しうる。TORQUE_EMF_FF_GAINは1未満にしておくこと。
 */
#define TORQUE_DEADBAND_DUTY       1.0f
#define TORQUE_EMF_FF_GAIN         0.7f
/* 逆向きトルク時に先行させるステップ数(-1 ≡ +5)。COMMUTATION_LEAD_STEPSから3ずらした値 */
#define COMMUTATION_LAG_STEPS      (COMMUTATION_LEAD_STEPS + 3)

typedef enum
{
  BLDC_STATE_IDLE = 0,
  BLDC_STATE_ALIGN,
  BLDC_STATE_RAMP,
  BLDC_STATE_RUN,
  BLDC_STATE_HOLD, /* 診断用: 1つの通電パターンを保持し続ける(転流しない) */
  BLDC_STATE_SPEED, /* エンコーダ転流+速度PI制御 */
  BLDC_STATE_TORQUE, /* エンコーダ転流+符号付きトルク(電圧)指令 */
  BLDC_STATE_SINE,   /* オープンループ正弦波V/f(エンコーダ不使用) */
  BLDC_STATE_TONE,   /* 音を鳴らす(2つの逆向きの通電パターンを音の周波数で切り替える) */
} BldcState_t;

typedef struct
{
  uint32_t tim_channel;   /* INHxに対応するTIM1のチャンネル */
  GPIO_TypeDef *inl_port;
  uint16_t inl_pin;
} PhasePin_t;

enum { PHASE_A = 0, PHASE_B = 1, PHASE_C = 2 };

static const PhasePin_t s_phase[3] =
{
  { TIM_CHANNEL_3, INLA_GPIO_Port, INLA_Pin }, /* A: INHA */
  { TIM_CHANNEL_2, INLB_GPIO_Port, INLB_Pin }, /* B: INHB */
  { TIM_CHANNEL_1, INLC_GPIO_Port, INLC_Pin }, /* C: INHC */
};

typedef struct
{
  uint8_t high_phase; /* PWM(High)にする相 */
  uint8_t low_phase;  /* Low固定にする相 */
  uint8_t hiz_phase;  /* Hi-Zにする相 */
} CommutationStep_t;

/* 標準的な6ステップ通電シーケンス(A->B->C->A->...と60度ずつ進む) */
static const CommutationStep_t s_steps[6] =
{
  { PHASE_A, PHASE_B, PHASE_C },
  { PHASE_A, PHASE_C, PHASE_B },
  { PHASE_B, PHASE_C, PHASE_A },
  { PHASE_B, PHASE_A, PHASE_C },
  { PHASE_C, PHASE_A, PHASE_B },
  { PHASE_C, PHASE_B, PHASE_A },
};

static BldcState_t s_state = BLDC_STATE_IDLE;
static uint32_t s_state_start_tick = 0u;
static volatile uint32_t s_isr_rpm = START_RPM; /* TIM7割り込みが次の転流間隔に使う回転数 */
static uint32_t s_ramp_time_ms = RAMP_TIME_MS;
/* 2段階加速: s_slow_from_rpmより上ではs_slow_rate_rpm_s[rpm/秒]でゆっくり加速する(0で無効) */
static uint32_t s_slow_from_rpm = 0u;
static uint32_t s_slow_rate_rpm_s = 0u;
static uint32_t s_overlimit_start_tick = 0u;
static bool     s_overlimit = false;
static uint32_t s_openloop_fault_count = 0u;
static float    s_guard_current_ma = 0.0f;  /* 脱調判定用の平滑化した電流(絶対値) */
static float    s_stab_fast = 0.0f;         /* 安定化: 電力(電源電流相当mA)の速いローパス */
static float    s_stab_slow = 0.0f;         /* 同 遅いローパス */
static float    s_stab_delta_rpm = 0.0f;    /* 診断用: 直近の周波数補正[rpm] */
static float    s_stab_gain = STAB_GAIN;    /* SWDから書き換えて調整できるようにしておく */
static volatile float s_vf_scale = 1.0f;    /* V/fの電圧倍率(電流最小化で自動調整) */
static float    s_vscale_dir = -1.0f;       /* 次に動かす向き(まず下げてみる) */
static float    s_vscale_last_current = 0.0f;
static uint32_t s_vscale_last_tick = 0u;

static float    s_sine_table[SINE_TABLE_SIZE];
static bool     s_sine_table_ready = false;
static volatile uint32_t s_sine_phase = 0u;   /* 指令の電気角(2^32で1周) */
static uint32_t s_sine_out_phase = 0u;        /* 今の周期の出力に使った角度(電流の座標変換用) */
static volatile float s_sine_ramp_rpm = 0.0f; /* 加速カーブの回転数(mainループが進める) */
static volatile float s_sine_rpm = 0.0f;      /* 実際の指令回転数(λ補正込み) */
static float    s_sine_i_ref = SINE_I_REF_A;  /* SWDから調整用 */
static volatile float s_supply_v = SINE_SUPPLY_V; /* 電源電圧[V](BldcMotor_Update()で実測値に更新) */
static float    s_sine_vd = 0.0f;             /* 電流PIの出力電圧[V](指令座標) */
static float    s_sine_vq = 0.0f;
static float    s_sine_id = 0.0f;             /* 診断用: 指令座標の電流[A] */
static float    s_sine_iq = 0.0f;
static float    s_sine_emf = 0.0f;            /* 診断用: 推定逆起電力の大きさ[V] */
static volatile float s_sine_lambda = 0.0f;   /* 平滑化したλ[rad] */
static volatile bool s_sine_vsat = false;     /* 電圧飽和中 */
static float    s_sine_max_rpm = 0.0f;        /* 診断用: 到達した最高の指令回転数 */
static uint32_t s_sine_ccr_now[3];            /* この周期で効いているCCR */
static uint32_t s_sine_ccr_next[3];           /* 次の周期から効くCCR */
static uint32_t s_sine_sample_at = 0u;
static uint32_t s_sine_last_seq = 0u;
static uint32_t s_sine_strikes = 0u;          /* 過電流の連続回数 */
static uint32_t s_sine_invalid_strikes = 0u;
static volatile bool s_sine_fault = false;    /* 割り込みが検知した保護停止要求 */
static uint32_t s_sine_lost_ms = 0u;
static uint32_t s_sine_last_tick = 0u;
static volatile bool  s_foc = false;          /* センサレスFOC(閉ループ)中 */
static volatile float s_pll_rpm = 0.0f;       /* PLLの推定回転数[rpm] */
static volatile float s_foc_lambda_ref = FOC_LAMBDA_REF;
static float    s_foc_rpm_filt = 0.0f;        /* 平滑化した推定回転数 */
static float    s_foc_speed_int = 0.0f;       /* 速度PIの積分[A] */
static bool     s_sine_auto_restart = false;
static bool     s_sine_restart_pending = false;
static uint32_t s_sine_restart_tick = 0u;
static uint32_t s_sine_restart_count = 0u;    /* 診断用: 自動再起動した回数 */
/*
 * 回しながら音を鳴らす(BldcMotor_SetSineTone)。
 * 最初は正弦波の電流を指令座標のd軸に重ねていたが、電流は指令どおり流れていた(実測)のに
 * 音がまったく聞こえなかった。正弦波は耳に聞こえやすい1〜4kHzの倍音が無く、d軸はトルクの
 * 揺れ(=振動)に一部しか効かないため。そこで:
 *   - 倍音の多い矩形波の「電圧」を重ねる(ESCの起動音と同じく、よく聞こえる)
 *   - 向きは推定したロータのq軸方向(トルクの揺れが最大になる向き)にする
 *   - 流れる音の電流は巻線のR-Lモデルで計算し、電流制御の指令と逆起電力の推定から差し引く
 *     (電流制御が音を打ち消したり、角度推定が音で乱れたりしないように)
 * 音の周波数で振れるだけなので平均トルクは0で、回転は乱れない(ロータは数百Hzには付いて来られない)。
 */
static volatile float s_tone_volt = 0.0f;     /* 音の矩形波電圧の振幅[V](0で無音) */
static volatile float s_tone_freq_hz = 0.0f;
static uint32_t s_tone_phase = 0u;
static float    s_tone_vd = 0.0f;             /* 次の周期に出す音の電圧[V](指令座標) */
static float    s_tone_vq = 0.0f;
static float    s_tone_id = 0.0f;             /* R-Lモデルで計算した、次の周期の音の電流[A] */
static float    s_tone_iq = 0.0f;
static uint32_t s_sine_valid_count = 0u;      /* 診断用: 電流が求まったサンプル数 */
static uint32_t s_target_rpm = TARGET_RPM_DEFAULT;
static uint32_t s_command_rpm = 0u;   /* 現在の転流間隔に対応する回転数 */
static uint8_t  s_step_index = 0u;
static uint16_t s_run_duty = 0u;      /* 目標Duty(V/f有効時は回転数に応じて毎転流更新) */
static uint16_t s_duty_cap = BLDC_DUTY_MAX; /* V/f有効時の目標Dutyの上限(Start()の引数) */
static uint16_t s_vf_boost_duty = 0u;       /* V/f: 0rpmでのDuty(巻線抵抗分の電圧) */
static uint16_t s_vf_duty_per_krpm = 0u;    /* V/f: 1000rpm当たりに足すDuty。0ならV/f無効 */
static uint16_t s_effective_duty = 0u; /* 電流フィードバック後の実効Duty(ApplyStepに渡す値) */
static uint32_t s_torque_limit_ma = TORQUE_LIMIT_DEFAULT_MA;
static int32_t  s_peak_current_ma = 0;
static int32_t  s_filtered_current_ma = 0; /* Low相電流のEMA[mA](電流制限・過電流判定用) */
static uint32_t s_fault_count = 0u;
static uint32_t s_overcurrent_count = 0u;
static uint32_t s_overcurrent_strikes = 0u;
static uint32_t s_invalid_sample_strikes = 0u;
static uint32_t s_last_checked_sample_seq = 0u;

static bool     s_speed_control = false;  /* true: StartSpeedControl()で開始した */
static uint8_t  s_align_stage = 0u;       /* 速度制御用アライメントの段(0:ステップ5, 1:ステップ0, 2〜:スイープ) */
static float    s_align_sum_fwd = 0.0f;   /* スイープ順方向の(停止位置-理論位置)の合計[カウント] */
static float    s_align_sum_bwd = 0.0f;   /* 同 逆方向 */
/* 電気角の基準(ステップ0の位置、ENCODER_SIGNを掛けたカウント)。整数部と小数部に分けて持つ */
static int32_t  s_align_count = 0;
static float    s_align_frac = 0.0f;
static float    s_align_lag_counts = 0.0f; /* 診断用: 順方向と逆方向の停止位置の差/2(摩擦による遅れ) */
static uint32_t s_applied_ccr = 0u;       /* 速度制御中、最後にApplyStepCcr()したCCR */
static float    s_speed_duty_cmd = 0.0f;  /* 速度PIの出力Duty(小数、0〜s_duty_cap) */
static int32_t  s_last_edge_count = 0;    /* 最後にカウントが変化した時の値 */
static uint32_t s_last_edge_us = 0u;      /* その時刻[us] */
/* SPEED_CTRL_INTERVAL_MSごとの(最終エッジのカウント, 時刻)の記録(リングバッファ) */
static int32_t  s_snap_count[SPEED_SNAPSHOTS];
static uint32_t s_snap_time_us[SPEED_SNAPSHOTS];
static uint8_t  s_snap_head = 0u;         /* 最新の記録の位置 */
static uint8_t  s_snap_filled = 0u;       /* 有効な記録数 */
static float    s_measured_rpm = 0.0f;    /* 実測回転数[rpm](進角の計算用) */
static float    s_advance_us = SPEED_ADVANCE_US;
static uint32_t s_last_speed_ctrl_tick = 0u;
static float    s_speed_kp = SPEED_PI_KP;
static float    s_speed_ki = SPEED_PI_KI;
static float    s_speed_integral = 0.0f;  /* 速度PIの積分項[Duty] */
static int32_t  s_measured_rpm_x10 = 0;   /* 実測回転数[0.1rpm](モータ軸) */
static uint32_t s_stall_ms = 0u;
static uint32_t s_reverse_ms = 0u;
static uint32_t s_speed_fault_count = 0u;

static bool     s_torque_control = false; /* true: アライメント後にTORQUE状態へ入る */
static float    s_torque_cmd = 0.0f;      /* 符号付きトルク指令[Duty] */
static bool     s_torque_hiz = true;      /* TORQUE状態で全相Hi-Z(空転)中 */
static int32_t  s_torque_origin = 0;      /* TORQUE状態に入った時のエンコーダカウント */
static bool     s_torque_negative = false; /* TORQUE状態で負トルク側(遅角)の通電パターンを使っている */
static int32_t  s_torque_current_ma = 0;  /* TORQUE状態のトルク電流[mA](符号付き、EMA) */

static void RecordEncoderEdge(void);
static float CalcMeasuredRpm(void);

/* 指定ステートの通電パターンを出力する。
 * 貫通短絡は生じない(3xモードでは異なる相のFETが同時ONでも問題ない)が、
 * Hi-Zにする相を先にOFFにしてから通電相をONにすることで余分な通電を避ける。 */
static void ApplyStepCcr(uint8_t step_index, uint32_t ccr)
{
  const CommutationStep_t *step = &s_steps[step_index % 6u];
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);

  for (uint8_t i = 0u; i < 3u; i++)
  {
    uint32_t value = (i == step->high_phase) ? ccr : 0u;
    __HAL_TIM_SET_COMPARE(&htim1, s_phase[i].tim_channel, value);
  }
  /* 電流サンプリング(3ch分のスキャン)がハイサイドOFF(ローサイドON)区間の
   * 中央に収まるよう、スキャン時間分だけ手前から開始する */
  uint32_t off_counts = period - ccr;
  uint32_t scan_counts = CURRENT_SCAN_TIME_US * (SystemCoreClock / 1000000u);
  uint32_t sample_at = (off_counts > scan_counts) ? (ccr + ((off_counts - scan_counts) / 2u)) : (ccr + 1u);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, sample_at);

  HAL_GPIO_WritePin(s_phase[step->hiz_phase].inl_port, s_phase[step->hiz_phase].inl_pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(s_phase[step->high_phase].inl_port, s_phase[step->high_phase].inl_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(s_phase[step->low_phase].inl_port, s_phase[step->low_phase].inl_pin, GPIO_PIN_SET);
}

static void ApplyStep(uint8_t step_index, uint16_t duty)
{
  uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);
  ApplyStepCcr(step_index, ((uint32_t)duty * (period + 1u)) / BLDC_DUTY_MAX);
}

static void AllPhasesOff(void)
{
  for (uint8_t i = 0u; i < 3u; i++)
  {
    __HAL_TIM_SET_COMPARE(&htim1, s_phase[i].tim_channel, 0u);
    HAL_GPIO_WritePin(s_phase[i].inl_port, s_phase[i].inl_pin, GPIO_PIN_RESET);
  }
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, __HAL_TIM_GET_AUTORELOAD(&htim1) / 2u);
}

/* 500rpmでは1ステートが約2.9msとなりHAL_GetTick()の1ms分解能では粗すぎるため、
 * HAL_GetTick()[ms]とSysTickのカウンタ値(1ms内の経過)を組み合わせてus単位の時刻を得る。
 * 以前はDWTサイクルカウンタを使っていたが、デバッガ(ST-LINK)の接続/切断で
 * DEMCR.TRCENAが書き換えられるとカウンタが止まり、転流が1回目で止まって
 * ロータが保持されたまま回らなくなる恐れがあるため、SysTickに変更した。
 * tick*1000はuint32で約71分ごとにラップするが、mod 2^32で連続するので差分比較で問題ない。
 * mainループ(スレッドモード)からのみ呼ぶこと(SysTick割り込みが保留のまま読む状況を避けるため)。 */
static uint32_t MicrosNow(void)
{
  uint32_t tick;
  uint32_t val;
  do
  {
    tick = HAL_GetTick();
    val = SysTick->VAL;
  } while (tick != HAL_GetTick()); /* 読み取り中に1ms境界を跨いだら読み直す */

  uint32_t load = SysTick->LOAD + 1u; /* 1ms当たりのカウント数(ダウンカウンタ) */
  return (tick * 1000u) + (((load - 1u - val) * 1000u) / load);
}

/* 加速中の回転数を計算する。START_RPMから目標回転数までs_ramp_time_msで線形に加速する。
 * 2段階加速が有効なら、s_slow_from_rpmに達した後はs_slow_rate_rpm_sでゆっくり加速する */
static uint32_t CalcRampRpm(uint32_t elapsed_ms)
{
  if (s_target_rpm <= START_RPM)
  {
    return s_target_rpm;
  }
  uint64_t span = (uint64_t)(s_target_rpm - START_RPM);
  uint64_t rpm = START_RPM + ((span * elapsed_ms) / s_ramp_time_ms);
  if ((s_slow_rate_rpm_s > 0u) && (s_slow_from_rpm > START_RPM) && (rpm > s_slow_from_rpm))
  {
    /* 速い加速でs_slow_from_rpmに達した時刻からの経過時間でゆっくり加速する */
    uint64_t t1_ms = (((uint64_t)(s_slow_from_rpm - START_RPM)) * s_ramp_time_ms) / span;
    rpm = s_slow_from_rpm + ((((uint64_t)elapsed_ms - t1_ms) * s_slow_rate_rpm_s) / 1000u);
  }
  return (rpm >= s_target_rpm) ? s_target_rpm : (uint32_t)rpm;
}

/* 回転数[rpm]から1ステート当たりの時間[us]を求める */
static uint32_t RpmToStepIntervalUs(uint32_t rpm)
{
  if (rpm == 0u)
  {
    rpm = 1u;
  }
  return 10000000u / (rpm * MOTOR_POLE_PAIRS);
}

/* V/f: 回転数に応じた目標Dutyを求める(逆起電力は回転数に比例するため) */
static uint16_t CalcVfDuty(uint32_t rpm)
{
  /* ブーストは0rpmで100%、BOOST_FADE_RPMで0% */
  uint32_t boost = (rpm >= BOOST_FADE_RPM) ? 0u : ((uint32_t)s_vf_boost_duty * (BOOST_FADE_RPM - rpm)) / BOOST_FADE_RPM;
  float emf = ((float)s_vf_duty_per_krpm * (float)rpm * s_vf_scale) / 1000.0f;
  uint32_t duty = boost + (uint32_t)(emf + 0.5f);
  return (uint16_t)((duty > s_duty_cap) ? s_duty_cap : duty);
}

/* V/fの電圧倍率を、平滑化した電流が減る向きへ少しずつ動かす(RAMP/RUN中のmainループ) */
static void UpdateVfScale(uint32_t now, uint32_t rpm)
{
  if ((now - s_vscale_last_tick) < VSCALE_INTERVAL_MS)
  {
    return;
  }
  s_vscale_last_tick = now;
  if (rpm < VSCALE_START_RPM)
  {
    s_vscale_last_current = s_guard_current_ma;
    return;
  }
  if (s_guard_current_ma > s_vscale_last_current)
  {
    s_vscale_dir = -s_vscale_dir; /* 前回動かしたら電流が増えた: 逆向きへ */
  }
  s_vscale_last_current = s_guard_current_ma;
  float scale = s_vf_scale + (s_vscale_dir * VSCALE_STEP);
  s_vf_scale = (scale < VSCALE_MIN) ? VSCALE_MIN : ((scale > VSCALE_MAX) ? VSCALE_MAX : scale);
}

/* CCR1〜3のプリロードの有効/無効。有効だとCCRの書き換えが次のPWM周期(最大100us後)まで
 * 反映されず、INLx(GPIO、即時)と食い違う。高回転のオープンループでは1ステップが約140usしか
 * ないので、無効にして転流と同時にDutyを切り替える */
static void SetCcrPreload(bool enable)
{
  if (enable)
  {
    htim1.Instance->CCMR1 |= (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
    htim1.Instance->CCMR2 |= TIM_CCMR2_OC3PE;
  }
  else
  {
    htim1.Instance->CCMR1 &= ~(TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE);
    htim1.Instance->CCMR2 &= ~TIM_CCMR2_OC3PE;
  }
}

/* 次の転流までの時間をTIM7に設定する(PSC/ARRはどちらもバッファ付きで、次の更新から効く) */
static void CommTimer_SetInterval(uint32_t interval_us)
{
  uint32_t psc_us = (interval_us > COMM_TIMER_FINE_MAX_US) ? 10u : 1u;
  uint32_t ticks = interval_us / psc_us;
  if (ticks > 65535u)
  {
    ticks = 65535u;
  }
  else if (ticks < 2u)
  {
    ticks = 2u;
  }
  TIM7->PSC = ((COMM_TIMER_CLOCK_HZ / 1000000u) * psc_us) - 1u;
  TIM7->ARR = ticks - 1u;
}

static void CommTimer_Stop(void)
{
  TIM7->CR1 &= ~TIM_CR1_CEN;
  TIM7->DIER &= ~TIM_DIER_UIE;
  TIM7->SR = 0u;
  NVIC_ClearPendingIRQ(TIM7_DAC_IRQn);
}

/* 最初の転流をfirst_interval_us後に起こし、以降は割り込みごとに転流する */
static void CommTimer_Start(uint32_t first_interval_us)
{
  __HAL_RCC_TIM7_CLK_ENABLE();
  CommTimer_Stop();
  TIM7->CR1 = TIM_CR1_ARPE;
  CommTimer_SetInterval(first_interval_us);
  TIM7->EGR = TIM_EGR_UG; /* PSC/ARRを即座に反映させる */
  TIM7->SR = 0u;
  TIM7->CNT = 0u;
  NVIC_SetPriority(TIM7_DAC_IRQn, 1u); /* ADC(電流サンプル)より低く */
  NVIC_EnableIRQ(TIM7_DAC_IRQn);
  TIM7->DIER = TIM_DIER_UIE;
  TIM7->CR1 |= TIM_CR1_CEN;
}

/* 転流: 1ステート進め、次の転流までの時間を予約する */
void TIM7_DAC_IRQHandler(void)
{
  TIM7->SR = ~TIM_SR_UIF;
  if (s_state == BLDC_STATE_TONE)
  {
    /* ステップ0(A→B)とステップ3(B→A)を交互に: 巻線に音の周波数の交流電流が流れる */
    s_step_index = (s_step_index == 0u) ? 3u : 0u;
    ApplyStep(s_step_index, (s_effective_duty > s_run_duty) ? s_run_duty : s_effective_duty);
    return;
  }
  if ((s_state != BLDC_STATE_RAMP) && (s_state != BLDC_STATE_RUN))
  {
    return;
  }
  uint32_t rpm = s_isr_rpm;
  if (s_vf_duty_per_krpm > 0u)
  {
    s_run_duty = CalcVfDuty(rpm); /* s_effective_duty側の追従はmainループで行う */
  }
  uint16_t duty = (s_effective_duty > s_run_duty) ? s_run_duty : s_effective_duty;
  s_command_rpm = rpm;
  s_step_index = (uint8_t)((s_step_index + 1u) % 6u);
  ApplyStep(s_step_index, duty);
  CommTimer_SetInterval(RpmToStepIntervalUs(rpm));
}

/* 正弦波: 電気角[2^32で1周]の正弦・余弦 */
static float SineAt(uint32_t phase)
{
  return s_sine_table[phase >> (32u - SINE_TABLE_BITS)];
}

static float CosAt(uint32_t phase)
{
  return SineAt(phase + 1073741824u); /* +90° */
}

static float WrapPi(float a)
{
  while (a > 3.14159265f)
  {
    a -= 6.28318531f;
  }
  while (a < -3.14159265f)
  {
    a += 6.28318531f;
  }
  return a;
}

/* この周期のサンプルから相電流[A]を求める。求まらなければfalse(TIM1割り込み内) */
static bool SineReadCurrents(float i_a[3])
{
  const CurrentSensorData_t *cur = CurrentSensor_GetData();
  if (cur->sample_seq == s_sine_last_seq)
  {
    return false; /* ADCのスキャンがまだ終わっていない */
  }
  s_sine_last_seq = cur->sample_seq;
  if (!cur->is_valid)
  {
    if (++s_sine_invalid_strikes >= OVERCURRENT_STRIKE_THRESHOLD)
    {
      s_overcurrent_count++;
      s_sine_fault = true;
    }
    return false;
  }
  s_sine_invalid_strikes = 0u;

  uint32_t valid_limit = s_sine_sample_at - (SINE_VALID_MARGIN_US * (SystemCoreClock / 1000000u));
  i_a[0] = cur->current_a_a;
  i_a[1] = cur->current_b_a;
  i_a[2] = cur->current_c_a;
  uint8_t valid = 0u;
  int8_t invalid_phase = -1;
  for (uint8_t k = 0u; k < 3u; k++)
  {
    if (s_sine_ccr_now[k] <= valid_limit)
    {
      valid++;
    }
    else
    {
      invalid_phase = (int8_t)k;
    }
  }
  if (valid < 2u)
  {
    return false; /* サンプリング時点でローサイドがONの相が足りない */
  }
  if (valid == 2u)
  {
    float sum = 0.0f;
    for (uint8_t k = 0u; k < 3u; k++)
    {
      if ((int8_t)k != invalid_phase)
      {
        sum += i_a[k];
      }
    }
    i_a[invalid_phase] = -sum;
  }
  s_sine_valid_count++;

  /* 過電流保護(シャントの読み = 相に流れ込む向きの電流) */
  float peak_ma = 0.0f;
  for (uint8_t k = 0u; k < 3u; k++)
  {
    float a = fabsf(i_a[k]) * 1000.0f;
    peak_ma = (a > peak_ma) ? a : peak_ma;
  }
  s_filtered_current_ma += ((int32_t)peak_ma - s_filtered_current_ma) >> CURRENT_FILTER_SHIFT;
  s_peak_current_ma = s_filtered_current_ma;
  s_guard_current_ma += OPENLOOP_GUARD_FILTER_ALPHA * (peak_ma - s_guard_current_ma);
  if ((uint32_t)s_filtered_current_ma >= EMERGENCY_CURRENT_LIMIT_MA)
  {
    if (++s_sine_strikes >= OVERCURRENT_STRIKE_THRESHOLD)
    {
      s_overcurrent_count++;
      s_sine_fault = true;
    }
  }
  else
  {
    s_sine_strikes = 0u;
  }
  return true;
}

/* 正弦波: 電流制御・角度推定・指令角度の更新・次の周期のCCR(TIM1割り込み内) */
__attribute__((unused)) /* CAN_SERVO_MODEでは呼ばれない */
static void SineIsr(void)
{
  for (uint8_t k = 0u; k < 3u; k++)
  {
    s_sine_ccr_now[k] = s_sine_ccr_next[k];
  }
  float pwm_hz = (float)SystemCoreClock / (float)(SINE_PWM_ARR + 1u);
  float ts = 1.0f / pwm_hz;
  float rpm = s_sine_rpm;
  float we = (rpm * (float)MOTOR_POLE_PAIRS * 6.28318531f) / 60.0f; /* 電気角速度[rad/s] */

  /* 音: 今測る周期に出していた音の電圧・電流(モデル)を控え、次の周期の分を決める */
  float tone_vd_meas = s_tone_vd;
  float tone_vq_meas = s_tone_vq;
  float tone_id_meas = s_tone_id;
  float tone_iq_meas = s_tone_iq;
  {
    float volt = s_tone_volt;
    float tone_freq = s_tone_freq_hz;
    float vd_t = 0.0f;
    float vq_t = 0.0f;
    if ((volt > 0.0f) && (tone_freq > 0.0f))
    {
      s_tone_phase += (uint32_t)(tone_freq * ts * 4294967296.0f);
      float sq = ((s_tone_phase & 0x80000000u) != 0u) ? -volt : volt; /* 矩形波 */
      /* ロータのq軸の向き(指令座標で 180°-λ) */
      float lam = s_sine_lambda;
      vd_t = -sq * cosf(lam);
      vq_t = sq * sinf(lam);
    }
    s_tone_vd = vd_t;
    s_tone_vq = vq_t;
    /* 巻線のR-Lモデル(1周期分の厳密な離散化)で、次の周期の終わりの音の電流を求める */
    float decay = expf(-(MOTOR_R_OHM / MOTOR_L_H) * ts);
    s_tone_id = (vd_t / MOTOR_R_OHM) + ((s_tone_id - (vd_t / MOTOR_R_OHM)) * decay);
    s_tone_iq = (vq_t / MOTOR_R_OHM) + ((s_tone_iq - (vq_t / MOTOR_R_OHM)) * decay);
  }

  float i_abc[3];
  if (SineReadCurrents(i_abc))
  {
    /* Clarke(振幅不変) → 今の周期の出力角度でPark */
    float i_al = i_abc[0];
    float i_be = (i_abc[1] - i_abc[2]) / 1.7320508f;
    float c = CosAt(s_sine_out_phase);
    float sn = SineAt(s_sine_out_phase);
    float id = (i_al * c) + (i_be * sn);
    float iq = (-i_al * sn) + (i_be * c);
    s_sine_id = id;
    s_sine_iq = iq;

    /* 逆起電力の推定(この周期に出していた電圧で) */
    /* 音の成分(L·di/dt = 音の電圧 - R·音の電流)は差し引く */
    float ed = s_sine_vd - (MOTOR_R_OHM * id) + (we * MOTOR_L_H * iq) - (tone_vd_meas - (MOTOR_R_OHM * tone_id_meas));
    float eq = s_sine_vq - (MOTOR_R_OHM * iq) - (we * MOTOR_L_H * id) - (tone_vq_meas - (MOTOR_R_OHM * tone_iq_meas));
    s_sine_emf = sqrtf((ed * ed) + (eq * eq));
    /* λ = 電流の向き - ロータ磁束の向き(= eの向き - 90°) */
    /* 音の電流はロータを動かさない速さで振れているので、電流の向きからは除いておく */
    float lambda = WrapPi(atan2f(iq - tone_iq_meas, id - tone_id_meas) - atan2f(eq, ed) + 1.57079633f);
    s_sine_lambda += LAMBDA_FILTER_ALPHA * (WrapPi(lambda - s_sine_lambda));
    s_sine_lambda = WrapPi(s_sine_lambda);

    /* 電流PI(指令座標で id=0, iq=I_ref) */
    float kp = MOTOR_L_H * 6.28318531f * CUR_LOOP_BW_HZ;
    float ki = MOTOR_R_OHM * 6.28318531f * CUR_LOOP_BW_HZ;
    float vmax = SINE_V_MAX * s_supply_v;
    float err_d = tone_id_meas - id;
    float err_q = (s_sine_i_ref + tone_iq_meas) - iq;
    static float int_d = 0.0f;
    static float int_q = 0.0f;
    if (s_sine_valid_count <= 1u)
    {
      int_d = 0.0f;
      int_q = 0.0f;
    }
    /* 音の矩形波電圧はそのまま足す(電流制御は音の分の電流を指令に含めているので打ち消さない) */
    float vd = (kp * err_d) + int_d + (ki * ts * err_d) - (we * MOTOR_L_H * iq) + s_tone_vd;
    float vq = (kp * err_q) + int_q + (ki * ts * err_q) + (we * MOTOR_L_H * id) + s_tone_vq;
    float vmag = sqrtf((vd * vd) + (vq * vq));
    bool sat = (vmag > vmax);
    if (sat)
    {
      vd *= vmax / vmag;
      vq *= vmax / vmag;
    }
    else
    {
      int_d += ki * ts * err_d; /* 飽和中は積分しない(アンチワインドアップ) */
      int_q += ki * ts * err_q;
    }
    s_sine_vsat = (vmag > (SINE_V_SAT * vmax));
    s_sine_vd = vd;
    s_sine_vq = vq;
  }

  if (s_foc)
  {
    /* センサレスFOC: λが目標になるよう指令の回転数をPIで決める(PLL) */
    float err = WrapPi(s_sine_lambda - s_foc_lambda_ref);
    float pll = s_pll_rpm - (PLL_KI_RPM_S * err * ts);
    pll = (pll < 0.0f) ? 0.0f : ((pll > (float)TARGET_RPM_MAX) ? (float)TARGET_RPM_MAX : pll);
    s_pll_rpm = pll;
    rpm = pll - (LAMBDA_GAIN_RPM * err);
    s_stab_delta_rpm = rpm - pll;
  }
  else
  {
    /* I/f: λで指令をロータに追従させる(低速では推定が当てにならないので補正しない) */
    float base = s_sine_ramp_rpm;
    float w = (base - LAMBDA_MIN_RPM) / (LAMBDA_FULL_RPM - LAMBDA_MIN_RPM);
    w = (w < 0.0f) ? 0.0f : ((w > 1.0f) ? 1.0f : w);
    float corr = -LAMBDA_GAIN_RPM * w * s_sine_lambda;
    float lim = 0.3f * base;
    corr = (corr > lim) ? lim : ((corr < -lim) ? -lim : corr);
    s_stab_delta_rpm = corr;
    rpm = base + corr;
  }
  rpm = (rpm < 0.0f) ? 0.0f : rpm;
  s_sine_rpm = rpm;

  uint32_t inc = (uint32_t)(((rpm * (float)MOTOR_POLE_PAIRS) / 60.0f * ts) * 4294967296.0f);
  uint32_t phase = s_sine_phase + inc;
  s_sine_phase = phase;
  uint32_t out_phase = phase + inc + (inc / 2u); /* 次の周期の中央の角度 */
  s_sine_out_phase = out_phase;

  /* 逆Park → 逆Clarke → (最大+最小)/2を引いてDutyに */
  float c = CosAt(out_phase);
  float sn = SineAt(out_phase);
  float inv_supply = 1.0f / s_supply_v;
  float v_al = ((s_sine_vd * c) - (s_sine_vq * sn)) * inv_supply;
  float v_be = ((s_sine_vd * sn) + (s_sine_vq * c)) * inv_supply;
  float v[3];
  v[0] = v_al;
  v[1] = (-0.5f * v_al) + (0.8660254f * v_be);
  v[2] = (-0.5f * v_al) - (0.8660254f * v_be);
  float vmax_p = v[0];
  float vmin_p = v[0];
  for (uint8_t k = 1u; k < 3u; k++)
  {
    vmax_p = (v[k] > vmax_p) ? v[k] : vmax_p;
    vmin_p = (v[k] < vmin_p) ? v[k] : vmin_p;
  }
  float offset = 0.5f - ((vmax_p + vmin_p) / 2.0f);
  for (uint8_t k = 0u; k < 3u; k++)
  {
    float d = v[k] + offset;
    d = (d < 0.0f) ? 0.0f : ((d > 1.0f) ? 1.0f : d);
    uint32_t ccr = (uint32_t)(d * (float)(SINE_PWM_ARR + 1u));
    s_sine_ccr_next[k] = ccr;
    __HAL_TIM_SET_COMPARE(&htim1, s_phase[k].tim_channel, ccr);
  }
}

void TIM1_UP_TIM16_IRQHandler(void)
{
  if ((TIM1->SR & TIM_SR_UIF) != 0u)
  {
    TIM1->SR = ~TIM_SR_UIF;
#if !CAN_SERVO_MODE /* CAN制御では正弦波駆動を使わない(呼ばなければリンクされず約8KB空く) */
    if (s_state == BLDC_STATE_SINE)
    {
      SineIsr();
    }
#endif
  }
}

/* 正弦波モードを抜ける: 更新割り込みを止め、PWMを10kHzに戻す(全相OFFの状態で呼ぶこと) */
static void SineExit(void)
{
  TIM1->DIER &= ~TIM_DIER_UIE;
  NVIC_DisableIRQ(TIM1_UP_TIM16_IRQn);
  if (__HAL_TIM_GET_AUTORELOAD(&htim1) != htim1.Init.Period)
  {
    __HAL_TIM_SET_AUTORELOAD(&htim1, htim1.Init.Period);
    __HAL_TIM_SET_COUNTER(&htim1, 0u);
  }
}

/* 安定化: 加速カーブの回転数に、電力の変動分に応じた補正を加えた回転数を返す */
static uint32_t ApplyStabilizer(uint32_t base_rpm)
{
  float limit = ((float)base_rpm * STAB_MAX_PCT) / 100.0f;
  if (limit < STAB_MAX_MIN_RPM)
  {
    limit = STAB_MAX_MIN_RPM;
  }
  float delta = -s_stab_gain * (s_stab_fast - s_stab_slow);
  delta = (delta > limit) ? limit : ((delta < -limit) ? -limit : delta);
  s_stab_delta_rpm = delta;
  float rpm = (float)base_rpm + delta;
  return (rpm < (float)START_RPM) ? START_RPM : (uint32_t)rpm;
}

/* RAMP/RUN中(mainループ)の電流制限の補正と脱調検知。停止した場合はfalse */
static bool UpdateOpenLoopGuard(uint32_t now)
{
  if (s_effective_duty > s_run_duty)
  {
    s_effective_duty = s_run_duty;
  }
  uint32_t floor_duty = (uint32_t)(((float)OPENLOOP_EMF_FLOOR_PCT * (float)s_vf_duty_per_krpm * (float)s_isr_rpm * s_vf_scale) / (100.0f * 1000.0f));
  if (floor_duty > s_run_duty)
  {
    floor_duty = s_run_duty;
  }
  if (s_effective_duty < floor_duty)
  {
    s_effective_duty = (uint16_t)floor_duty;
  }

  bool over = (s_torque_limit_ma > 0u) && (s_guard_current_ma > (float)s_torque_limit_ma);
  if (!over)
  {
    s_overlimit = false;
  }
  else if (!s_overlimit)
  {
    s_overlimit = true;
    s_overlimit_start_tick = now;
  }
  else if ((now - s_overlimit_start_tick) >= OPENLOOP_OVERLIMIT_STOP_MS)
  {
    s_openloop_fault_count++;
    BldcMotor_Stop();
    return false;
  }
  return true;
}

/* エンコーダカウントから、出力すべき通電パターン(0〜5)を求める。
 * モータ1回転のカウント数が整数とは限らない(エンコーダとの間にギアがある等)ので、
 * 基準からの差は倍精度で電気角に直す(長時間回しても精度が落ちない) */
static uint8_t CalcEncoderStep(int32_t lead_steps)
{
  int32_t rel = (ENCODER_SIGN * Encoder_GetTotalCount()) - s_align_count;
  /* 進角: 今の回転数でs_advance_us後に到達している位置(カウント、小数)を使う */
  float advance = ((s_measured_rpm * (float)COUNTS_PER_MOTOR_REV) / 60.0e6f) * s_advance_us;
  if (advance > (SPEED_ADVANCE_MAX_STEPS * COUNTS_PER_STEP))
  {
    advance = SPEED_ADVANCE_MAX_STEPS * COUNTS_PER_STEP;
  }
  else if (advance < -(SPEED_ADVANCE_MAX_STEPS * COUNTS_PER_STEP))
  {
    advance = -(SPEED_ADVANCE_MAX_STEPS * COUNTS_PER_STEP); /* 逆回転時(トルク制御で手で回された時) */
  }
  double predicted = ((double)rel - (double)s_align_frac) + (double)advance;
  double steps = (predicted * (double)(s_pole_pairs * 6u)) / (double)s_counts_per_motor_rev;
  /* 電気角1周期(6ステップ)ごとに剰余を取ってから整数にする(int32の範囲を超えないように) */
  steps -= 6.0 * floor(steps / 6.0);
  int32_t rotor_step = (int32_t)steps; /* 0〜5 */
  /* アライメントの最後はステップ0なので、rel=0のロータ位置がステップ0の電気角に対応する */
  int32_t step = (rotor_step + lead_steps) % 6;
  return (uint8_t)((step < 0) ? (step + 6) : step);
}

/* アライメント完了: スイープの平均を電気角の基準にして速度制御を開始する */
static void EnterSpeedControl(uint32_t now)
{
  float fwd = s_align_sum_fwd / (float)(SPEED_SWEEP_POINTS / 2u);
  float bwd = s_align_sum_bwd / (float)(SPEED_SWEEP_POINTS / 2u);
  float offset = (fwd + bwd) / 2.0f;
  s_align_lag_counts = (bwd - fwd) / 2.0f;
  s_align_count = (int32_t)floorf(offset);
  s_align_frac = offset - (float)s_align_count;

  Encoder_Update();
  s_last_edge_count = ENCODER_SIGN * Encoder_GetTotalCount();
  s_last_edge_us = MicrosNow();
  s_snap_count[0] = s_last_edge_count;
  s_snap_time_us[0] = s_last_edge_us;
  s_snap_head = 0u;
  s_snap_filled = 1u;
  s_measured_rpm = 0.0f;
  s_speed_integral = 0.0f;
  s_speed_duty_cmd = 0.0f;
  s_measured_rpm_x10 = 0;
  s_stall_ms = 0u;
  s_reverse_ms = 0u;
  s_run_duty = 0u;
  s_effective_duty = 0u; /* PIの出力に合わせて電流フィードバックが少しずつ上げていく */
  s_applied_ccr = 0xFFFFFFFFu; /* 最初のUpdateで必ずApplyStepCcr()させる */
  s_command_rpm = s_target_rpm;
  s_last_speed_ctrl_tick = now;
  s_state = BLDC_STATE_SPEED;
}

/* アライメント完了後、速度制御の代わりにトルク制御を始める(EnterSpeedControl()の直後に呼ぶ) */
static void EnterTorqueControl(void)
{
  s_torque_origin = Encoder_GetTotalCount();
  s_torque_cmd = 0.0f;
  s_torque_hiz = true;
  s_run_duty = 0u;
  s_effective_duty = 0u;
  AllPhasesOff(); /* 指令が来るまで空転させる */
  s_state = BLDC_STATE_TORQUE;
}

/* TORQUE状態の処理(mainループから毎回呼ぶ) */
static void UpdateTorqueControl(uint32_t now)
{
  Encoder_Update();
  RecordEncoderEdge();
  if ((now - s_last_speed_ctrl_tick) >= SPEED_CTRL_INTERVAL_MS)
  {
    s_last_speed_ctrl_tick = now;
    s_measured_rpm = CalcMeasuredRpm();
    s_measured_rpm_x10 = (int32_t)(s_measured_rpm * 10.0f);
  }

  float cmd = s_torque_cmd;
  if (fabsf(cmd) < TORQUE_DEADBAND_DUTY)
  {
    if (!s_torque_hiz)
    {
      AllPhasesOff();
      s_torque_hiz = true;
    }
    s_run_duty = 0u;
    s_effective_duty = 0u;
    return;
  }

  /* 逆起電力の補償(回転数に比例。符号もそのまま足す) */
  float voltage = cmd + ((TORQUE_EMF_FF_GAIN * (float)s_vf_duty_per_krpm * s_measured_rpm) / 1000.0f);
  s_torque_negative = (voltage < 0.0f);
  int32_t lead = s_torque_negative ? COMMUTATION_LAG_STEPS : COMMUTATION_LEAD_STEPS;
  float mag = fabsf(voltage);
  if (mag > (float)s_duty_cap)
  {
    mag = (float)s_duty_cap;
  }

  s_run_duty = (uint16_t)(mag + 0.999f);
  if (s_torque_hiz)
  {
    /* Hi-Zからの復帰。電流フィードバックの少しずつ上げる処理を待たずに指令どおり出す
     * (電流が上限を超えれば次のサンプルから絞られる) */
    s_effective_duty = s_run_duty;
  }
  else if (s_effective_duty > s_run_duty)
  {
    s_effective_duty = s_run_duty;
  }
  float duty = (s_effective_duty < s_run_duty) ? (float)s_effective_duty : mag;
  uint32_t ccr = (uint32_t)((duty * (float)(__HAL_TIM_GET_AUTORELOAD(&htim1) + 1u)) / (float)BLDC_DUTY_MAX);
  uint8_t step = CalcEncoderStep(lead);
  if (s_torque_hiz || (step != s_step_index) || (ccr != s_applied_ccr))
  {
    s_torque_hiz = false;
    s_step_index = step;
    s_applied_ccr = ccr;
    ApplyStepCcr(s_step_index, ccr);
  }
}

/* 速度制御用アライメントを進める(ALIGN状態でmainループから毎回呼ぶ)。
 * 段0: ステップ5保持 → 段1: ステップ0保持(各ALIGN_TIME_MS) →
 * 段2〜: s_sweep_pos[]の位置を順にSPEED_SWEEP_HOLD_MSずつ保持し、終わり際の位置を記録 */
static void UpdateSpeedAlign(uint32_t now)
{
  uint32_t hold_ms = (s_align_stage < 2u) ? ALIGN_TIME_MS : SPEED_SWEEP_HOLD_MS;
  if ((now - s_state_start_tick) < hold_ms)
  {
    return;
  }
  s_state_start_tick = now;

  if (s_align_stage >= 2u)
  {
    uint8_t point = (uint8_t)(s_align_stage - 2u);
    Encoder_Update();
    float diff = (float)(ENCODER_SIGN * Encoder_GetTotalCount()) - ((float)s_sweep_pos[point] * COUNTS_PER_STEP);
    if (point < (SPEED_SWEEP_POINTS / 2u))
    {
      s_align_sum_fwd += diff;
    }
    else
    {
      s_align_sum_bwd += diff;
    }
  }
  s_align_stage++;

  if (s_align_stage == 1u)
  {
    s_step_index = 0u;
  }
  else if ((uint8_t)(s_align_stage - 2u) < SPEED_SWEEP_POINTS)
  {
    s_step_index = (uint8_t)(s_sweep_pos[s_align_stage - 2u] % 6u);
  }
  else
  {
    EnterSpeedControl(now);
    if (s_torque_control)
    {
      EnterTorqueControl();
    }
    return;
  }
  ApplyStep(s_step_index, SPEED_ALIGN_DUTY);
}

/* カウントが変化していれば、その値と時刻を記録する(mainループから毎回呼ぶ) */
static void RecordEncoderEdge(void)
{
  int32_t count = ENCODER_SIGN * Encoder_GetTotalCount();
  if (count != s_last_edge_count)
  {
    s_last_edge_count = count;
    s_last_edge_us = MicrosNow();
  }
}

/* 最終エッジの記録を積み、回転数[rpm](モータ軸、符号付き)を求める。
 * SPEED_CTRL_INTERVAL_MSごとに1回だけ呼ぶこと */
static float CalcMeasuredRpm(void)
{
  s_snap_head = (uint8_t)((s_snap_head + 1u) % SPEED_SNAPSHOTS);
  s_snap_count[s_snap_head] = s_last_edge_count;
  s_snap_time_us[s_snap_head] = s_last_edge_us;
  if (s_snap_filled < SPEED_SNAPSHOTS)
  {
    s_snap_filled++;
  }

  uint32_t since_last_us = MicrosNow() - s_last_edge_us;
  if (since_last_us >= SPEED_EDGE_TIMEOUT_US)
  {
    return 0.0f;
  }
  /* 最新から遡り、SPEED_MIN_SPAN_COUNTS以上進んだ記録(無ければ最古の記録)を使う */
  uint8_t oldest = s_snap_head;
  for (uint8_t k = 1u; k < s_snap_filled; k++)
  {
    oldest = (uint8_t)((s_snap_head + SPEED_SNAPSHOTS - k) % SPEED_SNAPSHOTS);
    if (abs(s_last_edge_count - s_snap_count[oldest]) >= SPEED_MIN_SPAN_COUNTS)
    {
      break;
    }
  }
  int32_t dcount = s_last_edge_count - s_snap_count[oldest];
  uint32_t dt_us = s_last_edge_us - s_snap_time_us[oldest];
  if (dt_us == 0u)
  {
    return 0.0f;
  }
  float counts_per_us = (float)dcount / (float)dt_us;
  /* 減速中は次のエッジが来るまで値が古いままになるので、最後のエッジからの経過時間で
   * 「少なくともこれ以下」に抑える(1カウント進むのにsince_last_us以上かかっている) */
  float bound = 1.0f / (float)since_last_us;
  if (counts_per_us > bound)
  {
    counts_per_us = bound;
  }
  else if (counts_per_us < -bound)
  {
    counts_per_us = -bound;
  }
  return (counts_per_us * 60.0e6f) / (float)COUNTS_PER_MOTOR_REV;
}

/* SPEED_CTRL_INTERVAL_MSごとに回転数を測り、PIでDuty(s_speed_duty_cmd)を決める。
 * 拘束・逆転を検知した場合は停止する */
static void UpdateSpeedControl(uint32_t now)
{
  if ((now - s_last_speed_ctrl_tick) < SPEED_CTRL_INTERVAL_MS)
  {
    return;
  }
  s_last_speed_ctrl_tick = now;

  float rpm = CalcMeasuredRpm();
  s_measured_rpm = rpm;
  s_measured_rpm_x10 = (int32_t)(rpm * 10.0f);

  float error = (float)s_target_rpm - rpm;
  float dt = (float)SPEED_CTRL_INTERVAL_MS / 1000.0f;
  float cap = (float)s_duty_cap;
  /* フィードフォワード: 目標回転数での逆起電力分(V/f設定の傾き)を最初から足しておく */
  float feedforward = ((float)s_vf_duty_per_krpm * (float)s_target_rpm) / 1000.0f;
  /* アンチワインドアップ: 出力が上限/下限に張り付き、さらにその向きへ押している間は
   * 積分しない(0→2400rpmのような大きな加速で積分が溜まり、目標を大きく行き過ぎるのを防ぐ) */
  float integral = s_speed_integral + (s_speed_ki * error * dt);
  float unclamped = feedforward + (s_speed_kp * error) + integral;
  if (!(((unclamped > cap) && (error > 0.0f)) || ((unclamped < 0.0f) && (error < 0.0f))))
  {
    s_speed_integral = (integral > cap) ? cap : ((integral < -cap) ? -cap : integral);
  }
  float duty = feedforward + (s_speed_kp * error) + s_speed_integral;
  if (duty < 0.0f)
  {
    duty = 0.0f;
  }
  else if (duty > cap)
  {
    duty = cap;
  }
  s_speed_duty_cmd = duty;
  /* 電流フィードバック(整数Duty)の目標は切り上げにしておき、電流制限が掛かっていない
   * (s_effective_duty >= s_run_duty)間はs_speed_duty_cmdの小数値をそのまま出力する */
  s_run_duty = (uint16_t)(duty + 0.999f);
  if (s_effective_duty > s_run_duty)
  {
    s_effective_duty = s_run_duty;
  }

  s_stall_ms = ((s_run_duty >= s_duty_cap) && (rpm < (float)STALL_RPM)) ? (s_stall_ms + SPEED_CTRL_INTERVAL_MS) : 0u;
  s_reverse_ms = (rpm < -(float)REVERSE_RPM) ? (s_reverse_ms + SPEED_CTRL_INTERVAL_MS) : 0u;
  if ((s_stall_ms >= STALL_DETECT_MS) || (s_reverse_ms >= REVERSE_DETECT_MS))
  {
    s_speed_fault_count++;
    BldcMotor_Stop();
  }
}

/* 電流サンプリング(ADC1の外部トリガー=TIM1_TRGO)のタイミングをTIM1のCH4で決める。
 * CubeMXの設定ではTRGO=更新イベント(CNT=0)だが、PWMモード1のアップカウントでは
 * CNT=0はハイサイドがONになる瞬間そのものであり、低Duty時はADCの3ch分のスキャン
 * (約7.4us)が丸ごとハイサイドON区間(=ローサイドOFFでシャントに電流が流れない区間)
 * かつスイッチング直後に収まってしまう。実機ではDuty2%で±13A超の異常値が出て、
 * 電流制限がDutyを下限まで絞り続け、加速中に脱調する原因になっていた。
 * CH4をPWMモード2(CNT>=CCR4でHigh)にしてTRGO=OC4REFとすれば、OC4REFの立ち上がり
 * (CNT=CCR4)でADCが起動する。CCR4はApplyStep()でローサイドON区間の中央に置く。
 * CH4は出力を有効化しない(PA11はFDCAN_RX)ので、ピンには何も出ない。 */
static void ConfigCurrentSampleTrigger(void)
{
  TIM_OC_InitTypeDef oc = {0};
  oc.OCMode = TIM_OCMODE_PWM2;
  oc.Pulse = __HAL_TIM_GET_AUTORELOAD(&htim1) / 2u;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  (void)HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_4);

  TIM_MasterConfigTypeDef master = {0};
  master.MasterOutputTrigger = TIM_TRGO_OC4REF;
  master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  (void)HAL_TIMEx_MasterConfigSynchronization(&htim1, &master);
}

/* 正弦波: 加速カーブ(最高速度の自動探索)と保護(mainループ) */
/* センサレスFOC: 速度PIで電流(トルク)を決める(1ms周期)。回転を保てていなければtrue */
static bool UpdateFoc(float dt)
{
  float rpm = s_pll_rpm;
  s_foc_rpm_filt += FOC_SPEED_FILTER * (rpm - s_foc_rpm_filt);

  /* λの目標を90°へ */
  float ref = s_foc_lambda_ref;
  float step = FOC_LAMBDA_REF_RATE * dt;
  ref = (ref < (FOC_LAMBDA_REF - step)) ? (ref + step) : ((ref > (FOC_LAMBDA_REF + step)) ? (ref - step) : FOC_LAMBDA_REF);
  s_foc_lambda_ref = ref;

  /* 目標回転数のカーブ(電圧が飽和していたら上げない) */
  float ramp = s_sine_ramp_rpm;
  float target = (float)s_target_rpm;
  if ((ramp < target) && !s_sine_vsat)
  {
    ramp += SINE_RAMP_RPM_S * dt;
    ramp = (ramp > target) ? target : ramp;
    float lead_max = s_foc_rpm_filt + FOC_RAMP_LEAD_RPM;
    ramp = (ramp > lead_max) ? lead_max : ramp;
  }
  else if (ramp > target)
  {
    ramp -= SINE_RAMP_RPM_S * dt;
    ramp = (ramp < target) ? target : ramp;
  }
  s_sine_ramp_rpm = ramp;

  /* 速度PI → 電流の大きさ。上限/下限に張り付いて、さらにその向きへ押している間は積分しない */
  float err = ramp - s_foc_rpm_filt;
  float i_ref = (FOC_SPEED_KP * err) + s_foc_speed_int;
  bool push_up = (err > 0.0f) && ((i_ref >= FOC_I_MAX_A) || s_sine_vsat);
  bool push_down = (err < 0.0f) && (i_ref <= FOC_I_MIN_A);
  if (!push_up && !push_down)
  {
    s_foc_speed_int += FOC_SPEED_KI * err * dt;
    s_foc_speed_int = (s_foc_speed_int < FOC_I_MIN_A) ? FOC_I_MIN_A : ((s_foc_speed_int > FOC_I_MAX_A) ? FOC_I_MAX_A : s_foc_speed_int);
  }
  s_sine_i_ref = (i_ref < FOC_I_MIN_A) ? FOC_I_MIN_A : ((i_ref > FOC_I_MAX_A) ? FOC_I_MAX_A : i_ref);

  s_command_rpm = (uint32_t)s_foc_rpm_filt;
  if (s_foc_rpm_filt > s_sine_max_rpm)
  {
    s_sine_max_rpm = s_foc_rpm_filt;
  }

  bool emf_low = s_sine_emf < (EMF_LOST_RATIO * s_foc_rpm_filt * MOTOR_KE_V_PER_RPM);
  bool off_angle = fabsf(WrapPi(s_sine_lambda - s_foc_lambda_ref)) > FOC_LOST_RAD;
  return emf_low || off_angle || (s_foc_rpm_filt < FOC_EXIT_RPM);
}

__attribute__((unused)) /* CAN_SERVO_MODEでは呼ばれない */
static void UpdateSine(uint32_t now)
{
  if (s_sine_fault)
  {
    BldcMotor_Stop();
    return;
  }
  uint32_t dt_ms = now - s_sine_last_tick;
  if (dt_ms == 0u)
  {
    return;
  }
  s_sine_last_tick = now;
  if ((now - s_state_start_tick) < SINE_ALIGN_MS)
  {
    return; /* 0rpmで電流を流してロータを引き込む */
  }

  float dt = (float)dt_ms / 1000.0f;
  bool lost;
  if (s_foc)
  {
    lost = UpdateFoc(dt);
  }
  else
  {
    float ramp = s_sine_ramp_rpm;
    float lambda = fabsf(s_sine_lambda);
    bool lambda_valid = (ramp >= LAMBDA_FULL_RPM);
    float emf_expected = ramp * MOTOR_KE_V_PER_RPM;
    bool emf_low = lambda_valid && (s_sine_emf < (EMF_LOST_RATIO * emf_expected));

    if (lambda_valid)
    {
      float i_ref = s_sine_i_ref + (SINE_I_ADAPT_A_S * dt * (lambda - LAMBDA_TARGET_RAD));
      s_sine_i_ref = (i_ref < SINE_I_MIN_A) ? SINE_I_MIN_A : ((i_ref > SINE_I_MAX_A) ? SINE_I_MAX_A : i_ref);
    }

    if (s_sine_vsat || (lambda_valid && (lambda > LAMBDA_BACK_RAD)))
    {
      ramp -= SINE_BACKOFF_RPM_S * dt; /* 電圧の限界 or ロータが付いて来られていない: 少し戻す */
    }
    else if (!(lambda_valid && (lambda > LAMBDA_HOLD_RAD)) && (ramp < (float)s_target_rpm))
    {
      ramp += SINE_RAMP_RPM_S * dt;
      ramp = (ramp > (float)s_target_rpm) ? (float)s_target_rpm : ramp;
    }
    else if (ramp > (float)s_target_rpm)
    {
      /* 目標が下がった: いきなり下げると脱調するので加速と同じ速さで減速する */
      ramp -= SINE_RAMP_RPM_S * dt;
      ramp = (ramp < (float)s_target_rpm) ? (float)s_target_rpm : ramp;
    }
    ramp = (ramp < 0.0f) ? 0.0f : ramp;
    s_sine_ramp_rpm = ramp;
    s_command_rpm = (uint32_t)s_sine_rpm;
    if (s_sine_rpm > s_sine_max_rpm)
    {
      s_sine_max_rpm = s_sine_rpm;
    }


    /* 回転が十分上がり、ロータがきちんと付いて来ていればセンサレスFOCに切り替える */
    if (lambda_valid && (ramp >= FOC_HANDOVER_RPM) && (lambda < LAMBDA_HOLD_RAD) && !s_sine_vsat)
    {
      s_pll_rpm = s_sine_rpm;
      s_foc_rpm_filt = s_sine_rpm;
      s_foc_lambda_ref = s_sine_lambda; /* 今のλから90°へ少しずつ動かす(急に変えると揺れる) */
      s_foc_speed_int = s_sine_i_ref;
      s_sine_lost_ms = 0u;
      s_foc = true;
    }
    /* 脱調検知: λが大きく外れた、または回転数のわりに逆起電力が小さい(回っていない)状態が続いたら停止 */
    lost = emf_low || (lambda_valid && (lambda > LAMBDA_LOST_RAD));
  }

  s_sine_lost_ms = lost ? (s_sine_lost_ms + dt_ms) : 0u;
  bool over = (s_torque_limit_ma > 0u) && (s_guard_current_ma > (float)s_torque_limit_ma);
  if (!over)
  {
    s_overlimit = false;
  }
  else if (!s_overlimit)
  {
    s_overlimit = true;
    s_overlimit_start_tick = now;
  }
  if ((s_sine_lost_ms >= SINE_LOST_MS) || (s_overlimit && ((now - s_overlimit_start_tick) >= OPENLOOP_OVERLIMIT_STOP_MS)))
  {
    s_openloop_fault_count++;
    BldcMotor_Stop();
    if (s_sine_auto_restart)
    {
      s_sine_restart_pending = true; /* SINE_RESTART_MS後にI/fから起動し直す */
      s_sine_restart_tick = now;
    }
  }
}

void BldcMotor_StartSine(void)
{
  BldcMotor_Stop();
  if (!s_sine_table_ready)
  {
    for (uint32_t k = 0u; k < SINE_TABLE_SIZE; k++)
    {
      s_sine_table[k] = sinf((6.28318531f * (float)k) / (float)SINE_TABLE_SIZE);
    }
    s_sine_table_ready = true;
  }
  s_speed_control = false;
  s_torque_control = false;
  s_sine_phase = 0u;
  s_sine_out_phase = 0u;
  s_sine_ramp_rpm = 0.0f;
  s_sine_rpm = 0.0f;
  s_sine_i_ref = SINE_I_REF_A;
  s_sine_vd = 0.0f;
  s_sine_vq = 0.0f;
  s_sine_lambda = 0.0f;
  s_sine_vsat = false;
  s_sine_max_rpm = 0.0f;
  s_sine_emf = 0.0f;
  s_sine_fault = false;
  s_sine_strikes = 0u;
  s_sine_invalid_strikes = 0u;
  s_sine_valid_count = 0u;
  s_sine_lost_ms = 0u;
  s_foc = false;
  s_pll_rpm = 0.0f;
  s_foc_rpm_filt = 0.0f;
  s_foc_lambda_ref = FOC_LAMBDA_REF;
  s_foc_speed_int = 0.0f;
  s_tone_volt = 0.0f;
  s_tone_freq_hz = 0.0f;
  s_tone_vd = 0.0f;
  s_tone_vq = 0.0f;
  s_tone_id = 0.0f;
  s_tone_iq = 0.0f;
  s_overlimit = false;
  s_guard_current_ma = 0.0f;
  s_stab_delta_rpm = 0.0f;
  s_filtered_current_ma = 0;
  s_command_rpm = 0u;
  for (uint8_t k = 0u; k < 3u; k++)
  {
    s_sine_ccr_now[k] = 0u;
    s_sine_ccr_next[k] = 0u;
  }

  /* PWMを16kHzにする(全相OFFの間に) */
  SetCcrPreload(true);
  __HAL_TIM_SET_AUTORELOAD(&htim1, SINE_PWM_ARR);
  __HAL_TIM_SET_COUNTER(&htim1, 0u);
  uint32_t scan_counts = CURRENT_SCAN_TIME_US * (SystemCoreClock / 1000000u);
  s_sine_sample_at = (SINE_PWM_ARR + 1u) - scan_counts - (SINE_SAMPLE_MARGIN_US * (SystemCoreClock / 1000000u));
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, s_sine_sample_at);
  s_sine_last_seq = CurrentSensor_GetData()->sample_seq;

  /* 3相ともハーフブリッジとして動かす(INLx=1)。CCRは0から始まるので最初はローサイドON */
  for (uint8_t k = 0u; k < 3u; k++)
  {
    __HAL_TIM_SET_COMPARE(&htim1, s_phase[k].tim_channel, 0u);
    HAL_GPIO_WritePin(s_phase[k].inl_port, s_phase[k].inl_pin, GPIO_PIN_SET);
  }

  s_state_start_tick = HAL_GetTick();
  s_sine_last_tick = s_state_start_tick;
  s_state = BLDC_STATE_SINE;
  TIM1->SR = ~TIM_SR_UIF;
  NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 1u); /* ADC(電流サンプル)より低く */
  NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
  TIM1->DIER |= TIM_DIER_UIE;
}

/*
 * モータで音を鳴らす。A→B と B→A の2つの通電パターンを音の周波数の2倍の速さで切り替えると、
 * 巻線に音の周波数の矩形波電流が流れ、ロータと巻線が振動して音が出る(市販のESCの起動音と同じ原理)。
 * 平均トルクは0なのでモータは回らない(ロータが少し揺れるだけ)。
 * 電流制限・過電流保護・nFAULT停止は通常どおり働く(BldcMotor_Update()を毎回呼ぶこと)。
 */
#define TONE_FREQ_MIN_HZ   50u
#define TONE_FREQ_MAX_HZ   4000u
#define SINE_TONE_MAX_A    2.5f

void BldcMotor_SetTone(uint32_t freq_hz, uint16_t duty)
{
  if ((freq_hz == 0u) || (duty == 0u))
  {
    if (s_state == BLDC_STATE_TONE)
    {
      BldcMotor_Stop(); /* 休符: 全相Hi-Z */
    }
    return;
  }
  freq_hz = (freq_hz < TONE_FREQ_MIN_HZ) ? TONE_FREQ_MIN_HZ : ((freq_hz > TONE_FREQ_MAX_HZ) ? TONE_FREQ_MAX_HZ : freq_hz);
  duty = (duty > BLDC_DUTY_MAX) ? BLDC_DUTY_MAX : duty;
  uint32_t half_period_us = 500000u / freq_hz;

  if (s_state != BLDC_STATE_TONE)
  {
    BldcMotor_Stop();
    SetCcrPreload(false); /* 切り替えと同時にDutyを反映させる */
    s_run_duty = duty;
    s_effective_duty = duty;
    s_overcurrent_strikes = 0u;
    s_invalid_sample_strikes = 0u;
    s_filtered_current_ma = 0;
    s_step_index = 0u;
    ApplyStep(s_step_index, duty);
    s_state = BLDC_STATE_TONE;
    CommTimer_Start(half_period_us);
  }
  else
  {
    s_run_duty = duty;
    CommTimer_SetInterval(half_period_us); /* 次の切り替えから新しい高さになる */
  }
}

void BldcMotor_SetSineTone(uint32_t freq_hz, float amp_a)
{
  if ((freq_hz == 0u) || (amp_a <= 0.0f))
  {
    s_tone_volt = 0.0f;
    return;
  }
  s_tone_freq_hz = (float)((freq_hz > TONE_FREQ_MAX_HZ) ? TONE_FREQ_MAX_HZ : freq_hz);
  /* 矩形波電圧に換算: 半周期が巻線の時定数L/R(約250us)より十分長ければ電流 ≒ 電圧/R */
  amp_a = (amp_a > SINE_TONE_MAX_A) ? SINE_TONE_MAX_A : amp_a;
  s_tone_volt = amp_a * MOTOR_R_OHM;
}

void BldcMotor_SetSineAutoRestart(bool enable)
{
  s_sine_auto_restart = enable;
}

bool BldcMotor_IsSineClosedLoop(void)
{
  return (s_state == BLDC_STATE_SINE) && s_foc;
}

float BldcMotor_GetSineMaxRpm(void)
{
  return s_sine_max_rpm;
}

void BldcMotor_Init(void)
{
  ConfigCurrentSampleTrigger();
  AllPhasesOff();

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

  GateDriver_Init();
  GateDriver_Enable();

  s_state = BLDC_STATE_IDLE;
}

void BldcMotor_SetVoltagePerSpeed(uint16_t boost_duty, uint16_t duty_per_krpm)
{
  s_vf_boost_duty = boost_duty;
  s_vf_duty_per_krpm = duty_per_krpm;
}

void BldcMotor_Start(uint16_t run_duty)
{
  s_speed_control = false;
  s_duty_cap = (run_duty > BLDC_DUTY_MAX) ? BLDC_DUTY_MAX : run_duty;
  s_run_duty = (s_vf_duty_per_krpm > 0u) ? CalcVfDuty(START_RPM) : s_duty_cap;
  s_effective_duty = s_run_duty; /* 電流に余裕があれば最初から目標Dutyで出す */
  s_step_index = 0u;
  s_overcurrent_strikes = 0u;
  s_filtered_current_ma = 0;
  s_state_start_tick = HAL_GetTick();

  CommTimer_Stop();
  TIM1->DIER &= ~TIM_DIER_UIE; /* 正弦波モードから直接切り替えた場合 */
  SineExit();
  SetCcrPreload(false);
  s_overlimit = false;
  s_guard_current_ma = 0.0f;
  s_stab_fast = 0.0f;
  s_stab_slow = 0.0f;
  s_stab_delta_rpm = 0.0f;
  s_vf_scale = 1.0f;
  s_vscale_dir = -1.0f;
  s_vscale_last_current = 0.0f;
  s_vscale_last_tick = HAL_GetTick();
  /* アライメント: 最初のステートの通電パターンで固定保持し、ロータを引き込む */
  ApplyStep(s_step_index, ALIGN_DUTY);
  s_state = BLDC_STATE_ALIGN;
}

void BldcMotor_StartSpeedControl(uint16_t duty_cap)
{
  CommTimer_Stop();
  TIM1->DIER &= ~TIM_DIER_UIE; /* 正弦波モードから直接切り替えた場合 */
  SineExit();
  SetCcrPreload(true);
  s_speed_control = true;
  s_torque_control = false;
  s_duty_cap = (duty_cap > BLDC_DUTY_MAX) ? BLDC_DUTY_MAX : duty_cap;
  s_run_duty = SPEED_ALIGN_DUTY;
  s_effective_duty = SPEED_ALIGN_DUTY;
  s_overcurrent_strikes = 0u;
  s_filtered_current_ma = 0;
  s_align_stage = 0u;
  s_align_sum_fwd = 0.0f;
  s_align_sum_bwd = 0.0f;
  s_state_start_tick = HAL_GetTick();

  /* アライメント1段目: ステップ5で保持(ALIGN状態でステップ0に切り替える) */
  s_step_index = 5u;
  ApplyStep(s_step_index, SPEED_ALIGN_DUTY);
  s_state = BLDC_STATE_ALIGN;
}

void BldcMotor_StartTorqueControl(uint16_t duty_cap)
{
  BldcMotor_StartSpeedControl(duty_cap); /* アライメントは速度制御と共通 */
  s_torque_control = true;
  s_torque_cmd = 0.0f;
}

void BldcMotor_SetTorqueCommand(float duty)
{
  float cap = (float)s_duty_cap;
  s_torque_cmd = (duty > cap) ? cap : ((duty < -cap) ? -cap : duty);
}

bool BldcMotor_IsTorqueReady(void)
{
  return (s_state == BLDC_STATE_TORQUE);
}

int32_t BldcMotor_GetTorquePosition(void)
{
  return ENCODER_SIGN * (Encoder_GetTotalCount() - s_torque_origin);
}

void BldcMotor_Configure(uint32_t pole_pairs, float counts_per_motor_rev, int32_t enc_sign)
{
  s_pole_pairs = (pole_pairs > 0u) ? pole_pairs : 1u;
  s_counts_per_motor_rev = (counts_per_motor_rev > 0.0f) ? counts_per_motor_rev : 1.0f;
  s_enc_sign = (enc_sign < 0) ? -1 : 1;
}

void BldcMotor_Beep(uint32_t freq_hz, uint32_t duration_ms, uint16_t duty)
{
  if ((s_state != BLDC_STATE_IDLE) || (freq_hz == 0u))
  {
    return;
  }
  /* 2相に逆向きの電圧(ステップ0: A→B、ステップ3: B→A)を半周期ごとに入れ替える。
   * 平均のトルクは0で、ロータは音の周波数に付いて来られないので回らず、巻線と鉄心が鳴る */
  uint32_t half_us = 500000u / freq_hz;
  uint32_t start = MicrosNow();
  uint32_t next = start;
  uint8_t step = 0u;
  while ((MicrosNow() - start) < (duration_ms * 1000u))
  {
    ApplyStep(step, duty);
    next += half_us;
    while ((int32_t)(MicrosNow() - next) < 0)
    {
    }
    step ^= 3u; /* 0 <-> 3 */
  }
  AllPhasesOff();
}

int32_t BldcMotor_GetTorqueCurrentMa(void)
{
  return (s_state == BLDC_STATE_TORQUE) ? s_torque_current_ma : 0;
}

float BldcMotor_GetMeasuredRpm(void)
{
  return ((s_state == BLDC_STATE_SPEED) || (s_state == BLDC_STATE_TORQUE)) ? s_measured_rpm : 0.0f;
}

void BldcMotor_HoldStep(uint8_t step_index, uint16_t duty)
{
  CommTimer_Stop();
  TIM1->DIER &= ~TIM_DIER_UIE; /* 正弦波モードから直接切り替えた場合 */
  SineExit();
  SetCcrPreload(true);
  s_run_duty = (duty > BLDC_DUTY_MAX) ? BLDC_DUTY_MAX : duty;
  s_effective_duty = s_run_duty;
  s_step_index = step_index % 6u;
  s_overcurrent_strikes = 0u;
  s_filtered_current_ma = 0;
  s_invalid_sample_strikes = 0u;
  ApplyStep(s_step_index, s_effective_duty);
  s_state = BLDC_STATE_HOLD;
}

void BldcMotor_SetRampTime(uint32_t ramp_ms)
{
  s_ramp_time_ms = (ramp_ms == 0u) ? 1u : ramp_ms;
}

void BldcMotor_SetSlowRamp(uint32_t from_rpm, uint32_t rate_rpm_per_s)
{
  s_slow_from_rpm = from_rpm;
  s_slow_rate_rpm_s = rate_rpm_per_s;
}

void BldcMotor_SetTargetRpm(uint32_t rpm)
{
  s_target_rpm = (rpm < START_RPM) ? START_RPM : ((rpm > TARGET_RPM_MAX) ? TARGET_RPM_MAX : rpm);
}

uint32_t BldcMotor_GetCommandRpm(void)
{
  return (s_state == BLDC_STATE_IDLE) ? 0u : s_command_rpm;
}

void BldcMotor_SetTorqueLimit(uint32_t limit_ma)
{
  s_torque_limit_ma = limit_ma;
}

uint16_t BldcMotor_GetEffectiveDuty(void)
{
  return s_effective_duty;
}

int32_t BldcMotor_GetPeakCurrentMa(void)
{
  return s_peak_current_ma;
}

void BldcMotor_Stop(void)
{
  CommTimer_Stop(); /* 割り込みが停止後に通電し直さないよう先に止める */
  TIM1->DIER &= ~TIM_DIER_UIE;
  s_state = BLDC_STATE_IDLE;
  s_foc = false;
  s_sine_restart_pending = false;
  s_torque_cmd = 0.0f;
  AllPhasesOff();
  SineExit();
}

bool BldcMotor_IsRunning(void)
{
  return (s_state != BLDC_STATE_IDLE);
}

uint32_t BldcMotor_GetState(void)
{
  return (uint32_t)s_state;
}

uint32_t BldcMotor_GetStepIndex(void)
{
  return (uint32_t)s_step_index;
}

uint32_t BldcMotor_GetFaultCount(void)
{
  return s_fault_count;
}

uint32_t BldcMotor_GetOvercurrentCount(void)
{
  return s_overcurrent_count;
}

int32_t BldcMotor_GetMeasuredRpmX10(void)
{
  return ((s_state == BLDC_STATE_SPEED) || (s_state == BLDC_STATE_TORQUE)) ? s_measured_rpm_x10 : 0;
}

uint32_t BldcMotor_GetSpeedFaultCount(void)
{
  return s_speed_fault_count;
}

uint32_t BldcMotor_GetOpenLoopFaultCount(void)
{
  return s_openloop_fault_count;
}

void BldcMotor_Update(void)
{
  {
    float v = CurrentSensor_GetVbusMv() * 0.001f;
    if (v > 0.0f) /* まだ測れていなければ初期値のまま */
    {
      s_supply_v = (v < SUPPLY_V_MIN) ? SUPPLY_V_MIN : ((v > SUPPLY_V_MAX) ? SUPPLY_V_MAX : v);
    }
  }
  if (s_state == BLDC_STATE_IDLE)
  {
    if (s_sine_restart_pending && ((HAL_GetTick() - s_sine_restart_tick) >= SINE_RESTART_MS))
    {
      s_sine_restart_count++;
#if !CAN_SERVO_MODE
      BldcMotor_StartSine(); /* 回転を保てずに止まった: ESCのように起動し直す */
#endif
    }
    return;
  }

  if (GateDriver_IsFaulted())
  {
    s_fault_count++;
    BldcMotor_Stop();
    return;
  }

  if (s_state == BLDC_STATE_SINE)
  {
#if !CAN_SERVO_MODE
    UpdateSine(HAL_GetTick());
#endif
    return;
  }

  const CurrentSensorData_t *cur = CurrentSensor_GetData();
  /* CurrentSensorはTIM1の周期(PWM同期)ごとに割り込みで値を更新する。
   * この関数はメインループから高頻度で呼ばれるため、同じサンプルを何度も
   * 見て誤ってストライクやフィードバックを重複適用しないよう、sample_seqが
   * 前回チェック時と変わっていない場合はスキップする */
  if (cur->sample_seq != s_last_checked_sample_seq)
  {
    s_last_checked_sample_seq = cur->sample_seq;

    if (!cur->is_valid)
    {
      /* センサ異常(DRV8323がフォルト等でCSA出力を駆動できていない状態)。
       * 意味のない値でフィードバック・過電流判定をしないようスキップする。
       * 連続する場合はセンサ/ドライバが復帰していないとみなし安全側に停止する。 */
      s_invalid_sample_strikes++;
      if (s_invalid_sample_strikes >= OVERCURRENT_STRIKE_THRESHOLD)
      {
        s_overcurrent_count++;
        BldcMotor_Stop();
      }
      return;
    }
    s_invalid_sample_strikes = 0u;

    /* 6ステップ駆動では電流は必ず High相→巻線→Low相 と流れ、Low相はローサイドFETが
     * 常時ONなので、そのシャントには常にモータの全電流が流れ正確に測れる。
     * PWM相(スイッチング)やHi-Z相(転流直後の還流)の読み値は過渡的に跳ねやすく、
     * 3相の最大値で判定していた頃は、PWMを10kHzにしてサンプル数が増えた途端に
     * 誤ってDutyを絞り込み/過電流停止して加速中に脱調していた。
     * そのためLow相の電流だけを使い、さらにEMAで平滑化してから判定する。 */
    const float phase_current_a[3] = { cur->current_a_a, cur->current_b_a, cur->current_c_a };
    float low_signed_ma = phase_current_a[s_steps[s_step_index].low_phase] * 1000.0f;
    int32_t low_ma = abs((int32_t)low_signed_ma);
    if ((s_state == BLDC_STATE_RAMP) || (s_state == BLDC_STATE_RUN))
    {
      /* 電源側の電流相当[mA] = Duty × モータ電流(力行で正) */
      float bus_ma = (-low_signed_ma * (float)s_effective_duty) / (float)BLDC_DUTY_MAX;
      s_stab_fast += STAB_FAST_ALPHA * (bus_ma - s_stab_fast);
      s_stab_slow += STAB_SLOW_ALPHA * (bus_ma - s_stab_slow);
      s_guard_current_ma += OPENLOOP_GUARD_FILTER_ALPHA * ((float)low_ma - s_guard_current_ma);
    }
    s_filtered_current_ma += (low_ma - s_filtered_current_ma) >> CURRENT_FILTER_SHIFT;
    /* トルク電流: 力行(High相→巻線→Low相)でLow相の読みは負。負トルク側の通電パターンなら符号を反転する。
     * 回生で電流が逆流すれば逆向きのトルクとして符号も逆になる。Hi-Z(空転)中は0 */
    int32_t torque_ma = (s_torque_hiz || (s_state != BLDC_STATE_TORQUE)) ? 0
                      : (s_torque_negative ? (int32_t)low_signed_ma : -(int32_t)low_signed_ma);
    s_torque_current_ma += (torque_ma - s_torque_current_ma) >> CURRENT_FILTER_SHIFT;
    int32_t peak = s_filtered_current_ma;
    s_peak_current_ma = peak;

    if ((uint32_t)peak >= EMERGENCY_CURRENT_LIMIT_MA)
    {
      s_overcurrent_strikes++;
      if (s_overcurrent_strikes >= OVERCURRENT_STRIKE_THRESHOLD)
      {
        s_overcurrent_count++;
        BldcMotor_Stop();
        return;
      }
    }
    else
    {
      s_overcurrent_strikes = 0u;
    }

    /* トルク制御: 電流(≒トルク)が上限を超えていたらDutyを少しずつ下げ、
     * 余裕があれば目標Dutyまで少しずつ戻す */
    if ((s_torque_limit_ma > 0u) && ((uint32_t)peak > s_torque_limit_ma))
    {
      if (s_effective_duty > (DUTY_FEEDBACK_MIN + DUTY_FEEDBACK_STEP_DOWN))
      {
        s_effective_duty -= DUTY_FEEDBACK_STEP_DOWN;
      }
      else
      {
        s_effective_duty = DUTY_FEEDBACK_MIN;
      }
    }
    else if (s_effective_duty < s_run_duty)
    {
      uint16_t next_duty = (uint16_t)(s_effective_duty + DUTY_FEEDBACK_STEP_UP);
      s_effective_duty = (next_duty > s_run_duty) ? s_run_duty : next_duty;
    }
  }

  uint32_t now = HAL_GetTick();

  switch (s_state)
  {
    case BLDC_STATE_ALIGN:
      if (s_speed_control)
      {
        UpdateSpeedAlign(now);
      }
      else if ((now - s_state_start_tick) >= ALIGN_TIME_MS)
      {
        s_state = BLDC_STATE_RAMP;
        s_state_start_tick = now;
        s_isr_rpm = START_RPM;
        CommTimer_Start(10u); /* すぐに最初の転流を起こす */
      }
      break;

    case BLDC_STATE_RAMP:
    {
      uint32_t elapsed = now - s_state_start_tick;
      uint32_t base_rpm = CalcRampRpm(elapsed);
      s_isr_rpm = ApplyStabilizer(base_rpm); /* 転流そのものはTIM7割り込みで行う */
      UpdateVfScale(now, base_rpm);
      if (!UpdateOpenLoopGuard(now))
      {
        break;
      }
      if (base_rpm >= s_target_rpm)
      {
        s_state = BLDC_STATE_RUN;
      }
      break;
    }

    case BLDC_STATE_RUN:
      s_isr_rpm = ApplyStabilizer(s_target_rpm);
      UpdateVfScale(now, s_target_rpm);
      (void)UpdateOpenLoopGuard(now);
      break;

    case BLDC_STATE_HOLD:
      /* 電流フィードバックで変わった実効Dutyを反映する(転流はしない) */
      ApplyStep(s_step_index, s_effective_duty);
      break;

    case BLDC_STATE_SPEED:
    {
      Encoder_Update(); /* 転流位置の判定に最新のカウントを使う */
      RecordEncoderEdge();
      UpdateSpeedControl(now);
      if (s_state != BLDC_STATE_SPEED)
      {
        break; /* 拘束/逆転で停止した */
      }
      /* 電流制限で絞られている間はその整数Duty、それ以外はPIの小数Dutyを出力する */
      float duty = (s_effective_duty < s_run_duty) ? (float)s_effective_duty : s_speed_duty_cmd;
      uint32_t ccr = (uint32_t)((duty * (float)(__HAL_TIM_GET_AUTORELOAD(&htim1) + 1u)) / (float)BLDC_DUTY_MAX);
      uint8_t step = CalcEncoderStep(COMMUTATION_LEAD_STEPS);
      if ((step != s_step_index) || (ccr != s_applied_ccr))
      {
        s_step_index = step;
        s_applied_ccr = ccr;
        ApplyStepCcr(s_step_index, ccr);
      }
      break;
    }

    case BLDC_STATE_TORQUE:
      UpdateTorqueControl(now);
      break;

    default:
      break;
  }
}
