# 鰯のホスト側ライブラリ（iwashi_host）

鰯（iwashi1 モータ基板）を、DK パネルや ROS 2 などのホストから CAN で使うための C ライブラリです。
HAL・OS に依存せず（C99、C++ からもそのまま使えます）、DK パネルではこれをそのまま使っています。

| ファイル | 内容 |
|---|---|
| `iwashi_host.h` / `iwashi_host.c` | 本体（このフォルダが正。DK は `H7S78_Robomas_Panel/Core/{Inc,Src}` にコピー） |
| `../Core/Inc/App/Comm/ServoCanProtocol.h` | ID・構造体・番号の定義（基板と同じファイル。コピーするときは中身を変えない） |

プロトコルそのものは [../docs/can_protocol.md](../docs/can_protocol.md) を見てください。

## できること
- **状態の受信**：0x38n / 0x39n / 0x3Bn を `iw_rx()` に渡すと、基板ごとに位置・速度・電流・電源電圧・モード・異常・経路の状態を覚えます（`iw_board_t`）。`iw_online()` で 300 ms 以内に状態が来ているかが分かります。
- **指令**：`iw_command(bus, 基板, SCP_MODE_*, 目標値)`、`iw_off()`、経路の通過点 `iw_traj_point()`。キューを通さずにすぐ送ります。
- **設定値**：`iw_param_read()`・`iw_param_write()`・`iw_param_read_all()`・`iw_save()`・`iw_defaults()`・`iw_reboot()`・`iw_set_position()`・`iw_solo()`（単独モードの切り替え・読み出し。結果は `solo`）。基板ごとのキューに入れ、1 つずつ送って応答（0x3An）を待ちます。100 ms（SAVE は 400 ms）応答がなければ送り直し、3 回でだめなら `IW_RES_TIMEOUT` で終わります。応答で分かった値は `param[]` に入ります（ほかのホストの要求への応答でも）。
- **設定値の一覧**：`iw_params[]`（番号・名前・単位・初期値・範囲・整数か・再起動で反映か）、`iw_param_by_name("cur_limit")`。
- **名前**：`iw_mode_name()`・`iw_fault_name()`・`iw_result_name()`・`iw_traj_name()`（ログ用の ASCII）。

## 使い方
```c
#include "iwashi_host.h"

/* 送信: 送れたら 1 */
static int send_can(void *ctx, uint32_t id, const uint8_t *data, uint8_t dlc) { ... }

iw_bus_t bus;                              /* 1 本の CAN バスに 1 つ（基板 1〜16） */
iw_init(&bus, send_can, ctx);
bus.on_reply = on_reply;                   /* 省略可: 設定値の要求が終わったとき */

/* 受信したら */
iw_rx(&bus, id, is_ext || is_rtr, data, dlc, now_ms);
/* 1〜10 ms ごとに（設定値の要求を進める） */
iw_poll(&bus, now_ms);

/* 使う */
iw_command(&bus, 1, SCP_MODE_SPEED, 120.0f);          /* 基板 1 を 120 rpm */
iw_param_write(&bus, 1, SCP_P_SPD_KP, 0.003f);
iw_save(&bus, 1);
const iw_board_t *b = iw_board(&bus, 1);
printf("%.1f deg %.1f rpm %s\n", b->position_deg, b->speed_rpm, iw_mode_name(b->mode));
```
- 時刻 `now_ms` はホストのミリ秒（32 bit で一周しても大丈夫）。
- スレッド安全ではありません。`iw_rx()`・`iw_poll()`・ほかの関数は同じスレッド（ROS 2 なら同じコールバックグループ）から呼んでください。
- 電圧・電流・速度は、基板の `CMD_TIMEOUT_MS` を使うなら、その時間より短い間隔で送り続けてください（DK は 20 ms ごと）。位置・感触・原点出しは 1 回でよい指令です。

## ROS 2 から使うとき（設計メモ）
ROS 2 のコードはまだありません。作るときは次の形を想定しています。

```
鰯 ──CAN──> ロボマス制御基板 ──USB──> robomas_bridge ──~/can_rx──> iwashi ノード（このライブラリ）
鰯 <──CAN── ロボマス制御基板 <──USB── robomas_bridge <──~/can_tx── iwashi ノード
```
- **つなぎ方**：`robomas_bridge` はすでに受信フレームを `~/can_rx`、送信を `~/can_tx`（`robomas_msgs/CanFrame`）で扱えるので、ブリッジは変えずに、別のノード（例：`iwashi_node`）を作ります。
  - `~/can_rx` のコールバックで `iw_rx(&bus[msg.bus - 1], msg.id, msg.extended || msg.remote, msg.data.data(), msg.data.size(), now_ms)`。
  - 送信関数で `CanFrame` を作って `~/can_tx` に publish（`bus` は ctx に入れておく）。
  - タイマー（10 ms）で `iw_poll()` と、電圧・電流・速度の指令の送り直し。
- **バスと基板の指定**：yaml に名前ごとの `bus`（1〜3）と `board`（1〜16）を書き、`iw_bus_t` をバスの数だけ持つ（DK と同じ）。
- **インターフェースの案**
  | 種類 | 名前 | 中身 |
  |---|---|---|
  | topic（受） | `~/command` | 名前・モード（`SCP_MODE_*` と同じ番号）・目標値 → `iw_command()` |
  | topic（出） | `joint_states` | 位置 [rad]（= deg × π/180）・速度 [rad/s]・電流 |
  | topic（出） | `~/state` | モード・異常・READY・原点なし・電源電圧・経路の状態 |
  | ROS パラメータ | `<名前>.cur_limit` など | `iw_params[].name` を小文字にした名前。変わったら `iw_param_write()`、起動時に `iw_param_read_all()` |
  | service | `~/save`・`~/reboot`・`~/set_position` | `iw_save()`・`iw_reboot()`・`iw_set_position()`。結果は `on_reply` で返す |
  | action | `follow_joint_trajectory` | モード 7（TRAJ）＋ `iw_traj_point()`。`traj_queued` を見て 64 点を超えないように送る |
- **安全**：鰯は制御基板の 0x000 / 0x001 で止まります（`ESTOP_WATCH` = 1）。`robomas_bridge` の非常停止（`~/emergency_stop`）や PC との通信断で制御基板が 0x000 を流すので、鰯も一緒に止まります。止まった後に古い指令で動き出さないよう、ノードは基板のモードが OFF・異常になったら自分の指令も OFF にしてください（DK の `iwashi.c` と同じ）。
- **ホストは 1 つ**：制御基板の USB には DK か PC のどちらか一方がつながります。どちらにつないでも、受信した CAN フレームはそのホストに届きます（制御基板のファーム：受信フレームを PC とパネルの両方に転送）。
