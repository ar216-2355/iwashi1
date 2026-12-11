#ifndef APP_COMM_UARTCOMM_H
#define APP_COMM_UARTCOMM_H

/*
 * USART1(PB6=TX, PB7=RX, 38400bps 8N1)で行単位のテキストコマンドを受け付ける。
 * 1行 = ASCII文字列 + 改行(LF。CRは無視)。大文字/小文字は区別しない。
 *
 *   コマンド          応答                 内容
 *   PING              OK PONG              疎通確認
 *   START             OK START             速度制御で回し始める(回転中なら OK RUNNING)
 *   STOP              OK STOP              即停止(全相Hi-Z)
 *   RPM <10-5000>     OK RPM <n>           目標回転数(モータ軸)。回転中でも即追従する
 *   STATUS (または ?) STAT ...             状態を1行で返す
 *   STREAM <ms>       OK STREAM <ms>       STAT行を<ms>ごとに送り続ける(0で停止、最小20)
 *   KNOB              OK KNOB act=.. ...   ハプティックノブの状態(下記)
 *   KNOB <モード>     OK KNOB <モード>     FREE/DETENT/LIMIT/SPRING。停止中ならトルク制御を開始する
 *                                          (約1.4秒のアライメント中はつまみに触らないこと)
 *   KNOB OFF          OK KNOB OFF          ハプティックノブを止める(全相Hi-Z)
 *   DET <2-40>        OK DET <n>           1回転あたりのクリック数
 *   STR <0-100>       OK STR <n>           クリック/バネの強さ[Duty‰]
 *   RANGE <2-200>     OK RANGE <n>         LIMITモードのクリック位置の数(0〜n-1)
 *   HELP              OK HELP ...          コマンド一覧
 *   それ以外          ERR <理由>
 *
 * STAT行(key=value をスペース区切り、並び順は固定):
 *   STAT t=<起動からの時間ms> run=<0/1> st=<状態> tgt=<目標rpm> rpm=<実測rpm(小数1桁)>
 *        rev=<歯車の回転数> deg=<歯車角度(小数1桁)> pb0=<0/1> duty=<Duty‰> ipk=<ピーク電流mA> flt=<停止回数>
 *
 * KNOB応答: OK KNOB act=<0/1> ready=<アライメント完了0/1> mode=<モード> det=<クリック数> str=<強さ>
 *           range=<段数> pos=<位置カウント(1回転200)> idx=<クリック番号> trq=<トルク指令Duty(小数1桁)>
 *
 * 要求しなくても送られてくる行:
 *   EVT BOOT              起動した
 *   EVT GEAR <rev>        歯車が1回転した(PB0がHIGHになった瞬間)
 *   EVT KNOB <番号>       ハプティックノブのクリック番号が変わった
 *   EVT FAULT <種類>      保護で停止した(SPEED=拘束/逆転, NFAULT=ゲートドライバ, OCP=過電流, DESYNC=オープンループの脱調)
 */

/**
  * @brief  受信を開始してEVT BOOTを送る。MX_USART1_UART_Init()の後に呼ぶこと。
  */
void UartComm_Init(void);

/**
  * @brief  受信した行の処理と送信を進める。mainループから毎回呼ぶこと(非ブロッキング)。
  */
void UartComm_Update(void);

#endif /* APP_COMM_UARTCOMM_H */
