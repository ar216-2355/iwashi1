/*
 * iwashi1(STM32G474)とUARTで通信するArduino Nano用スケッチ
 *
 * 配線:
 *   STM32 PB6(TX) ---------------------> Nano D10 (SoftwareSerial RX)
 *   STM32 PB7(RX) <---[1kΩ]---+-------- Nano D11 (SoftwareSerial TX)
 *                             |
 *                           [2kΩ]       (5V → 3.3Vに分圧)
 *                             |
 *   STM32 GND -----------------+-------- Nano GND   (GNDは必ず共通にする)
 *
 *   スタートスイッチ ---------------------- Nano D2 と GND の間(内部プルアップを使うので抵抗は不要)
 *
 *   サーボ 信号線(黄/橙) ---------------- Nano D9
 *   サーボ 電源(赤) --------------------- 5V(SG90程度ならNanoの5Vでよい。大きいサーボは別電源)
 *   サーボ GND(茶/黒) ------------------- Nano GND (別電源の場合もGNDは共通にする)
 *
 * 動作:
 *   - PCのシリアルモニタ(115200bps, 改行は「LFのみ」か「CRおよびLF」)に打ったコマンドを
 *     そのままSTM32へ送る(例: START, STOP, RPM 1440, STATUS, STREAM 200, HELP)
 *   - STM32から届いたSTAT行を解析して、読みやすい形でPCに表示する
 *   - 歯車が1回転するたびに届く「EVT GEAR n」でNanoのLED(D13)を反転する
 *   - D2がGNDと導通した瞬間に、次の一連の動作(ショー)を始める
 *       1. STM32へSTARTを送り、バーサライタ(BLDC)を回し始める
 *       2. 動画の長さ(VIDEO_DURATION_MS)が経ったらSTOPを送る
 *       3. 歯車の位置が動かなくなる(完全に止まる)まで待つ
 *       4. 連続回転サーボをSERVO_SPIN_MSの間回して止める
 *     導通したままでも1回だけ始める。ショーの途中でD2が導通しても無視する
 *   - 「SERVO <角度0〜180>」はSTM32へ送らずNanoで処理し、D9のサーボを動かす
 *     (「SERVO」だけなら現在の角度を表示、「SERVO OFF」でパルスを止めて脱力させる)
 *
 * STM32側: 38400bps 8N1、1行=ASCII+改行。応答は OK ... / ERR ... / STAT ... / EVT ...
 */
#include <SoftwareSerial.h>

const uint8_t PIN_STM_RX = 10; // ← STM32 PB6
const uint8_t PIN_STM_TX = 11; // → STM32 PB7
const long STM_BAUD = 38400;   // STM32側(usart.c)と合わせる

SoftwareSerial stm(PIN_STM_RX, PIN_STM_TX);

// ---- ショーの設定 ----
const unsigned long VIDEO_DURATION_MS = 20000UL; // 動画の長さ[ms]。STARTを送ってからSTOPを送るまでの時間
const unsigned long SERVO_SPIN_MS = 10000UL;     // サーボを回す時間[ms]
const int SERVO_SPIN_DEG = 180;  // 連続回転サーボの速度: 90=停止、180=正転最高速、0=逆転最高速
const float STOPPED_TOLERANCE_DEG = 0.5f;          // 歯車の位置の変化がこれ未満なら止まっているとみなす
const uint8_t STOPPED_CONFIRM_COUNT = 3;           // 止まっているSTATが連続何回で「完全に停止」とするか(0.5秒ごと→約1.5秒)

enum ShowState { SHOW_IDLE, SHOW_VIDEO, SHOW_WAIT_STOP, SHOW_SERVO };
void startShow(); // スタートスイッチから呼ぶ(本体はsetup()の前)

// ---- スタートスイッチ(D2) ----
const uint8_t PIN_START_SW = 2;       // GNDと導通でON
const unsigned long SW_DEBOUNCE_MS = 30; // チャタリングを無視する時間
bool swStable = false;                // チャタリング除去後の状態(true=導通)
bool swRaw = false;
unsigned long swChangedMs = 0;

// 導通した瞬間(OFF→ON)だけSTARTを送る
void updateStartSwitch() {
  bool raw = (digitalRead(PIN_START_SW) == LOW);
  unsigned long now = millis();
  if (raw != swRaw) {
    swRaw = raw;
    swChangedMs = now;
  }
  if ((raw != swStable) && (now - swChangedMs >= SW_DEBOUNCE_MS)) {
    swStable = raw;
    if (swStable) {
      Serial.println(F("[スイッチ] D2 ON"));
      startShow();
    }
  }
}

// ---- サーボ(D9) ----
// Servoライブラリは割り込みでパルスを作るため、SoftwareSerialの受信中(割り込み禁止)に
// パルス幅が乱れてサーボがガタつく。そこでTimer1のハードウェアPWM(OC1A=D9)で直接出す。
// (Timer1を使うのでServoライブラリとD9/D10のanalogWriteは使えない。D10はSoftwareSerialのRXとして普通に使える)
const uint8_t PIN_SERVO = 9;         // OC1A。変更不可
const uint16_t SERVO_MIN_US = 500;   // 0°のパルス幅[us]。サーボに合わせて調整する(SG90: 500〜2400)
const uint16_t SERVO_MAX_US = 2400;  // 180°のパルス幅[us]
int servoDeg = -1;                   // 現在の角度(-1: 未出力/脱力中)

void servoWrite(int deg) {
  deg = constrain(deg, 0, 180);
  uint16_t us = SERVO_MIN_US + (uint32_t)(SERVO_MAX_US - SERVO_MIN_US) * deg / 180;
  if (servoDeg < 0) {
    // Timer1: Fast PWM(TOP=ICR1)、8分周で0.5us/カウント、周期20ms(50Hz)
    pinMode(PIN_SERVO, OUTPUT);
    TCCR1A = _BV(COM1A1) | _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
    ICR1 = 40000 - 1;
  }
  OCR1A = us * 2; // 次の周期から反映される(ダブルバッファ)ので途中で切り替えても乱れない
  servoDeg = deg;
}

void servoOff() {
  TCCR1A = 0;
  TCCR1B = 0;
  digitalWrite(PIN_SERVO, LOW);
  servoDeg = -1;
}

// 「SERVO ...」ならNanoで処理してtrueを返す(STM32には送らない)
bool handleServoCommand(char *line) {
  if (strncasecmp(line, "SERVO", 5) != 0 || (line[5] != '\0' && line[5] != ' ')) return false;
  char *arg = line + 5;
  while (*arg == ' ') arg++;
  if (*arg == '\0') {
    Serial.print(F("[サーボ] "));
    if (servoDeg < 0) Serial.println(F("脱力中"));
    else { Serial.print(servoDeg); Serial.println(F("°")); }
  } else if (strcasecmp(arg, "OFF") == 0) {
    servoOff();
    Serial.println(F("[サーボ] 脱力しました"));
  } else {
    char *end;
    long deg = strtol(arg, &end, 10);
    if (end == arg || *end != '\0' || deg < 0 || deg > 180) {
      Serial.println(F("[サーボ] 角度は0〜180で指定してください (例: SERVO 90)"));
    } else {
      servoWrite((int)deg);
      Serial.print(F("[サーボ] "));
      Serial.print(deg);
      Serial.println(F("°"));
    }
  }
  return true;
}

// STAT行を解析した結果
struct Status {
  unsigned long t;   // STM32起動からの時間[ms]
  bool running;      // 回転中か
  int state;         // 0=IDLE,1=ALIGN,5=SPEED など
  long targetRpm;    // 目標回転数[rpm]
  float rpm;         // 実測回転数[rpm]
  long gearRev;      // 歯車の回転数
  float gearDeg;     // 歯車の角度[°]
  bool pb0;          // PB0の出力
  int duty;          // Duty[‰]
  long peakMa;       // ピーク電流[mA]
  unsigned long faults;
};
Status status;
bool statusFresh = false; // 新しいSTATを受け取ったらtrue(ショーの停止判定で使う)

char stmLine[96];
uint8_t stmLen = 0;
char pcLine[64];
uint8_t pcLen = 0;

// ---- STM32へのコマンド送信 ----
void sendCommand(const char *cmd) {
  stm.print(cmd);
  stm.print('\n');
}

void setRpm(long rpm) {
  stm.print(F("RPM "));
  stm.print(rpm);
  stm.print('\n');
}

// ---- 受信行の解析 ----
// "STAT t=123 run=1 st=5 tgt=2400 rpm=2398.5 ..." の key=value を拾う
void parseStatus(char *line) {
  for (char *tok = strtok(line + 5, " "); tok != NULL; tok = strtok(NULL, " ")) {
    char *eq = strchr(tok, '=');
    if (eq == NULL) continue;
    *eq = '\0';
    const char *key = tok;
    const char *val = eq + 1;
    if      (strcmp(key, "t") == 0)    status.t = strtoul(val, NULL, 10);
    else if (strcmp(key, "run") == 0)  status.running = (atoi(val) != 0);
    else if (strcmp(key, "st") == 0)   status.state = atoi(val);
    else if (strcmp(key, "tgt") == 0)  status.targetRpm = atol(val);
    else if (strcmp(key, "rpm") == 0)  status.rpm = atof(val);
    else if (strcmp(key, "rev") == 0)  status.gearRev = atol(val);
    else if (strcmp(key, "deg") == 0)  status.gearDeg = atof(val);
    else if (strcmp(key, "pb0") == 0)  status.pb0 = (atoi(val) != 0);
    else if (strcmp(key, "duty") == 0) status.duty = atoi(val);
    else if (strcmp(key, "ipk") == 0)  status.peakMa = atol(val);
    else if (strcmp(key, "flt") == 0)  status.faults = strtoul(val, NULL, 10);
  }

  Serial.print(F("[状態] "));
  Serial.print(status.running ? F("回転中 ") : F("停止 "));
  Serial.print(F("目標="));   Serial.print(status.targetRpm);
  Serial.print(F("rpm 実測=")); Serial.print(status.rpm, 1);
  Serial.print(F("rpm 歯車=")); Serial.print(status.gearRev);
  Serial.print(F("回+"));     Serial.print(status.gearDeg, 1);
  Serial.print(F("° PB0="));  Serial.print(status.pb0 ? 1 : 0);
  Serial.print(F(" duty="));  Serial.print(status.duty / 10.0, 1);
  Serial.print(F("% 停止回数=")); Serial.println(status.faults);
  statusFresh = true;
}

void handleStmLine(char *line) {
  if (strncmp(line, "STAT ", 5) == 0) {
    parseStatus(line);
  } else if (strncmp(line, "EVT GEAR ", 9) == 0) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    Serial.print(F("[歯車] "));
    Serial.print(atol(line + 9));
    Serial.println(F("回転"));
  } else if (strncmp(line, "EVT FAULT", 9) == 0) {
    Serial.print(F("[警告] 保護停止: "));
    Serial.println(line + 10);
  } else if (strcmp(line, "EVT BOOT") == 0) {
    Serial.println(F("[STM32] 起動しました"));
    sendCommand("STREAM 500"); // STM32が再起動したら状態の定期送信を頼み直す
  } else {
    Serial.print(F("[STM32] ")); // OK ... / ERR ... はそのまま表示
    Serial.println(line);
  }
}

// 改行までを1行として集める。戻り値: 1行そろったらtrue
bool readLine(Stream &port, char *buf, uint8_t &len, uint8_t size) {
  while (port.available()) {
    char c = (char)port.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      len = 0;
      return true;
    }
    if (len < size - 1) buf[len++] = c;
  }
  return false;
}

// ---- ショー(バーサライタ → 停止待ち → サーボ)の状態機械 ----
ShowState showState = SHOW_IDLE;
unsigned long showStateMs = 0;
float lastGearPos = 0.0f;  // 前回のSTATでの歯車の位置[°](回転数×360+角度)
uint8_t stoppedCount = 0;

void setShowState(ShowState next) {
  showState = next;
  showStateMs = millis();
}

void startShow() {
  if (showState != SHOW_IDLE) {
    Serial.println(F("[ショー] 実行中なので無視します"));
    return;
  }
  Serial.println(F("[ショー] 開始: バーサライタを回します"));
  sendCommand("START");
  setShowState(SHOW_VIDEO);
}

void updateShow() {
  unsigned long elapsed = millis() - showStateMs;
  switch (showState) {
    case SHOW_IDLE:
      break;

    case SHOW_VIDEO:
      if (elapsed >= VIDEO_DURATION_MS) {
        Serial.println(F("[ショー] 動画終了: バーサライタを止めます"));
        sendCommand("STOP");
        statusFresh = false;
        stoppedCount = 0;
        lastGearPos = status.gearRev * 360.0f + status.gearDeg;
        setShowState(SHOW_WAIT_STOP);
      }
      break;

    case SHOW_WAIT_STOP:
      // 惰性で回っている間も歯車の位置はエンコーダで数え続けているので、
      // STATごとの位置の変化がほぼ0になり、それが続いたら完全に停止したとみなす
      if (statusFresh) {
        statusFresh = false;
        float pos = status.gearRev * 360.0f + status.gearDeg;
        bool still = !status.running && (fabs(pos - lastGearPos) < STOPPED_TOLERANCE_DEG);
        stoppedCount = still ? (uint8_t)(stoppedCount + 1) : 0;
        lastGearPos = pos;
        if (stoppedCount >= STOPPED_CONFIRM_COUNT) {
          Serial.println(F("[ショー] 停止を確認: サーボを回します"));
          servoWrite(SERVO_SPIN_DEG);
          setShowState(SHOW_SERVO);
        }
      }
      break;

    case SHOW_SERVO:
      if (elapsed >= SERVO_SPIN_MS) {
        servoOff(); // パルスを止めると連続回転サーボは止まる(90°のパルスより確実)
        Serial.println(F("[ショー] 終了"));
        setShowState(SHOW_IDLE);
      }
      break;
  }
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_START_SW, INPUT_PULLUP);
  // 起動時にすでに導通していた場合も「導通した」とみなして回し始める
  swRaw = (digitalRead(PIN_START_SW) == LOW);
  swChangedMs = millis();
  Serial.begin(115200);
  stm.begin(STM_BAUD);
  Serial.println(F("iwashi1 UARTブリッジ: コマンドを入力してください (HELPで一覧、サーボは SERVO 0〜180)"));

  // 起動直後はD11の切り替わりがノイズとしてSTM32に届き、その行は捨てられるので、
  // 先に空行を送ってノイズの行を終わらせておく
  delay(20);
  stm.print('\n');
  sendCommand("PING");
  delay(50); // SoftwareSerialは送信中に受信できないので、応答(OK PONG)を受け取ってから次を送る
  if (readLine(stm, stmLine, stmLen, sizeof(stmLine))) {
    handleStmLine(stmLine);
  }
  sendCommand("STREAM 500"); // 0.5秒ごとに状態を送ってもらう
}

void loop() {
  updateStartSwitch();
  updateShow();
  if (readLine(stm, stmLine, stmLen, sizeof(stmLine))) {
    handleStmLine(stmLine);
  }
  if (readLine(Serial, pcLine, pcLen, sizeof(pcLine))) {
    if (!handleServoCommand(pcLine)) {
      sendCommand(pcLine); // サーボ以外はPCで打ったコマンドをそのままSTM32へ転送
    }
  }

  // 例: Nanoのプログラムから操作する場合はこのように書く
  //   sendCommand("START");
  //   setRpm(1440);
  //   sendCommand("STOP");
  //   servoWrite(90);   // サーボを90°へ
  //   servoOff();       // サーボを脱力
}
