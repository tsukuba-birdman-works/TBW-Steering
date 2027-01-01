/*
  IcsServo.ino
  近藤科学サーボ(ICS 3.5/3.6) を RS485 経由で動かすための関数

  [通信経路]
    ESP32(UART 8E1) -> MAX3490(Steering_27基板) ==LANケーブル==>
      MAX3490(Servo_27基板) -> ICS信号線(SIG) -> 近藤サーボ

  [ICS ポジション指令の形式] (3バイト送信 / 3バイト返信)
    送信: [0x80 | ID] [位置の上位7bit] [位置の下位7bit]
    返信: [ID       ] [現在位置の上位7bit] [現在位置の下位7bit]
    ・コマンドバイトだけ最上位bitが1、データバイトは必ず最上位bitが0
      -> 途中でノイズが入ってもサーボは次のコマンドバイトで同期し直せる
    ・偶数パリティ(8E1)で1bit化けはサーボ側が捨ててくれる

  [ノイズ対策としてやっていること]
    1. 送信前に受信バッファのゴミを捨てる
    2. 送信が最後のビットまで終わってから受信に切り替える(flush)
    3. 返事の ID・データの最上位bit をチェックし、化けていたらエラーとして数える
    4. 自分の送信がエコーで返ってくるので読み飛ばす(Servo_27基板では必ず返ってくる)
    5. 指令値は必ず ICS_POS_MIN~ICS_POS_MAX に制限してから送る
    6. 返事が来なくても待ち時間は ICS_RESPONSE_TIMEOUT_US で打ち切る(制御が止まらない)
    7. 連続でエラーになったら「通信断」をシリアルに1回だけ表示(表示し過ぎで制御が遅れないように)
*/

#include "property.h"


//------------------------------------------------------------------
// 送受信の切り替え(DE,/RE 端子のあるRS485モジュール用。ICS_DIR_PIN が -1 なら何もしない)
//------------------------------------------------------------------
static inline void ics_dir_tx(){
#if ICS_DIR_PIN >= 0
  digitalWrite(ICS_DIR_PIN, HIGH);
  delayMicroseconds(ICS_DIR_SETUP_US); //トランシーバの送信回路が立ち上がるのを待つ
#endif
}

static inline void ics_dir_rx(){
#if ICS_DIR_PIN >= 0
  digitalWrite(ICS_DIR_PIN, LOW);
#endif
}

//受信バッファに溜まったゴミ(ノイズで拾った値など)を捨てる
static void ics_clear_rx(){
  while (ICS_SERIAL.available() > 0) {
    ICS_SERIAL.read();
  }
}


//------------------------------------------------------------------
// 初期化
//------------------------------------------------------------------
void ics_begin(){
#if ICS_DIR_PIN >= 0
  digitalWrite(ICS_DIR_PIN, LOW); //先に LOW を設定してから出力にする(起動時に送信状態にしない)
  pinMode(ICS_DIR_PIN, OUTPUT);
  digitalWrite(ICS_DIR_PIN, LOW);
#endif

  // ICS は 8bit / 偶数パリティ / ストップ1bit (8E1)
  ICS_SERIAL.begin(ICS_BAUDRATE, SERIAL_8E1, ICS_RX_PIN, ICS_TX_PIN);
  delay(20);
  ics_clear_rx();

  Serial.print("ICS(RS485) begin: baud=");
  Serial.print(ICS_BAUDRATE);
  Serial.print(" TX="); Serial.print(ICS_TX_PIN);
  Serial.print(" RX="); Serial.print(ICS_RX_PIN);
  Serial.print(" DIR="); Serial.println(ICS_DIR_PIN);
}


//------------------------------------------------------------------
// パルス幅[us] -> ICS ポジション値 の変換
//   近藤サーボのPWM仕様(700~2300us、中心1500us)とICS(3500~11500、中心7500)は
//   ちょうど5倍の関係なので、今までのパルス幅[us]の設定値をそのまま使える。
//     700us -> 3500 / 1500us -> 7500 / 2300us -> 11500
//------------------------------------------------------------------
int ics_us_to_pos(int pulse_us, bool reverse){
  int pos = pulse_us * 5;
  if (reverse) {
    pos = ICS_POS_CENTER * 2 - pos; //中心(7500)で折り返す
  }
  return constrain(pos, ICS_POS_MIN, ICS_POS_MAX);
}


//------------------------------------------------------------------
// サーボからの返事を受け取る(ノイズ混入に強いスライディング同期)
//   tx : 送ったコマンド(エコー判定・ID照合に使う)
//   rx : 受け取った返事3バイトの格納先
//   戻り値 : true=3バイト受け取れた / false=タイムアウト
//------------------------------------------------------------------
static bool ics_read_reply(const uint8_t* tx, uint8_t* rx){
  uint8_t ring[6]; //エコー(3バイト)＋返信(3バイト)が重なっても処理できるバッファ
  int count = 0;
  bool echo_skipped = false;
  unsigned long start_us = micros();

  while (micros() - start_us < ICS_RESPONSE_TIMEOUT_US) {
    if (ICS_SERIAL.available() <= 0) continue;

    uint8_t b = (uint8_t)ICS_SERIAL.read();

    if (count < (int)sizeof(ring)) {
      ring[count++] = b;
    } else {
      // バッファ満杯時は古い1バイトを捨てて左にシフト(スライディング)
      for (int i = 0; i < (int)sizeof(ring) - 1; i++) ring[i] = ring[i + 1];
      ring[sizeof(ring) - 1] = b;
    }

    // 1. エコーバック(送信コマンド3バイト)の検出と破棄
    if (!echo_skipped && count >= 3) {
      if (ring[0] == tx[0] && ring[1] == tx[1] && ring[2] == tx[2]) {
        echo_skipped = true;
        // エコーの3バイトを取り除く
        int remain = count - 3;
        for (int i = 0; i < remain; i++) ring[i] = ring[i + 3];
        count = remain;
        continue;
      }
    }

    // 2. サーボからの返答パケット同期探索
    //    返答の1バイト目は必ず MSBが0 かつ IDが一致 (tx[0] & 0x7F)
    //    2・3バイト目はデータなので必ず MSBが0
    while (count >= 3) {
      if ((ring[0] == (tx[0] & 0x7F)) && !(ring[1] & 0x80) && !(ring[2] & 0x80)) {
        rx[0] = ring[0];
        rx[1] = ring[1];
        rx[2] = ring[2];
        return true; // 正常な返答パケットを補足
      }
      // 先頭バイトが不正なノイズであれば1バイト捨てて次の同期を探す
      for (int i = 0; i < count - 1; i++) ring[i] = ring[i + 1];
      count--;
    }
  }
  return false;
}


//------------------------------------------------------------------
// ポジション指令を1回送る
//   id           : サーボID (0~31)
//   pos          : ICSポジション値 (3500~11500 に制限して送る)
//   feedback_pos : サーボが返してきた現在位置の格納先 (読めなかったら -1)
//   戻り値       : true=正しい返事あり / false=返事なし・化け
//------------------------------------------------------------------
bool ics_set_position(uint8_t id, int pos, int* feedback_pos){
  if (feedback_pos != NULL) *feedback_pos = -1;

  pos = constrain(pos, ICS_POS_MIN, ICS_POS_MAX); //安全のため必ず範囲内にする

  uint8_t tx[3];
  tx[0] = 0x80 | (id & 0x1F);   //ポジション指令コマンド + ID
  tx[1] = (pos >> 7) & 0x7F;    //位置 上位7bit
  tx[2] = pos & 0x7F;           //位置 下位7bit

  ics_clear_rx();               //1. ゴミを捨てる
  ics_dir_tx();                 //2. 送信モード
  ICS_SERIAL.write(tx, 3);
  ICS_SERIAL.flush();           //3. 最後のビットまで送り終わるのを待つ
  ics_dir_rx();                 //4. 受信モードに戻す

#if ICS_READ_RESPONSE
  uint8_t rx[3];
  if (!ics_read_reply(tx, rx)) return false;        //返事なし

  if (rx[0] != (tx[0] & 0x7F)) return false;        //IDが違う(化け or 別のサーボ)
  if ((rx[1] & 0x80) || (rx[2] & 0x80)) return false; //データの最上位bitが1 = 化け

  if (feedback_pos != NULL) *feedback_pos = (rx[1] << 7) | rx[2];
  return true;
#else
  return true;
#endif
}


//------------------------------------------------------------------
// 通信結果を記録する(連続エラーで通信断と判定、復帰も表示)
//------------------------------------------------------------------
static const char* ics_servo_name(ServoSet* servo_p){
  return (servo_p->name == RUDDER) ? "RUDDER" : "ELEVATOR";
}

static void ics_record_result(ServoSet* servo_p, bool ok, int feedback_pos){
  IcsStatus* st = &servo_p->ics;
  st->tx_count++;

  if (ok) {
    st->ok_count++;
    st->last_feedback_pos = feedback_pos;
    if (st->lost) {
      st->lost = false;
      Serial.print("\n[INFO] "); Serial.print(ics_servo_name(servo_p));
      Serial.print(" servo (ID "); Serial.print(servo_p->ics_id);
      Serial.println(") communication recovered.");
    }
    st->consecutive_err = 0;
    return;
  }

  st->err_count++;
  if (st->consecutive_err < 30000) st->consecutive_err++;

  if (!st->lost && st->consecutive_err >= ICS_LOST_COUNT) {
    st->lost = true;
    st->last_feedback_pos = -1;
    Serial.print("\n[WARN] "); Serial.print(ics_servo_name(servo_p));
    Serial.print(" servo (ID "); Serial.print(servo_p->ics_id);
    Serial.println(") NO RESPONSE! check RS485 / ICS wiring, power, servo ID.");
  }
}


//------------------------------------------------------------------
// サーボを動かす(ICSポジション値 3500~11500 で最高分解能ダイレクト指定)
//   ・近藤サーボ本来の8000段階分解能(約0.033度単位)を100%引き出して細かく動かします
//   ・回転方向反転(reverse)を適用
//   ・安全のため ICS_POS_MIN~ICS_POS_MAX の範囲に必ず制限
//   ・通信結果を記録
//------------------------------------------------------------------
void ics_drive_pos(ServoSet* servo_p, int pos){
  pos = constrain(pos, ICS_POS_MIN, ICS_POS_MAX);
  if (servo_p->reverse) {
    pos = ICS_POS_CENTER * 2 - pos; //中心(7500)で折り返す
  }
  pos = constrain(pos, ICS_POS_MIN, ICS_POS_MAX);

  int feedback_pos = -1;
  bool ok = ics_set_position(servo_p->ics_id, pos, &feedback_pos);

  servo_p->ics.last_cmd_pos = pos;
  ics_record_result(servo_p, ok, feedback_pos);
}


//------------------------------------------------------------------
// サーボを動かす(従来のパルス幅[us]指定用ラッパー)
//------------------------------------------------------------------
void ics_drive(ServoSet* servo_p, int pulse_us){
  pulse_us = constrain(pulse_us, servo_p->pulse_min_val, servo_p->pulse_max_val);
  int pos = pulse_us * 5;
  ics_drive_pos(servo_p, pos);
}


//------------------------------------------------------------------
// 通信状態を表示する(シリアルコマンド "st" や起動時に使う)
//------------------------------------------------------------------
void ics_print_status(ServoSet* servo_p){
  IcsStatus* st = &servo_p->ics;
  Serial.print("\n[ICS "); Serial.print(ics_servo_name(servo_p)); Serial.println("]");
  Serial.print(" id            : "); Serial.println(servo_p->ics_id);
  Serial.print(" reverse       : "); Serial.println(servo_p->reverse ? "true" : "false");
  Serial.print(" cmd_pos       : "); Serial.println(st->last_cmd_pos);
#if ICS_READ_RESPONSE
  Serial.print(" feedback_pos  : "); Serial.println(st->last_feedback_pos);
  Serial.print(" tx / ok / err : ");
  Serial.print(st->tx_count); Serial.print(" / ");
  Serial.print(st->ok_count); Serial.print(" / ");
  Serial.println(st->err_count);
  Serial.print(" state         : "); Serial.println(st->lost ? "NO RESPONSE" : "OK");
#else
  Serial.println(" (ICS_READ_RESPONSE = 0 : response is not checked)");
#endif
}
