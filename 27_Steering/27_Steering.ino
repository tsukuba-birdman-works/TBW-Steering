/*メインプログラム*/
/*
  27_Steering
  ・ジョイスティックの入力を読み、近藤科学サーボ(ICS)へ RS485 経由で角度指令を送る
  ・通信まわりは IcsServo.ino、操舵の計算は SteeringFunctions.ino にまとめている
  ・ピンや通信設定は property.h で変更する
*/

#include "property.h"
#include "pitch.h"


ServoSet rudder;
ServoSet elevator;

//ジョイスティック入力(ノイズ除去フィルタの状態を持つ)
JoystickInput rudder_joy   = {RUDDER_IN_PIN,   0, false, 0, false, 2048, 2048, 2048};
JoystickInput elevator_joy = {ELEVATOR_IN_PIN, 0, false, 0, false, 2048, 2048, 2048};

// ログ用変数（move_* で更新され、ロガーが参照する）
volatile int last_rudder_pulse = 0;
volatile int last_elevator_pulse = 0;
volatile int last_rudder_input = 0;
volatile int last_elevator_input = 0;


//通信状態を初期化する
static void init_ics_status(IcsStatus* st){
  st->tx_count = 0;
  st->ok_count = 0;
  st->err_count = 0;
  st->consecutive_err = 0;
  st->last_cmd_pos = ICS_POS_CENTER;
  st->last_feedback_pos = -1;
  st->lost = false;
}


void setup(){
  //通信系のセットアップ
  Serial.begin(115200);

  // 近藤サーボ(ICS) + RS485 通信の初期化
  // ※ 必ずSDなどの初期化より先に行うこと。
  //   MAX3490 は常に送信状態なので、TXピンが決まらない間は不定な信号がサーボへ流れうる。
  //   先にUARTを開始して、TXを「何も送っていない状態(HIGH)」にしておく。
  ics_begin();

  EEPROM.begin(1024);
  Wire.begin();

  // ロガー初期化（SD/RTC ログ）
  extern void loggerSetup();
  loggerSetup();

//ラダーのセットアップ
  Serial.println("\nrudder setup begin.");
  rudder.name = RUDDER;
  rudder.ics_id = RUDDER_ICS_ID;          //サーボID (property.h で設定)
  rudder.reverse = false;                 //回転方向が逆なら true にする
  init_ics_status(&rudder.ics);
  rudder.pulse_min_val = 830;             //サーボごとに変える!! (パルス幅[us]換算。ICS値はこの5倍)
  rudder.pulse_max_val = 2220;            //サーボごとに変える!!
  rudder.input_min_val = 0;               //ジョイスティックごとに変える!!
  rudder.input_max_val = 4095;            //ジョイスティックごとに変える!!
  rudder.input_neutral_val = 1880;        //ジョイスティックごとに変える!!
  rudder.input_neutral_margin_val = 100;

  rudder.eepromAddress_up_low = 0;
  rudder.eepromAddress_up_high = 1;
  rudder.eepromAddress_neutral_low = 2;
  rudder.eepromAddress_neutral_high = 3;
  rudder.eepromAddress_down_low = 4;
  rudder.eepromAddress_down_high = 5;

  load_EEPROM(&rudder);
  Serial.println("rudder setup completed.");


  //エレベーターのセットアップ
  Serial.println("\nelevator setup begin.");
  elevator.name = ELEVATOR;
  elevator.ics_id = ELEVATOR_ICS_ID;      //サーボID (property.h で設定)
  elevator.reverse = false;               //回転方向が逆なら true にする
  init_ics_status(&elevator.ics);
  elevator.pulse_min_val = 830;           //サーボごとに変える!! (パルス幅[us]換算。ICS値はこの5倍)
  elevator.pulse_max_val = 2220;          //サーボごとに変える!!
  elevator.input_min_val = 0;             //ジョイスティックごとに変える!!
  elevator.input_max_val = 4095;          //ジョイスティックごとに変える!!
  elevator.input_neutral_val = 2080;      //ジョイスティックごとに変える!!
  elevator.input_neutral_margin_val = 100; //ジョイスティックごとに変える!!

  elevator.eepromAddress_up_low = 6;
  elevator.eepromAddress_up_high = 7;
  elevator.eepromAddress_neutral_low = 8;
  elevator.eepromAddress_neutral_high = 9;
  elevator.eepromAddress_down_low = 10;
  elevator.eepromAddress_down_high = 11;
  elevator.eepromAddress_trim_up_low = 12;
  elevator.eepromAddress_trim_up_high = 13;
  elevator.eepromAddress_trim_down_low = 14;
  elevator.eepromAddress_trim_down_high = 15;

  load_EEPROM(&elevator);
  
  // デフォルト値設定（EEPROMにない異常値の場合）
  if (elevator.trim_up_val < elevator.pulse_min_val || elevator.trim_up_val > elevator.pulse_max_val) {
    elevator.trim_up_val = elevator.neutral_val;
  }
  if (elevator.trim_down_val < elevator.pulse_min_val || elevator.trim_down_val > elevator.pulse_max_val) {
    elevator.trim_down_val = elevator.neutral_val;
  }
  elevator.trim_mode = NEUTRAL; // 起動時はトリム固定なし
  Serial.println("elevator setup completed.");

  //ジョイスティックの中立と両端の値: "jcal" で測って保存した値があれば、上の input_* の代わりに使う
  joystick_calibration_load();

  //トリムスイッチのセットアップ
  trim_switch_setup();

  //ジョイスティックのセットアップ(断線検知が有効なら、線が抜けていないかをサーボを動かす前に確かめる)
  joystick_setup(&rudder_joy,   rudder.input_neutral_val);
  joystick_setup(&elevator_joy, elevator.input_neutral_val);

  //ラダーとエレベーターを、今のスティックとトリムの位置に動かす
  //(飛行中に再起動しても舵が中立に戻らないように、最初の指令からスティックの位置を送る)
  //(サーボの電源が入ってから通信できるまで少しかかるので、返事が来るまで最大約0.5秒くり返す)
  for (int i = 0; i < 50; i++) {
    move_rudder(&rudder, read_joystick(&rudder_joy));
    move_elevator(&elevator, read_joystick(&elevator_joy));
#if ICS_READ_RESPONSE
    if (rudder.ics.ok_count > 0 && elevator.ics.ok_count > 0) break;
#else
    break;
#endif
    delay(CONTROL_PERIOD_MS);
  }

  //現在の操舵情報を表示
  print_steer_info(&rudder);
  print_steer_info(&elevator);

  //サーボとの通信確認(起動時に1回)
  ics_print_status(&rudder);
  ics_print_status(&elevator);
#if ICS_READ_RESPONSE
  if (rudder.ics.ok_count == 0)   Serial.println("[WARN] RUDDER servo did not respond at startup.");
  if (elevator.ics.ok_count == 0) Serial.println("[WARN] ELEVATOR servo did not respond at startup.");
#endif

  //シリアルモニタの使い方を表示
  Serial.println("\n[USAGE]");
  Serial.println(" push following command as,");
  Serial.println(" rudder   : RIGHT/N/LEFT -> [rr/rn/rl]+(number)");
  Serial.println(" elevator : UP/N/DOWN -> [eu/en/ed]+(number)");
  Serial.println(" elevator trim(fix) : TRIMUP/TRIMDOWN -> [etu/etd]+(number)");
  Serial.println(" elevator trim(release) : send [en]+(neutral pulse)");
  Serial.println(" status (steer + ICS communication) : [st]");
  Serial.println(" check again : [ck]");
  Serial.println(" joystick calibration : start -> [jcal], back to default -> [jreset]");
  Serial.println(" (Ex) => \"etu1500\" means \"ELEVATOR TRIMUP fixed at 1500us\"");
  Serial.println(" (Ex) => \"en1450\"  means \"ELEVATOR trim released, neutral=1450us\"");
}


void loop(){
  //シリアル入力は非ブロッキングで処理
  update_steer_info_from_Serial();

  // サーボへの指令は CONTROL_PERIOD_MS ごとに一定周期で送る。
  // ・速すぎる送信でRS485/ICSの線を埋めないため
  // ・ノイズで1回化けても、次の周期(10ms後)に最新値で上書きされるため
  static unsigned long last_control_ms = 0;
  unsigned long now_ms = millis();
  if (now_ms - last_control_ms >= CONTROL_PERIOD_MS) {
    last_control_ms = now_ms;

    int rudder_input = read_joystick(&rudder_joy);
    int elevator_input = read_joystick(&elevator_joy);
    joystick_calibration_update(&rudder_input, &elevator_input); //スティックの測定中だけ、舵を中立で保つ

    move_rudder(&rudder, rudder_input);       //ラダーを動かす
    move_elevator(&elevator, elevator_input); //エレベーターを動かす

    selfcheck_update(); //起動時チェック(見ているだけ。サーボへ指令は送らない)
  }

  // ロガー更新（非ブロッキング）
  extern void loggerLoop();
  loggerLoop();
}
