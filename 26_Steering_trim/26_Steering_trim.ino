/*メインプログラム*/

#include "property.h"
#include "pitch.h"


ServoSet rudder;
ServoSet elevator;

// ログ用変数（move_* で更新され、ロガーが参照する）
volatile int last_rudder_pulse = 0;
volatile int last_elevator_pulse = 0;
volatile int last_rudder_input = 0;
volatile int last_elevator_input = 0;


void setup(){
  //通信系のセットアップ
  Serial.begin(115200);
  EEPROM.begin(1024);
  Wire.begin();

  // ロガー初期化（SD/RTC ログ）
  extern void loggerSetup();
  loggerSetup();

//ラダーのセットアップ
  Serial.println("\nrudder setup begin.");
  rudder.name = RUDDER;
  rudder.pulse_min_val = 830;             //サーボごとに変える!!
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

  rudder.handler.setPeriodHertz(50);
  rudder.handler.attach(RUDDER_OUT_PIN, rudder.pulse_min_val, rudder.pulse_max_val);
  load_EEPROM(&rudder);
  Serial.println("rudder setup completed.");


  //エレベーターのセットアップ
  Serial.println("\nelevator setup begin.");
  elevator.name = ELEVATOR;
  elevator.pulse_min_val = 830;           //サーボごとに変える!!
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

  elevator.handler.setPeriodHertz(50);
  elevator.handler.attach(ELEVATOR_OUT_PIN, elevator.pulse_min_val, elevator.pulse_max_val);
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

  //トリムスイッチのセットアップ
  pinMode(TRIM_UP_PIN, INPUT_PULLUP);
  pinMode(TRIM_DOWN_PIN, INPUT_PULLUP);

  //ラダーとエレベーターをニュートラル位置に動かす
  move_rudder(&rudder, rudder.input_neutral_val);
  move_elevator(&elevator, elevator.input_neutral_val);

  //現在の操舵情報を表示
  print_steer_info(&rudder);
  print_steer_info(&elevator);

  //シリアルモニタの使い方を表示
  Serial.println("\n[USAGE]");
  Serial.println(" push following command as,");
  Serial.println(" rudder   : RIGHT/N/LEFT -> [rr/rn/rl]+(number)");
  Serial.println(" elevator : UP/N/DOWN -> [eu/en/ed]+(number)");
  Serial.println(" elevator trim(fix) : TRIMUP/TRIMDOWN -> [etu/etd]+(number)");
  Serial.println(" elevator trim(release) : send [en]+(neutral pulse)");
  Serial.println(" (Ex) => \"etu1500\" means \"ELEVATOR TRIMUP fixed at 1500us\"");
  Serial.println(" (Ex) => \"en1450\"  means \"ELEVATOR trim released, neutral=1450us\"");
}


void loop(){
  //シリアル入力は非ブロッキングで処理
  update_steer_info_from_Serial();

  move_rudder(&rudder, analogRead(RUDDER_IN_PIN));     //ラダーを動かす
  move_elevator(&elevator, analogRead(ELEVATOR_IN_PIN)); //エレベーターを動かす

  // サーボのPWM周期(50Hz=20ms)よりも早く更新すると、
  // パルスが乱れてデジタルサーボが停止するフェールセーフに入りやすくなるため、
  // 少し長めのインターバル(30ms〜50ms)を取る
  //delay(30);

  // ロガー更新（非ブロッキング）
  extern void loggerLoop();
  loggerLoop();
}
